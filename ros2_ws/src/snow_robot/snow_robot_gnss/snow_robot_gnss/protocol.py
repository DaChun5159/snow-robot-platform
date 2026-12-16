"""Validate and decode observed UM982 ASCII messages without ROS dependencies."""
import csv
import math
import re
import zlib
from datetime import datetime, timezone
from decimal import Decimal, InvalidOperation
from .framing import MixedFramer

NS = 1_000_000_000
DAY_NS = 86400 * NS
NAN = float("nan")
GPS_EPOCH_S = 315964800

class ChecksumError(ValueError):
    pass

def numeric(value):
    if value == "":
        return NAN
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("Non-finite numeric field")
    return result

def integer(value, default=0):
    if value == "":
        return default
    return int(value)

def coordinate(value, hemisphere):
    if value == "" and hemisphere in ("", "N", "S", "E", "W"):
        return NAN
    if hemisphere not in ("N", "S", "E", "W"):
        raise ValueError("Invalid coordinate hemisphere")
    number = numeric(value)
    if not math.isfinite(number) or number < 0:
        raise ValueError("Invalid coordinate")
    degrees = int(number // 100)
    minutes = number - degrees * 100
    limit = 90 if hemisphere in ("N", "S") else 180
    if minutes >= 60 or degrees > limit or (degrees == limit and minutes != 0):
        raise ValueError("Coordinate outside geographic bounds")
    sign = -1 if hemisphere in ("S", "W") else 1
    return sign * (degrees + minutes / 60)

def utc_time_ns(value):
    if not value:
        return None
    if not re.fullmatch(r"[0-9]{6}(\.[0-9]+)?", value):
        raise ValueError("Invalid UTC time field")
    hour, minute = int(value[:2]), int(value[2:4])
    second = Decimal(value[4:])
    if hour >= 24 or minute >= 60 or not 0 <= second < 60:
        raise ValueError("UTC time out of bounds")
    return (hour * 3600 + minute * 60) * NS + int(second * NS)

def checked_nmea(line):
    body, check = line[1:].rsplit("*", 1)
    if len(check) != 2:
        raise ValueError("Malformed NMEA checksum")
    actual = 0
    for char in body:
        actual ^= ord(char)
    if actual != int(check, 16):
        raise ChecksumError("NMEA checksum mismatch")
    return body.split(",")

def checked_native(line):
    body, check = line[1:].rsplit("*", 1)
    if len(check) != 8 or ";" not in body:
        raise ValueError("Malformed Unicore record")
    if (zlib.crc32(body.encode("ascii"), 0xffffffff) ^ 0xffffffff) != int(check, 16):
        raise ChecksumError("Unicore CRC mismatch")
    header, payload = body.split(";", 1)
    return next(csv.reader([header])), next(csv.reader([payload]))

class GnssClock:
    """Use satellite dates, never an assumed host date, for observation stamps."""
    def __init__(self, leap_seconds=18):
        if not 0 <= leap_seconds <= 64:
            raise ValueError("Invalid GPS/UTC offset")
        self.leap_seconds = leap_seconds
        self.anchor_ns = None

    def rmc_stamp(self, date, utc):
        if len(date) != 6 or not date.isdigit():
            return None
        time_ns = utc_time_ns(utc)
        if time_ns is None:
            return None
        day = datetime(2000 + int(date[4:]), int(date[2:4]), int(date[:2]),
                       tzinfo=timezone.utc)
        self.anchor_ns = int(day.timestamp()) * NS + time_ns
        return self.anchor_ns

    def gps_stamp(self, header):
        if len(header) < 6 or header[2] != "GPS" or header[3] != "FINE":
            return None
        week = int(header[4])
        tow_ms = Decimal(header[5])
        if not 1000 <= week <= 8191 or not 0 <= tow_ms < 604800000:
            raise ValueError("GPS week/TOW outside bounds")
        stamp = ((GPS_EPOCH_S + week * 604800 - self.leap_seconds) * NS
                 + int(tow_ms * 1_000_000))
        self.anchor_ns = stamp
        return stamp

    def dated_utc_stamp(self, value):
        time_ns = utc_time_ns(value)
        if self.anchor_ns is None or time_ns is None:
            return None
        midnight = self.anchor_ns // DAY_NS * DAY_NS
        candidates = [midnight + delta * DAY_NS + time_ns for delta in (-1, 0, 1)]
        stamp = min(candidates, key=lambda item: abs(item - self.anchor_ns))
        self.anchor_ns = stamp
        return stamp

class GnssDecoder:
    """Keep bounded partial frames, isolate RTCM3 and validate each ASCII sentence."""
    def __init__(self, leap_seconds=18):
        self.clock = GnssClock(leap_seconds)
        self.framer = MixedFramer()
        self.buffer = self.framer.buffer
        self.checksum_failures = 0
        self.malformed_messages = 0
        self.valid_messages = 0

    def feed(self, data):
        rows = []
        for frame in self.framer.feed(data):
            if frame['kind']=='rtcm3':continue
            if frame['kind']=='error':
                if frame['reason']=='rtcm_crc':self.checksum_failures+=1
                else:self.malformed_messages+=1
                continue
            try:
                raw=frame['raw'].rstrip(b"\r\n").decode('ascii')
                row=self.decode(raw)
                if row is not None:
                    row['raw']=raw;rows.append(row)
            except ChecksumError:self.checksum_failures+=1
            except (ValueError,IndexError,InvalidOperation,csv.Error):self.malformed_messages+=1
        return rows

    def decode(self, line):
        if line.startswith("$command,"):
            return {"kind": "command"}
        if line.startswith("$"):
            fields = checked_nmea(line)
            identifier = fields[0]
            if not re.fullmatch(r"[A-Z]{2}[A-Z]{3}[A-Z0-9]*", identifier):
                raise ValueError("Invalid NMEA identifier")
            self.valid_messages += 1
            kind = identifier[-3:]
            if kind == "RMC":
                if len(fields) < 10:
                    raise ValueError("Incomplete RMC")
                return {"kind": "time", "stamp_ns": self.clock.rmc_stamp(fields[9], fields[1])}
            if kind == "GGA":
                return self.gga(fields)
            return {"kind": "other"}
        if line.startswith("#"):
            header, payload = checked_native(line)
            self.valid_messages += 1
            stamp = self.clock.gps_stamp(header)
            if header[0] == "UNIHEADINGA":
                return self.heading(header, payload, stamp)
            if header[0] == "VERSIONA":
                return {"kind": "version", "model": payload[0], "firmware": payload[1]}
            return {"kind": "other"}
        raise ValueError("Unsupported serial line")

    def gga(self, fields):
        if len(fields) < 15:
            raise ValueError("Incomplete GGA")
        quality = integer(fields[6])
        satellites = integer(fields[7])
        if not 0 <= quality <= 8 or not 0 <= satellites <= 255:
            raise ValueError("Invalid GGA quality/satellite count")
        if fields[3] not in ("", "N", "S") or fields[5] not in ("", "E", "W"):
            raise ValueError("Coordinate axis/hemisphere mismatch")
        lat = coordinate(fields[2], fields[3])
        lon = coordinate(fields[4], fields[5])
        msl = numeric(fields[9])
        geoid = numeric(fields[11])
        altitude = msl + geoid if fields[10] == "M" and fields[12] == "M" else NAN
        age = numeric(fields[13])
        if math.isfinite(age) and age < 0:
            raise ValueError("Negative differential age")
        stamp = self.clock.dated_utc_stamp(fields[1])
        valid = (quality in (1, 2, 3, 4, 5) and math.isfinite(lat)
                 and math.isfinite(lon) and stamp is not None)
        return dict(kind="fix", stamp_ns=stamp, latitude=lat, longitude=lon,
                    altitude=altitude, quality=quality, satellites=satellites,
                    differential_age=age, valid=valid, fixed=valid and quality == 4)

    def heading(self, header, payload, stamp):
        if len(payload) < 13:
            raise ValueError("Incomplete UNIHEADING")
        baseline, azimuth, pitch = map(numeric, payload[2:5])
        hstd, pstd = numeric(payload[6]), numeric(payload[7])
        used = integer(payload[10])
        if not 0 <= used <= 255:
            raise ValueError("Invalid heading satellite count")
        valid = (stamp is not None and payload[0] == "SOL_COMPUTED"
                 and math.isfinite(baseline) and baseline > 0
                 and math.isfinite(azimuth) and 0 <= azimuth <= 360
                 and math.isfinite(pitch) and -90 <= pitch <= 90)
        return dict(
            kind="heading", stamp_ns=stamp, solution_status=payload[0],
            position_type=payload[1], receiver_time_status=header[3],
            heading=math.radians(azimuth % 360), pitch=math.radians(pitch),
            baseline_length=baseline,
            heading_variance=math.radians(hstd)**2 if math.isfinite(hstd) and hstd > 0 else NAN,
            pitch_variance=math.radians(pstd)**2 if math.isfinite(pstd) and pstd > 0 else NAN,
            satellites=used, valid=valid, fixed=valid and payload[1] == "NARROW_INT",
        )

class ReceiverState:
    """Freshness is based on monotonic arrival time, not a possibly adjusted clock."""
    def __init__(self):
        self.connected = False
        self.connections = 0
        self.last_packet = None
        self.last_fix = None
        self.last_heading = None

    def opened(self, now):
        self.connected = True
        self.connections += 1
        self.last_packet = None
        self.opened_at = now
        self.last_fix = None
        self.last_heading = None

    def update(self, row, now):
        if row["kind"] != "command":
            self.last_packet = now
        if row["kind"] == "fix":
            self.last_fix = (row, now)
        elif row["kind"] == "heading":
            self.last_heading = (row, now)

    def snapshot(self, now, timeout):
        position = self.last_fix[0] if self.last_fix else {}
        heading = self.last_heading[0] if self.last_heading else {}
        position_age = now - self.last_fix[1] if self.last_fix else NAN
        heading_age = now - self.last_heading[1] if self.last_heading else NAN
        pfresh = self.connected and math.isfinite(position_age) and position_age <= timeout
        hfresh = self.connected and math.isfinite(heading_age) and heading_age <= timeout
        return dict(
            connected=self.connected,
            communication_ok=self.connected and self.last_packet is not None
                and now - self.last_packet <= timeout,
            position_fresh=pfresh, position_valid=pfresh and position.get("valid", False),
            position_fixed=pfresh and position.get("fixed", False),
            heading_fresh=hfresh, heading_valid=hfresh and heading.get("valid", False),
            heading_fixed=hfresh and heading.get("fixed", False),
            fix_quality=position.get("quality", 0),
            satellites_used=position.get("satellites", 0),
            differential_age=position.get("differential_age", NAN),
            position_age=position_age, heading_age=heading_age,
            reconnect_count=max(self.connections - 1, 0),
        )
