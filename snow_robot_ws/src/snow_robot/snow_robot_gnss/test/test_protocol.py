import math
from datetime import datetime, timezone
import zlib

from snow_robot_gnss.protocol import GnssClock, GnssDecoder, ReceiverState

def nmea(body):
    checksum = 0
    for char in body:
        checksum ^= ord(char)
    return ("$" + body + "*%02X\r\n" % checksum).encode("ascii")

def native(payload, time_status="FINE"):
    body = ("UNIHEADINGA,78,GPS,%s,2438,286433000,0,0,18,14;" % time_status
            + payload)
    crc = zlib.crc32(body.encode("ascii"), 0xffffffff) ^ 0xffffffff
    return ("#" + body + "*%08x\r\n" % crc).encode("ascii")

def gga(quality=4, time="073335.00", latitude="4350.69708257", hemisphere="N"):
    return nmea(
        "GNGGA,%s,%s,%s,08743.90163878,E,%d,24,1.3,854.6720,M,-63.4450,M,1.0,1457"
        % (time, latitude, hemisphere, quality)
    )

def dated_decoder():
    decoder = GnssDecoder()
    decoder.feed(nmea(
        "GNRMC,073335.00,A,4350.69708257,N,08743.90163878,E,0.017,62.5,300926,1.6,E,R,S"
    ))
    return decoder

HEADING = (
    'SOL_COMPUTED,NARROW_INT,0.6975,0.5424,4.1808,0.0000,1.7513,1.5104,'
    '"999",28,24,24,16,3,01,3,f3'
)

def test_fragmented_reads_preserve_all_records_and_tail():
    decoder = dated_decoder()
    data = gga() + native(HEADING) + gga(time="073335.10")
    parts = (data[:7], data[7:83], data[83:len(data)-4], data[-4:])
    rows = [r for part in parts for r in decoder.feed(part)]
    assert [r["kind"] for r in rows] == ["fix", "heading", "fix"]
    assert rows[2]["stamp_ns"] - rows[0]["stamp_ns"] == 100_000_000
    assert decoder.buffer == b""

def test_checksum_corruption_cannot_create_a_fixed_observation():
    decoder = dated_decoder()
    corrupt_gga = gga().replace(b",4,24,", b",5,24,")
    corrupt_heading = native(HEADING).replace(b"0.6975", b"0.7975")
    assert decoder.feed(corrupt_gga + corrupt_heading) == []
    assert decoder.checksum_failures == 2

def test_coordinate_conversion_and_ellipsoidal_height():
    decoder = dated_decoder()
    fix = decoder.feed(gga())[0]
    assert abs(fix["latitude"] - 43.84495137616667) < 1e-10
    assert abs(fix["altitude"] - 791.227) < 1e-9
    south = decoder.feed(gga(hemisphere="S"))[0]
    assert south["latitude"] == -fix["latitude"]
    assert decoder.feed(gga(latitude="4360.00")) == []
    assert decoder.malformed_messages == 1

def test_satellite_date_and_gps_timestamp_agree_and_roll_over_midnight():
    decoder = dated_decoder()
    fix = decoder.feed(gga())[0]
    heading = decoder.feed(native(HEADING))[0]
    expected = int(datetime(2026, 9, 30, 7, 33, 35, tzinfo=timezone.utc).timestamp())
    assert fix["stamp_ns"] == heading["stamp_ns"] == expected * 1_000_000_000
    clock = GnssClock()
    first = clock.rmc_stamp("300926", "235959.90")
    following = clock.dated_utc_stamp("000000.10")
    assert following - first == 200_000_000

def test_no_host_date_is_silently_used():
    decoder = GnssDecoder()
    fix = decoder.feed(gga())[0]
    assert fix["stamp_ns"] is None and not fix["valid"]
    invalid_time = decoder.feed(native(HEADING, time_status="UNKNOWN"))[0]
    assert invalid_time["stamp_ns"] is None and not invalid_time["fixed"]

def test_float_and_estimated_positions_are_not_fixed_references():
    decoder = dated_decoder()
    fixed, floating, estimated, invalid = [
        decoder.feed(gga(quality=q))[0] for q in (4, 5, 6, 0)
    ]
    assert fixed["valid"] and fixed["fixed"]
    assert floating["valid"] and not floating["fixed"]
    assert not estimated["valid"] and not estimated["fixed"]
    assert not invalid["valid"] and not invalid["fixed"]
    heading = decoder.feed(native(HEADING.replace("NARROW_INT", "NARROW_FLOAT")))[0]
    assert heading["valid"] and not heading["fixed"]

def test_invalid_fix_with_empty_coordinates_clears_current_fixed_status():
    decoder = dated_decoder()
    invalid = nmea("GNGGA,073335.10,,N,,E,0,0,,,M,,M,,")
    row = decoder.feed(invalid)[0]
    assert not row["valid"] and not row["fixed"]

def test_heading_converts_units_without_claiming_a_vehicle_yaw():
    row = dated_decoder().feed(native(HEADING))[0]
    assert math.isclose(row["heading"], math.radians(0.5424))
    assert math.isclose(row["heading_variance"], math.radians(1.7513)**2)
    assert row["baseline_length"] == 0.6975
    assert "roll" not in row and "vehicle_yaw" not in row

def test_freshness_disconnect_and_reconnect_invalidate_old_fixed_data():
    decoder = dated_decoder()
    state = ReceiverState()
    state.opened(100.0)
    for row in decoder.feed(gga() + native(HEADING)):
        state.update(row, 100.1)
    assert state.snapshot(100.2, 2.5)["position_fixed"]
    stale = state.snapshot(103.0, 2.5)
    assert not stale["position_fixed"] and not stale["heading_fixed"]
    state.connected = False
    assert not state.snapshot(100.2, 2.5)["heading_valid"]
    state.opened(101.0)
    snapshot = state.snapshot(101.1, 2.5)
    assert not snapshot["position_fixed"] and snapshot["reconnect_count"] == 1

def test_noise_and_overlong_partial_lines_are_bounded():
    decoder = dated_decoder()
    assert decoder.feed(b"x" * 65537) == []
    assert len(decoder.buffer) == 0 and decoder.malformed_messages == 1
    assert decoder.feed(b"bad-line\n") == []
    assert decoder.malformed_messages == 2
