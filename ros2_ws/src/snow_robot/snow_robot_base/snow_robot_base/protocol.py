from dataclasses import dataclass
from typing import List, Optional

TX_HEADER = 0x7B
TX_TAIL = 0x7D
LEGACY_RX_LENGTH = 28
TIMESTAMPED_RX_LENGTH = 32
RX_LENGTH = LEGACY_RX_LENGTH
TIMESTAMPED_FLAG = 0x80


@dataclass(frozen=True)
class Telemetry:
    safety_stop: bool
    vx: float
    vy: float
    wz: float
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float
    battery_voltage: float
    left_motor_current_raw: int
    right_motor_current_raw: int
    protocol_version: int = 1
    mcu_time_ms: Optional[int] = None
    authority_supported: bool = False
    host_control_active: bool = False
    host_prepared: bool = False
    manual_override: bool = False
    can_takeover_enabled: bool = False
    control_source: int = 0


def xor_checksum(data: bytes) -> int:
    value = 0
    for byte in data:
        value ^= byte
    return value


def _clamped_i16(value: float) -> int:
    return max(-32768, min(32767, int(round(value))))


def _encode_i16_be(value: int) -> bytes:
    return int(value).to_bytes(2, byteorder="big", signed=True)


def _decode_i16_be(data: bytes, offset: int) -> int:
    return int.from_bytes(
        data[offset:offset + 2], byteorder="big", signed=True
    )


def build_command_frame(vx: float, vy: float, wz: float) -> bytes:
    payload = bytearray((TX_HEADER, 0x00, 0x00))
    payload.extend(_encode_i16_be(_clamped_i16(vx * 1000.0)))
    payload.extend(_encode_i16_be(_clamped_i16(vy * 1000.0)))
    payload.extend(_encode_i16_be(_clamped_i16(wz * 1000.0)))
    payload.append(xor_checksum(bytes(payload)))
    payload.append(TX_TAIL)
    return bytes(payload)


def build_authority_frame(acquire: bool, prepare: bool = False) -> bytes:
    payload = bytearray((TX_HEADER, 0x03, 0x02 if prepare else (0x01 if acquire else 0x00)))
    payload.extend(bytes(6))
    payload.extend((xor_checksum(bytes(payload)), TX_TAIL))
    return bytes(payload)


def parse_telemetry_frame(frame: bytes) -> Telemetry:
    if len(frame) not in (LEGACY_RX_LENGTH, TIMESTAMPED_RX_LENGTH):
        raise ValueError(
            "expected 28-byte legacy or 32-byte timestamped frame, "
            f"got {len(frame)} bytes"
        )
    if frame[0] != TX_HEADER or frame[-1] != TX_TAIL:
        raise ValueError("invalid frame boundary")

    timestamped = bool(frame[1] & TIMESTAMPED_FLAG)
    expected_length = (
        TIMESTAMPED_RX_LENGTH if timestamped else LEGACY_RX_LENGTH
    )
    if len(frame) != expected_length:
        raise ValueError("frame length does not match protocol marker")

    checksum_index = expected_length - 2
    if xor_checksum(frame[:checksum_index]) != frame[checksum_index]:
        raise ValueError("invalid checksum")

    return Telemetry(
        safety_stop=bool(frame[1] & 0x01),
        authority_supported=timestamped and bool(frame[1] & 0x40),
        host_control_active=timestamped and bool(frame[1] & 0x40) and bool(frame[1] & 0x08),
        host_prepared=timestamped and bool(frame[1] & 0x40) and bool(frame[1] & 0x20) and (frame[1] & 0x1e)==0,
        manual_override=timestamped and bool(frame[1] & 0x40) and bool(frame[1] & 0x10),
        can_takeover_enabled=timestamped and bool(frame[1] & 0x40) and bool(frame[1] & 0x20),
        control_source=(1 if (frame[1] & 0x3e)==0x20 else ((frame[1] >> 1) & 3)) if timestamped and frame[1] & 0x40 else 0,
        vx=_decode_i16_be(frame, 2) / 1000.0,
        vy=_decode_i16_be(frame, 4) / 1000.0,
        wz=_decode_i16_be(frame, 6) / 1000.0,
        ax=_decode_i16_be(frame, 8) / 1671.84,
        ay=_decode_i16_be(frame, 10) / 1671.84,
        az=_decode_i16_be(frame, 12) / 1671.84,
        gx=_decode_i16_be(frame, 14) * 0.00026644,
        gy=_decode_i16_be(frame, 16) * 0.00026644,
        gz=_decode_i16_be(frame, 18) * 0.00026644,
        battery_voltage=_decode_i16_be(frame, 20) / 1000.0,
        left_motor_current_raw=_decode_i16_be(frame, 22),
        right_motor_current_raw=_decode_i16_be(frame, 24),
        protocol_version=2 if timestamped else 1,
        mcu_time_ms=(
            int.from_bytes(frame[26:30], "big", signed=False)
            if timestamped
            else None
        ),
    )


class TelemetryStreamParser:
    def __init__(self) -> None:
        self._buffer = bytearray()
        self.invalid_frames = 0

    def feed(self, data: bytes) -> List[Telemetry]:
        self._buffer.extend(data)
        packets: List[Telemetry] = []

        while True:
            try:
                header_index = self._buffer.index(TX_HEADER)
            except ValueError:
                self._buffer.clear()
                break

            if header_index:
                del self._buffer[:header_index]
            if len(self._buffer) < LEGACY_RX_LENGTH:
                break

            timestamped = bool(self._buffer[1] & TIMESTAMPED_FLAG)
            frame_length = (
                TIMESTAMPED_RX_LENGTH
                if timestamped
                else LEGACY_RX_LENGTH
            )
            if len(self._buffer) < frame_length:
                break

            candidate = bytes(self._buffer[:frame_length])
            try:
                packet = parse_telemetry_frame(candidate)
            except ValueError:
                self.invalid_frames += 1
                del self._buffer[0]
                continue

            packets.append(packet)
            del self._buffer[:frame_length]

        return packets
