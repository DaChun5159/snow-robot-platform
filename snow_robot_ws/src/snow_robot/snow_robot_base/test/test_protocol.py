import unittest

from snow_robot_base.clock_sync import (
    McuClockSynchronizer,
    estimate_packet_receive_times,
)
from snow_robot_base.protocol import (
    LEGACY_RX_LENGTH,
    TIMESTAMPED_FLAG,
    TIMESTAMPED_RX_LENGTH,
    TelemetryStreamParser,
    build_command_frame,
    parse_telemetry_frame,
    xor_checksum,
)


def put_i16(frame, offset, value):
    frame[offset:offset + 2] = int(value).to_bytes(
        2, "big", signed=True
    )


def telemetry_frame(
    safety_stop=False,
    vx=500,
    vy=-25,
    wz=100,
    ax=1672,
    ay=-836,
    az=0,
    gx=100,
    gy=-200,
    gz=300,
    voltage=24500,
    left_current=123,
    right_current=-456,
    mcu_time_ms=None,
):
    timestamped = mcu_time_ms is not None
    length = TIMESTAMPED_RX_LENGTH if timestamped else LEGACY_RX_LENGTH
    frame = bytearray(length)
    frame[0] = 0x7B
    frame[1] = int(safety_stop) | (
        TIMESTAMPED_FLAG if timestamped else 0
    )
    for offset, value in [
        (2, vx),
        (4, vy),
        (6, wz),
        (8, ax),
        (10, ay),
        (12, az),
        (14, gx),
        (16, gy),
        (18, gz),
        (20, voltage),
        (22, left_current),
        (24, right_current),
    ]:
        put_i16(frame, offset, value)
    if timestamped:
        frame[26:30] = int(mcu_time_ms).to_bytes(4, "big")
    checksum_index = length - 2
    frame[checksum_index] = xor_checksum(frame[:checksum_index])
    frame[-1] = 0x7D
    return bytes(frame)


class ProtocolTests(unittest.TestCase):
    def test_command_frame(self):
        frame = build_command_frame(0.5, -0.025, 0.1)
        self.assertEqual(len(frame), 11)
        self.assertEqual(frame[0], 0x7B)
        self.assertEqual(frame[-1], 0x7D)
        self.assertEqual(
            int.from_bytes(frame[3:5], "big", signed=True), 500
        )
        self.assertEqual(
            int.from_bytes(frame[5:7], "big", signed=True), -25
        )
        self.assertEqual(
            int.from_bytes(frame[7:9], "big", signed=True), 100
        )
        self.assertEqual(frame[9], xor_checksum(frame[:9]))

    def test_parse_legacy_values(self):
        packet = parse_telemetry_frame(telemetry_frame())
        self.assertFalse(packet.safety_stop)
        self.assertAlmostEqual(packet.vx, 0.5)
        self.assertAlmostEqual(packet.vy, -0.025)
        self.assertAlmostEqual(packet.wz, 0.1)
        self.assertAlmostEqual(packet.ax, 1672 / 1671.84)
        self.assertAlmostEqual(packet.gx, 100 * 0.00026644)
        self.assertAlmostEqual(packet.battery_voltage, 24.5)
        self.assertEqual(packet.left_motor_current_raw, 123)
        self.assertEqual(packet.right_motor_current_raw, -456)
        self.assertEqual(packet.protocol_version, 1)
        self.assertIsNone(packet.mcu_time_ms)

    def test_parse_timestamped_values(self):
        packet = parse_telemetry_frame(
            telemetry_frame(safety_stop=True, mcu_time_ms=123456789)
        )
        self.assertTrue(packet.safety_stop)
        self.assertEqual(packet.protocol_version, 2)
        self.assertEqual(packet.mcu_time_ms, 123456789)

    def test_fragmented_mixed_stream(self):
        parser = TelemetryStreamParser()
        legacy = telemetry_frame(vx=100)
        timestamped = telemetry_frame(vx=200, mcu_time_ms=50)
        self.assertEqual(parser.feed(b"\x01\x02" + legacy[:9]), [])
        packets = parser.feed(legacy[9:] + timestamped[:12])
        self.assertEqual([p.vx for p in packets], [0.1])
        packets = parser.feed(timestamped[12:])
        self.assertEqual([p.vx for p in packets], [0.2])
        self.assertEqual(packets[0].mcu_time_ms, 50)

    def test_bad_checksum_is_rejected(self):
        parser = TelemetryStreamParser()
        broken = bytearray(telemetry_frame())
        broken[8] ^= 0x01
        packets = parser.feed(bytes(broken))
        self.assertEqual(packets, [])
        self.assertGreaterEqual(parser.invalid_frames, 1)

    def test_two_timestamped_frames(self):
        parser = TelemetryStreamParser()
        packets = parser.feed(
            telemetry_frame(vx=100, mcu_time_ms=10)
            + telemetry_frame(vx=200, mcu_time_ms=60)
        )
        self.assertEqual([p.vx for p in packets], [0.1, 0.2])
        self.assertEqual(
            [p.mcu_time_ms for p in packets], [10, 60]
        )

    def test_mcu_clock_mapping_and_wrap(self):
        sync = McuClockSynchronizer(transport_delay_sec=0.003)
        first = sync.to_host_time(1000, 101.003)
        second = sync.to_host_time(1050, 101.058)
        self.assertAlmostEqual(first, 101.0)
        self.assertAlmostEqual(second, 101.05)

        sync.reset()
        before_wrap = sync.to_host_time(0xFFFFFFF0, 200.003)
        after_wrap = sync.to_host_time(0x00000022, 200.053)
        self.assertAlmostEqual(after_wrap - before_wrap, 0.05)

    def test_mcu_clock_ignores_normal_receive_jitter(self):
        sync = McuClockSynchronizer(
            transport_delay_sec=0.003,
            reanchor_threshold_sec=0.5,
        )
        sync.to_host_time(1000, 101.003)
        sample = sync.to_host_time(1050, 101.063)
        self.assertAlmostEqual(sample, 101.05)
        self.assertEqual(sync.reanchor_count, 0)

    def test_mcu_clock_reanchors_after_host_clock_steps(self):
        sync = McuClockSynchronizer(
            transport_delay_sec=0.003,
            reanchor_threshold_sec=0.5,
        )
        sync.to_host_time(1000, 101.003)

        after_forward_step = sync.to_host_time(1050, 111.053)
        self.assertAlmostEqual(after_forward_step, 111.05)
        self.assertEqual(sync.reanchor_count, 1)
        self.assertEqual(sync.last_reanchor_reason, "host clock jump")
        self.assertAlmostEqual(sync.last_reanchor_error_sec, 10.0)

        after_backward_step = sync.to_host_time(1100, 91.103)
        self.assertAlmostEqual(after_backward_step, 91.1)
        self.assertEqual(sync.reanchor_count, 2)
        self.assertAlmostEqual(sync.last_reanchor_error_sec, -20.0)

    def test_mcu_clock_reanchors_after_tick_reset(self):
        sync = McuClockSynchronizer(transport_delay_sec=0.003)
        sync.to_host_time(100000, 201.003)
        sample = sync.to_host_time(100, 202.003)
        self.assertAlmostEqual(sample, 202.0)
        self.assertEqual(sync.reanchor_count, 1)
        self.assertEqual(sync.last_reanchor_reason, "MCU tick reset")

    def test_receive_times_are_backdated_within_batch(self):
        receive_times = estimate_packet_receive_times(
            [1000, 1050, 1100],
            batch_receive_time_sec=200.0,
        )
        self.assertEqual(receive_times, [199.9, 199.95, 200.0])

        wrapped = estimate_packet_receive_times(
            [0xFFFFFFF0, 0x00000022],
            batch_receive_time_sec=300.0,
        )
        self.assertEqual(wrapped, [299.95, 300.0])

    def test_receive_times_leave_legacy_packets_at_batch_time(self):
        receive_times = estimate_packet_receive_times(
            [None, 1000, None, 1050],
            batch_receive_time_sec=400.0,
        )
        self.assertEqual(receive_times, [400.0, 399.95, 400.0, 400.0])


if __name__ == "__main__":
    unittest.main()
