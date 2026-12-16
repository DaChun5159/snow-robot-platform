import math

UINT32_HALF_RANGE = 1 << 31


def estimate_packet_receive_times(
    raw_times_ms,
    batch_receive_time_sec,
    max_batch_span_sec=0.5,
):
    """Estimate each packet's receive time when one read returns a batch."""
    receive_times = [float(batch_receive_time_sec)] * len(raw_times_ms)
    timestamped = [
        int(value) & 0xFFFFFFFF
        for value in raw_times_ms
        if value is not None
    ]
    if not timestamped:
        return receive_times

    latest_raw_ms = timestamped[-1]
    max_batch_span_ms = int(float(max_batch_span_sec) * 1000.0)
    for index, raw_time_ms in enumerate(raw_times_ms):
        if raw_time_ms is None:
            continue
        age_ms = (latest_raw_ms - int(raw_time_ms)) & 0xFFFFFFFF
        if age_ms < UINT32_HALF_RANGE and age_ms <= max_batch_span_ms:
            receive_times[index] -= age_ms * 1.0e-3
    return receive_times


class McuClockSynchronizer:
    """Map a wrapping 1 kHz MCU tick counter into the ROS clock domain."""

    def __init__(
        self,
        transport_delay_sec=0.003,
        reanchor_threshold_sec=0.5,
        drift_time_constant_sec=2.0,
    ):
        self.transport_delay_sec = float(transport_delay_sec)
        self.reanchor_threshold_sec = float(reanchor_threshold_sec)
        self.drift_time_constant_sec = float(drift_time_constant_sec)
        if not (math.isfinite(self.transport_delay_sec) and self.transport_delay_sec >= 0
                and math.isfinite(self.reanchor_threshold_sec) and self.reanchor_threshold_sec > 0
                and math.isfinite(self.drift_time_constant_sec) and self.drift_time_constant_sec >= 0.1):
            raise ValueError("Invalid clock synchronizer settings")
        self.reset()

    def reset(self):
        self._last_raw_ms = None
        self._unwrapped_ms = None
        self._host_offset_sec = None
        self._anchor_unwrapped_ms = None
        self.drift_adjustment_sec = 0.0
        self.reanchor_count = 0
        self.last_reanchor_reason = None
        self.last_reanchor_error_sec = 0.0

    def _set_anchor(
        self,
        raw_time_ms,
        receive_time_sec,
        reason=None,
        timing_error_sec=0.0,
    ):
        self._unwrapped_ms = raw_time_ms
        self._anchor_unwrapped_ms = raw_time_ms
        self._host_offset_sec = (
            receive_time_sec
            - raw_time_ms * 1.0e-3
            - self.transport_delay_sec
        )
        if reason is not None:
            self.reanchor_count += 1
            self.last_reanchor_reason = reason
            self.last_reanchor_error_sec = float(timing_error_sec)

    def to_host_time(self, raw_time_ms, receive_time_sec):
        raw_time_ms = int(raw_time_ms) & 0xFFFFFFFF
        receive_time_sec = float(receive_time_sec)

        if self._last_raw_ms is None:
            self._set_anchor(raw_time_ms, receive_time_sec)
        else:
            delta_ms = (
                raw_time_ms - self._last_raw_ms
            ) & 0xFFFFFFFF
            if delta_ms >= UINT32_HALF_RANGE:
                self._set_anchor(
                    raw_time_ms,
                    receive_time_sec,
                    reason="MCU tick reset",
                )
            else:
                self._unwrapped_ms += delta_ms

                sample_time = (
                    self._host_offset_sec
                    + self._unwrapped_ms * 1.0e-3
                )
                expected_time = (
                    receive_time_sec - self.transport_delay_sec
                )
                timing_error = expected_time - sample_time
                if abs(timing_error) > self.reanchor_threshold_sec:
                    self._host_offset_sec += timing_error
                    self.reanchor_count += 1
                    self.last_reanchor_reason = "host clock jump"
                    self.last_reanchor_error_sec = timing_error
                    self._anchor_unwrapped_ms = self._unwrapped_ms
                elif delta_ms > 0 and self._unwrapped_ms-self._anchor_unwrapped_ms >= 1000:
                    # A fixed phase offset accumulates oscillator skew. Track that
                    # offset causally, without using jittery arrival times directly
                    # as measurement timestamps. Limit each correction to 1% of
                    # the MCU interval so normal mapped timestamps stay monotonic.
                    dt = delta_ms*1.0e-3
                    correction = timing_error*dt/(self.drift_time_constant_sec+dt)
                    limit = 0.01*dt
                    correction = max(-limit, min(limit, correction))
                    self._host_offset_sec += correction
                    self.drift_adjustment_sec += correction

        self._last_raw_ms = raw_time_ms
        return self._host_offset_sec + self._unwrapped_ms * 1.0e-3
