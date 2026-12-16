import math
import pytest
from snow_robot_base.clock_sync import McuClockSynchronizer

@pytest.mark.parametrize("ppm", [-500., 500.])
def test_clock_skew_does_not_accumulate_in_twenty_minute_stream(ppm):
    sync=McuClockSynchronizer()
    previous=None
    errors=[]
    jitter=(0., .0003, .0009, .0001, .001, .0002)
    for i in range(24001):
        raw=i*50
        actual=100.+raw*.001/(1+ppm*1e-6)
        received=actual+.003+jitter[i%len(jitter)]
        sample=sync.to_host_time(raw,received)
        if previous is not None:
            assert sample>previous
            assert .049<sample-previous<.051
        if i>400:errors.append(sample-actual)
        previous=sample
    assert max(abs(error) for error in errors)<.002
    assert sync.reanchor_count==0


def test_a_receive_latency_spike_is_slewed_not_copied_into_the_sample_clock():
    sync=McuClockSynchronizer()
    previous=None
    for i in range(401):
        actual=100.+i*.05
        sample=sync.to_host_time(i*50,actual+.003+(.03 if i==200 else 0.))
        if previous is not None:assert .049<sample-previous<.051
        previous=sample
    assert abs(sample-actual)<.0001
    assert sync.reanchor_count==0


@pytest.mark.parametrize("setting", [dict(transport_delay_sec=-1),
    dict(drift_time_constant_sec=0),dict(reanchor_threshold_sec=math.nan)])
def test_invalid_clock_configuration_is_rejected(setting):
    with pytest.raises(ValueError):McuClockSynchronizer(**setting)
