import json,math
import pytest
from snow_robot_control.imu_input import ControlImuGuard


def warmed():
    g=ControlImuGuard()
    for i in range(31):assert g.observe(1_000_000_000+i*10_000_000,1_000_000_000+i*10_000_000,i*.01,(0.,))
    return g


def test_ready_only_after_a_stable_stream_not_one_fresh_packet():
    g=ControlImuGuard();g.observe(1_000_000_000,1_000_000_000,0.,(0.,))
    assert g.reason(1_000_000_000,0.)=='imu_warmup'
    assert warmed().reason(1_300_000_000,.3) is None


def test_fresh_arrival_cannot_make_an_old_measurement_fresh():
    g=warmed();assert not g.observe(1_310_000_000,1_800_000_000,.31,(0.,))
    assert 'measurement_stale' in g.reason(1_800_000_000,.31)


def test_duplicate_packets_do_not_extend_the_watchdog():
    g=warmed()
    for i in range(21):assert not g.observe(1_300_000_000,1_300_000_000+i*10_000_000,.3+i*.01,(0.,))
    assert g.reason(1_510_000_000,.51)=='receive_timeout'


def test_nonmonotonic_source_cannot_update_control_state():
    g=warmed();assert not g.observe(1_299_000_000,1_310_000_000,.31,(0.,))
    assert g.reason(1_310_000_000,.31)=='nonmonotonic_measurement'


def test_real_dropout_fails_closed_without_relaxing_200ms():
    g=warmed();assert g.timeout==.2
    assert g.reason(1_510_000_000,.51)=='receive_timeout'


def test_control_loop_stall_is_distinct_from_imu_receipt_loss():
    g=warmed();g.control_tick(.3)
    g.observe(1_540_000_000,1_540_000_000,.54,(0.,));g.control_tick(.55)
    assert g.reason(1_550_000_000,.55)=='control_loop_delay'


def test_invalid_numeric_imu_fails_closed():
    for x in [math.nan,math.inf,-math.inf]:
        g=warmed();assert not g.observe(1_310_000_000,1_310_000_000,.31,(x,))
        assert g.reason(1_310_000_000,.31)=='nonfinite_imu'


def test_backward_ros_clock_restarts_warmup():
    g=warmed();assert g.observe(500_000_000,500_000_000,.31,(0.,))
    assert g.reason(500_000_000,.31)=='imu_warmup'
    assert g.snapshot(500_000_000,.31)['rejected']['clock_jump']==1


def test_overlong_receipt_gap_requires_new_stable_warmup():
    g=warmed();assert g.observe(1_450_000_000,1_450_000_000,.45,(0.,))
    assert g.reason(1_450_000_000,.45)=='imu_warmup'


def test_future_timestamp_is_rejected():
    g=warmed();assert not g.observe(1_400_000_000,1_310_000_000,.31,(0.,))


def test_diagnostics_are_json_safe_and_show_the_actual_receive_path():
    for g,now,stamp in [(ControlImuGuard(),0.,1_000_000_000),(warmed(),.3,1_300_000_000)]:
        d=g.snapshot(stamp,now);json.dumps(d,allow_nan=False)
        assert d['subscription_reliability']=='reliable' and d['timeout_s']==.2


@pytest.mark.parametrize('timeout',[0.,-1.,math.nan,math.inf])
def test_invalid_guard_configuration_is_rejected(timeout):
    with pytest.raises(ValueError):ControlImuGuard(timeout)
