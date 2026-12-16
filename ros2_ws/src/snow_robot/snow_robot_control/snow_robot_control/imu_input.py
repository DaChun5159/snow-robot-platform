"""Control-side IMU receipt and measurement-time checks, independent of ROS."""
from collections import Counter
import math
from .input_quality import measurement_is_fresh


class ControlImuGuard:
    def __init__(self, timeout=.2, warmup_s=.25):
        if not all(math.isfinite(x) and x>0 for x in (timeout,warmup_s)):
            raise ValueError('IMU timing limits must be finite and positive')
        self.timeout=timeout;self.warmup_s=warmup_s
        self.last_stamp_ns=None;self.last_received=None;self.last_ros_ns=None
        self.stable_since=None;self.stable_samples=0;self.received=0;self.accepted=0
        self.rejected=Counter();self.invalid_reason=None
        self.receive_gap_max_s=0.;self.control_gap_max_s=0.
        self.last_control=None;self.current_control_gap=0.

    def reject(self, reason):
        self.rejected[reason]+=1;self.invalid_reason=reason
        self.stable_since=None;self.stable_samples=0
        return False

    def observe(self, stamp_ns, ros_ns, received, values=()):
        if not math.isfinite(received):raise ValueError('Invalid receipt clock')
        self.received+=1
        if self.last_ros_ns is not None and ros_ns<self.last_ros_ns-50_000_000:
            self.last_stamp_ns=None;self.last_received=None
            self.stable_since=None;self.stable_samples=0
            self.rejected['clock_jump']+=1
        self.last_ros_ns=ros_ns
        if not all(math.isfinite(x) for x in values):return self.reject('nonfinite_imu')
        if not measurement_is_fresh(stamp_ns,ros_ns,self.timeout):
            return self.reject('measurement_stale_or_clock_mismatch')
        if self.last_stamp_ns is not None and stamp_ns<=self.last_stamp_ns:
            if stamp_ns==self.last_stamp_ns:
                self.rejected['duplicate_stamp']+=1
                return False  # A duplicate does not refresh the watchdog.
            return self.reject('nonmonotonic_measurement')
        if self.last_received is not None:
            gap=received-self.last_received
            if gap<0:return self.reject('receipt_clock_mismatch')
            self.receive_gap_max_s=max(self.receive_gap_max_s,gap)
            if gap>min(.1,self.timeout):self.stable_since=None;self.stable_samples=0
        if self.stable_since is None:self.stable_since=received
        self.last_stamp_ns=int(stamp_ns);self.last_received=received
        self.accepted+=1;self.stable_samples+=1;self.invalid_reason=None
        return True

    def control_tick(self, now):
        self.current_control_gap=0. if self.last_control is None else now-self.last_control
        if self.current_control_gap<0:self.current_control_gap=math.inf
        self.control_gap_max_s=max(self.control_gap_max_s,self.current_control_gap)
        self.last_control=now

    def reason(self, ros_ns, now, require_warmup=True):
        if self.invalid_reason:return self.invalid_reason
        if self.last_received is None:return 'waiting_for_imu'
        if not 0<=now-self.last_received<=self.timeout:return 'receive_timeout'
        if not measurement_is_fresh(self.last_stamp_ns,ros_ns,self.timeout):
            return 'measurement_stale_or_clock_mismatch'
        if self.current_control_gap>self.timeout:return 'control_loop_delay'
        if require_warmup and (self.stable_samples<5 or self.stable_since is None or now-self.stable_since<self.warmup_s):
            return 'imu_warmup'
        return None

    def snapshot(self, ros_ns, now):
        reason=self.reason(ros_ns,now)
        return dict(ready=reason is None,reason=reason or 'ready',received=self.received,
                    accepted=self.accepted,rejected=dict(self.rejected),
                    last_measurement_ns=self.last_stamp_ns,
                    measurement_age_s=(ros_ns-self.last_stamp_ns)*1e-9 if self.last_stamp_ns is not None else None,
                    receipt_age_s=now-self.last_received if self.last_received is not None else None,
                    receive_gap_max_s=self.receive_gap_max_s,
                    control_gap_max_s=self.control_gap_max_s if math.isfinite(self.control_gap_max_s) else None,
                    timeout_s=self.timeout,subscription_reliability='reliable')
