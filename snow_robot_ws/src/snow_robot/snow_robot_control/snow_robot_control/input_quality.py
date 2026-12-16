"""Pure quality gates shared by control adapters; no ROS or model inference."""
import math


class AdaptiveSignalGate:
    """Require fresh enable/valid flags and a new score after re-enabling.

    Receipt times are monotonic seconds. This gates a current scalar score;
    it does not turn that score into a future probability or validate a model.
    """
    def __init__(self, timeout):
        if not math.isfinite(timeout) or timeout<=0:
            raise ValueError('Signal timeout must be finite and positive')
        self.timeout=timeout
        self.enabled=None;self.enabled_at=None;self.valid=None;self.valid_at=None
        self.value=None;self.value_at=None;self.barrier=-math.inf
    def _time(self, now):
        if not math.isfinite(now):raise ValueError('Receipt time must be finite')
        return float(now)
    def _clear(self, now):
        self.value=None;self.value_at=None;self.barrier=max(self.barrier,now)
    def set_enabled(self, value, now):
        if type(value) is not bool:raise ValueError('Enable flag must be boolean')
        now=self._time(now)
        if value is not True or self.enabled is not True:self._clear(now)
        self.enabled=bool(value);self.enabled_at=now
    def set_valid(self, value, now):
        if type(value) is not bool:raise ValueError('Validity flag must be boolean')
        now=self._time(now)
        if value is not True or self.valid is not True:self._clear(now)
        self.valid=bool(value);self.valid_at=now
    def set_score(self, value, now):
        now=self._time(now)
        if not math.isfinite(value) or not 0.<=value<=1.:
            self._clear(now);return False
        self.value=float(value);self.value_at=now;return True
    def evaluate(self, now):
        now=self._time(now)
        if self.enabled is not True:return None,'source_disabled_or_missing'
        if self.valid is not True:return None,'measurement_invalid_or_missing'
        for label,stamp in [('enable',self.enabled_at),('validity',self.valid_at),('score',self.value_at)]:
            if stamp is None:return None,label+'_missing'
            if not 0.<=now-stamp<=self.timeout:return None,label+'_stale'
        if self.value_at<self.barrier:return None,'awaiting_new_score'
        return self.value,'ready'


def normalized_yaw(values):
    if len(values)!=4 or not all(math.isfinite(v) for v in values):
        raise ValueError('Quaternion must contain four finite values')
    scale=max(abs(v) for v in values)
    if scale==0.:raise ValueError('Quaternion must be nonzero')
    q=[v/scale for v in values];norm=math.sqrt(sum(v*v for v in q));x,y,z,w=[v/norm for v in q]
    return math.atan2(2.*(w*z+x*y),1.-2.*(y*y+z*z))


def measurement_is_fresh(stamp_ns, now_ns, timeout_s, future_tolerance_s=.05):
    if stamp_ns<=0 or now_ns<=0 or not math.isfinite(timeout_s) or timeout_s<=0:
        return False
    age=(now_ns-stamp_ns)*1e-9
    return -future_tolerance_s<=age<=timeout_s
