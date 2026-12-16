import copy,math
import pytest
from snow_robot_gnss.reference import ReferenceEngine
from test_reference import samples,T

def engine(**kw):
 return ReferenceEngine((0,.2,0),(0,-.2,0),True,use_imu_pitch_screen=True,**kw)
def sample(roll=0.,pitch=0.,observed=0.,std=2.):
 f,h,q=samples();h.update(pitch=math.radians(observed),pitch_variance=math.radians(std)**2)
 a=dict(stamp_ns=T,roll=math.radians(roll),pitch=math.radians(pitch));return f,h,q,a

def test_ground_tilt_and_receiver_noise_replace_the_absolute_five_degree_rule():
 e=engine();f,h,q,a=sample(roll=2.,observed=7.,std=2.)
 assert e.evaluate(f,h,q,T,a) is not None
 assert e.valid and e.pitch_diagnostics['residual_deg']==pytest.approx(5.)
 assert e.pitch_diagnostics['limit_deg']==pytest.approx(7.)

def test_large_disagreement_is_still_rejected():
 e=engine();f,h,q,a=sample(observed=15.,std=2.)
 assert e.evaluate(f,h,q,T,a) is None and e.reason=='baseline_imu_pitch_inconsistent'

@pytest.mark.parametrize('std,reason',[(10.,'heading_pitch_uncertainty_high'),(0.,'heading_pitch_uncertainty_unknown')])
def test_bad_reported_uncertainty_never_expands_the_gate_without_limit(std,reason):
 e=engine();f,h,q,a=sample(std=std)
 assert e.evaluate(f,h,q,T,a) is None and e.reason==reason

def test_true_vehicle_tilt_is_not_excused_by_good_rtk():
 e=engine();f,h,q,a=sample(roll=6.)
 assert e.evaluate(f,h,q,T,a) is None and e.reason=='imu_tilt_outside_collection_limit'

def test_imu_must_be_available_and_time_matched():
 e=engine();f,h,q,a=sample()
 assert e.evaluate(f,h,q,T) is None and e.reason=='waiting_for_imu'
 a['stamp_ns']+=100000000
 assert e.evaluate(f,h,q,T,a) is None and e.reason=='imu_heading_time_mismatch'

def test_unknown_pitch_sign_only_uses_magnitude_consistency():
 for sign in (-1.,1.):
  e=engine();f,h,q,a=sample(roll=4.,observed=sign*5.,std=.5)
  assert e.evaluate(f,h,q,T,a) is not None
  assert e.pitch_diagnostics['mode']=='magnitude'

def test_physically_verified_sign_can_use_signed_residual():
 e=engine(baseline_pitch_sign=1);f,h,q,a=sample(roll=4.,observed=5.,std=.5)
 assert e.evaluate(f,h,q,T,a) is None and e.reason=='baseline_imu_pitch_inconsistent'

def test_imu_is_used_for_screening_and_does_not_replace_reference_pose():
 f,h,q,a=sample(roll=0.);e=engine();p0=e.evaluate(f,h,q,T,a)
 f,h,q,a=sample(roll=1.);e=engine();p1=e.evaluate(f,h,q,T,a)
 assert p1==p0

def test_float_quality_is_rejected_before_any_pitch_screen():
 e=engine();f,h,q,a=sample(observed=7.);q['heading_fixed']=False
 assert e.evaluate(f,h,q,T,a) is None and e.reason=='heading_fixed_false'
