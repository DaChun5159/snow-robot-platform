import copy
import math
import pytest
from snow_robot_gnss.reference import ReferenceEngine, LocalENU, ecef

T = 1_000_000_000

def samples():
    fix = dict(stamp_ns=T, latitude=0., longitude=0., altitude=0., status=2)
    heading = dict(stamp_ns=T, heading=math.pi, pitch=0., baseline_length=.44,
                   valid=True, fixed=True)
    quality = {k: True for k in ('connected', 'communication_ok', 'position_fresh',
               'position_valid', 'position_fixed', 'heading_fresh', 'heading_valid', 'heading_fixed')}
    quality.update(fix_quality=4, position_age=.01, heading_age=.01, differential_age=1.)
    return fix, heading, quality

def engine(verified=True):
    return ReferenceEngine((.02, .22, .36), (.02, -.22, .36), verified)

def test_eastward_trajectory_is_transported_to_vehicle_origin():
    e = engine(); f, h, q = samples()
    p = e.evaluate(f, h, q, T)
    assert (p['x'], p['y'], p['yaw']) == pytest.approx((-.02, -.22, 0.))
    f.update(stamp_ns=T+100_000_000, longitude=math.degrees(2/6378137.))
    h['stamp_ns'] = f['stamp_ns']
    p = e.evaluate(f, h, q, f['stamp_ns'])
    assert (p['x'], p['y']) == pytest.approx((1.98, -.22), abs=1e-6)

def test_rotation_does_not_turn_the_antenna_arc_into_vehicle_translation():
    e = engine(); f, h, q = samples(); p0 = e.evaluate(f, h, q, T)
    f.update(stamp_ns=T+100_000_000,
             longitude=math.degrees(-.24/6378137.),
             latitude=math.degrees(-.20/6335439.32729282))
    h.update(stamp_ns=f['stamp_ns'], heading=math.pi/2)
    p = e.evaluate(f, h, q, f['stamp_ns'])
    assert (p['x'], p['y']) == pytest.approx((p0['x'], p0['y']), abs=1e-6)
    assert p['yaw'] == pytest.approx(math.pi/2)

@pytest.mark.parametrize('change', ['float', 'stale', 'age_unknown', 'skew', 'baseline', 'pitch', 'nan'])
def test_invalid_quality_never_initialises_a_reference(change):
    e=engine(); f,h,q=samples()
    if change=='float': q.update(fix_quality=5, position_fixed=False)
    if change=='stale': q['heading_age']=2.
    if change=='age_unknown': q['differential_age']=float('nan')
    if change=='skew': h['stamp_ns']+=100_000_000
    if change=='baseline': h['baseline_length']=.8
    if change=='pitch': h['pitch']=math.radians(10)
    if change=='nan': f['latitude']=float('nan')
    assert e.evaluate(f,h,q,T) is None
    assert not e.valid and e.enu is None

def test_mounting_verification_duplicate_and_backward_time():
    e=engine(False);f,h,q=samples()
    assert e.evaluate(f,h,q,T) is None and e.enu is None
    e.mounting_verified=True
    assert e.evaluate(f,h,q,T) is not None
    assert e.evaluate(f,h,q,T) is None and e.valid
    f['stamp_ns']-=10;h['stamp_ns']-=10
    assert e.evaluate(f,h,q,T) is None and not e.valid

def test_enu_reference_and_geometry_validation():
    assert ecef(0,0,0)==pytest.approx((6378137,0,0))
    assert LocalENU(0,0,0).horizontal(0,0,100)==pytest.approx((0,0))
    with pytest.raises(ValueError): ecef(91,0,0)
    with pytest.raises(ValueError): ReferenceEngine((0,0,0),(0,0,.44))
