import copy
import math
import pytest
from snow_robot_gnss.reference import ReferenceEngine

T = 10_000_000_000
DT = 100_000_000

def record(p=T, h=T, stamp=T):
    q = {key: True for key in ('connected','communication_ok','position_fresh',
         'position_valid','position_fixed','heading_fresh','heading_valid','heading_fixed')}
    q.update(fix_quality=4, position_age=.01, heading_age=.01,
             differential_age=1., stamp_ns=stamp,
             position_stamp_ns=p, heading_stamp_ns=h)
    return q

def buffers():
    f = {t: dict(stamp_ns=t,latitude=43.,longitude=87.,altitude=800.,status=2)
         for t in (T,T+DT)}
    h = {t: dict(stamp_ns=t,valid=True,fixed=True,heading=math.pi,pitch=0.,
                 baseline_length=.44) for t in (T,T+DT)}
    return f,h

def engine():
    return ReferenceEngine((.02,.22,.36),(.02,-.22,.36),True)

def test_serial_interleaving_uses_exact_previous_pair_without_retiming():
    e=engine();f,h=buffers()
    qualities=[record(),record(p=T+DT,stamp=T+DT)]
    result=e.evaluate_buffered(f,h,qualities,T+DT+10_000_000)
    assert e.valid and result['stamp_ns']==T
    assert e.pair_dt==.075
    assert e.selected_position_stamp_ns==e.selected_heading_stamp_ns==T
    # Once the matching heading is observed, the output really advances.
    qualities.append(record(p=T+DT,h=T+DT,stamp=T+DT+20_000_000))
    result=e.evaluate_buffered(f,h,qualities,T+DT+30_000_000)
    assert result['stamp_ns']==T+DT and e.valid

def test_only_skewed_observations_are_never_accepted():
    e=engine();f,h=buffers()
    assert e.evaluate_buffered(f,h,[record(p=T+DT,stamp=T+DT)],T+DT) is None
    assert not e.valid and e.reason=='position_heading_time_mismatch'

@pytest.mark.parametrize('change,expected',[
    ({'heading_fixed':False},'heading_fixed_false'),
    ({'position_fixed':False,'fix_quality':5},'position_fixed_false'),
    ({'connected':False},'connected_false'),
    ({'position_age':2.},'position_age_invalid'),
    ({'differential_age':6.},'differential_age_invalid'),
    ({'differential_age':float('nan')},'differential_age_invalid'),
])
def test_latest_quality_downgrade_cannot_be_hidden_by_older_fix(change,expected):
    e=engine();f,h=buffers();latest=record(p=T+DT,stamp=T+DT);latest.update(change)
    assert e.evaluate_buffered(f,h,[record(),latest],T+DT) is None
    assert not e.valid and e.reason==expected

def test_quality_is_not_borrowed_from_a_newer_unpaired_record():
    e=engine();f,h=buffers();bad=record();bad['position_fixed']=False
    assert e.evaluate_buffered(f,h,[bad,record(p=T+DT,stamp=T+DT)],T+DT) is None
    assert not e.valid and e.reason=='position_fixed_false'

def test_missing_exact_messages_does_not_infer_a_pair():
    e=engine();f,h=buffers();del h[T]
    assert e.evaluate_buffered(f,h,[record(),record(p=T+DT,stamp=T+DT)],T+DT) is None
    assert not e.valid

def test_delayed_coherent_data_cannot_authorise_a_live_reference():
    e=engine();f,h=buffers();old=record(stamp=T+2_000_000_000)
    # The status may be recent, but the observation itself is two seconds old.
    assert e.evaluate_buffered(f,h,[old],T+2_000_000_000) is None
    assert not e.valid and e.reason=='measurement_clock_or_age_mismatch'

@pytest.mark.parametrize('offset',[-2_000_000_000,100_000_000])
def test_stale_or_future_status_rejects_a_previous_good_pair(offset):
    e=engine();f,h=buffers();latest=record(stamp=T+offset)
    assert e.evaluate_buffered(f,h,[record(),latest],T) is None
    assert not e.valid and e.reason=='quality_stream_stale'
