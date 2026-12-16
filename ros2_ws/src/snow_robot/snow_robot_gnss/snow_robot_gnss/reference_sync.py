"""Convert exact ROS observation/status caches for the shared time-pair gate."""

def stamp_ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


def evaluate_ros_samples(engine, fixes, headings, statuses, now_ns, imus=None):
    quality_fields = ('connected', 'communication_ok', 'position_fresh',
                      'position_valid', 'position_fixed', 'heading_fresh',
                      'heading_valid', 'heading_fixed', 'fix_quality',
                      'position_age', 'heading_age', 'differential_age')
    quality = []
    for msg in statuses:
        q = {key: getattr(msg, key) for key in quality_fields}
        q.update(stamp_ns=stamp_ns(msg.header.stamp),
                 position_stamp_ns=stamp_ns(msg.position_stamp),
                 heading_stamp_ns=stamp_ns(msg.heading_stamp))
        quality.append(q)
    positions = {key: dict(stamp_ns=key, latitude=m.latitude,
                          longitude=m.longitude, altitude=m.altitude,
                          status=m.status.status) for key, m in fixes.items()}
    directions = {key: dict(stamp_ns=key, valid=m.valid, fixed=m.fixed,
                           heading=m.heading, pitch=m.pitch,
                           baseline_length=m.baseline_length,pitch_variance=m.pitch_variance)
                  for key, m in headings.items()}
    attitudes = {}
    if imus:
        import math
        for key,m in imus.items():
            q=m.orientation
            if (m.orientation_covariance[0]<0 or not all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w))
                    or not .8<=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<=1.2):continue
            attitudes[key]=dict(stamp_ns=key,roll=math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y)),
                                pitch=math.asin(max(-1.,min(1.,2*(q.w*q.y-q.z*q.x)))))
    return engine.evaluate_buffered(positions, directions, quality, now_ns, attitudes)
