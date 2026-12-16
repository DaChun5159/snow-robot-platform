"""Quality-gated planar antenna-to-vehicle reference; independent of the EKF."""
import math

def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

def ecef(latitude, longitude, altitude):
    if not all(math.isfinite(v) for v in (latitude, longitude, altitude)):
        raise ValueError('non_finite_position')
    if not -90 <= latitude <= 90 or not -180 <= longitude <= 180:
        raise ValueError('invalid_latitude_longitude')
    lat, lon = math.radians(latitude), math.radians(longitude)
    a, e2 = 6378137., 6.6943799901413165e-3
    radius = a/math.sqrt(1-e2*math.sin(lat)**2)
    return ((radius+altitude)*math.cos(lat)*math.cos(lon),
            (radius+altitude)*math.cos(lat)*math.sin(lon),
            (radius*(1-e2)+altitude)*math.sin(lat))

class LocalENU:
    def __init__(self, latitude, longitude, altitude):
        self.origin = (latitude, longitude, altitude)
        self.xyz = ecef(*self.origin)
        lat, lon = math.radians(latitude), math.radians(longitude)
        self.east = (-math.sin(lon), math.cos(lon), 0.)
        self.north = (-math.sin(lat)*math.cos(lon),
                      -math.sin(lat)*math.sin(lon), math.cos(lat))

    def horizontal(self, latitude, longitude, altitude):
        delta = tuple(a-b for a, b in zip(ecef(latitude, longitude, altitude), self.xyz))
        return tuple(sum(a*b for a, b in zip(axis, delta))
                     for axis in (self.east, self.north))

class ReferenceEngine:
    def __init__(self, main_xyz, aux_xyz, mounting_verified=False,
                 reverse_baseline=False, heading_offset_rad=0.,
                 max_pair_dt_s=.075, max_sample_age_s=1.,
                 max_differential_age_s=5., baseline_tolerance_m=.05,
                 max_baseline_pitch_deg=5., use_imu_pitch_screen=False,
                 max_imu_tilt_deg=5., max_imu_pair_dt_s=.075,
                 pitch_sigma_multiplier=3., pitch_mount_tolerance_deg=1.,
                 max_pitch_std_deg=3., max_pitch_residual_deg=10.,
                 baseline_pitch_sign=0):
        if len(main_xyz) != 3 or len(aux_xyz) != 3 or not all(
                math.isfinite(v) for v in (*main_xyz, *aux_xyz)):
            raise ValueError('invalid_mount_geometry')
        delta = tuple(a-b for a, b in zip(aux_xyz, main_xyz))
        self.baseline = math.sqrt(sum(v*v for v in delta))
        if math.hypot(delta[0], delta[1]) < .05:
            raise ValueError('baseline_has_no_horizontal_direction')
        self.baseline_vector = delta
        self.main_xy = tuple(main_xyz[:2])
        self.use_imu_pitch_screen = bool(use_imu_pitch_screen)
        self.max_imu_tilt = math.radians(max_imu_tilt_deg)
        self.imu_pair_dt = max_imu_pair_dt_s
        self.pitch_sigma_multiplier = pitch_sigma_multiplier
        self.pitch_mount_tolerance = math.radians(pitch_mount_tolerance_deg)
        self.max_pitch_std = math.radians(max_pitch_std_deg)
        self.max_pitch_residual = math.radians(max_pitch_residual_deg)
        self.baseline_pitch_sign = baseline_pitch_sign
        self.pitch_diagnostics = None
        if baseline_pitch_sign not in (-1,0,1) or not all(math.isfinite(v) and v>0 for v in
            (self.max_imu_tilt,self.imu_pair_dt,pitch_sigma_multiplier,self.pitch_mount_tolerance,self.max_pitch_std,self.max_pitch_residual)):
            raise ValueError('invalid_imu_pitch_screen_settings')
        self.baseline_yaw = math.atan2(delta[1], delta[0])
        if reverse_baseline:
            self.baseline_yaw = wrap(self.baseline_yaw+math.pi)
        self.heading_offset = heading_offset_rad
        self.mounting_verified = mounting_verified
        self.pair_dt, self.max_age = max_pair_dt_s, max_sample_age_s
        self.max_diff_age = max_differential_age_s
        self.baseline_tolerance = baseline_tolerance_m
        self.max_pitch = math.radians(max_baseline_pitch_deg)
        if not (math.isfinite(heading_offset_rad) and all(
                math.isfinite(v) and v > 0 for v in
                (self.pair_dt, self.max_age, self.max_diff_age,
                 self.baseline_tolerance, self.max_pitch))):
            raise ValueError('invalid_reference_limits')
        self.enu = None
        self.last_stamp = None
        self.valid = False
        self.reason = 'waiting_for_samples'
        self.candidate_yaw = None

    def quality_reason(self, quality):
        for field in ('connected', 'communication_ok', 'position_fresh',
                      'position_valid', 'position_fixed', 'heading_fresh',
                      'heading_valid', 'heading_fixed'):
            if not quality.get(field, False):
                return field+'_false'
        if quality.get('fix_quality') != 4:
            return 'position_not_rtk_fixed'
        for key in ('position_age', 'heading_age'):
            age = quality.get(key, float('nan'))
            if not math.isfinite(age) or not 0 <= age <= self.max_age:
                return key+'_invalid'
        age = quality.get('differential_age', float('nan'))
        if not math.isfinite(age) or not 0 <= age <= self.max_diff_age:
            return 'differential_age_invalid'
        return None

    def evaluate_buffered(self, fixes, headings, qualities, now_ns, attitudes=None):
        """Wait for a coherent observed pair without hiding newer bad quality.

        Each quality record still refers to its exact position/heading stamps.
        A serial read may expose (position[n+1], heading[n]) before heading[n+1]
        arrives. Use the newest coherent record already received, within the
        original age/skew limits; never borrow quality from a different sample.
        The latest record is checked first so a FLOAT/disconnect immediately
        invalidates an older FIX pair.
        """
        self.valid = False
        self.pitch_diagnostics = None
        self.selected_position_stamp_ns = None
        self.selected_heading_stamp_ns = None
        if not qualities:
            self.reason = 'waiting_for_quality'
            return None

        def aged(q):
            dt = (now_ns-q['stamp_ns'])*1e-9
            if not -.05 <= dt <= self.max_age:
                return None
            values = dict(q)
            for key in ('position_age', 'heading_age'):
                values[key] += max(0., dt)
            return values

        latest = aged(qualities[-1])
        if latest is None:
            self.reason = 'quality_stream_stale'
            return None
        reason = self.quality_reason(latest)
        if reason:
            self.reason = reason
            return None
        if min(latest['position_stamp_ns'], latest['heading_stamp_ns']) <= 0:
            self.reason = 'missing_measurement_time'
            return None
        mismatch = False
        for q in reversed(qualities):
            p, h = q['position_stamp_ns'], q['heading_stamp_ns']
            if p not in fixes or h not in headings:
                continue
            if abs(p-h)*1e-9 > self.pair_dt:
                mismatch = True
                continue
            values = aged(q)
            if values is None:
                self.reason = 'quality_stream_stale'
                return None
            self.selected_position_stamp_ns = p
            self.selected_heading_stamp_ns = h
            attitude = None
            if self.use_imu_pitch_screen:
                if not attitudes:
                    self.reason = 'waiting_for_imu'; return None
                attitude = min(attitudes.values(), key=lambda x:abs(x['stamp_ns']-h))
                if abs(attitude['stamp_ns']-h)*1e-9 > self.imu_pair_dt:
                    self.reason = 'imu_heading_time_mismatch'; return None
            return self.evaluate(fixes[p], headings[h], values, now_ns, attitude)
        self.reason = ('position_heading_time_mismatch' if mismatch
                       else 'waiting_for_measurement_pair')
        return None

    def pitch_reason(self, heading, attitude):
        if not self.use_imu_pitch_screen:
            return 'outside_planar_pitch_screen' if abs(heading['pitch'])>self.max_pitch else None
        if not attitude:return 'waiting_for_imu'
        r,p=attitude['roll'],attitude['pitch']
        if not all(math.isfinite(v) for v in (r,p)):return 'imu_attitude_invalid'
        if max(abs(r),abs(p))>self.max_imu_tilt:return 'imu_tilt_outside_collection_limit'
        if abs(attitude['stamp_ns']-heading['stamp_ns'])*1e-9>self.imu_pair_dt:return 'imu_heading_time_mismatch'
        variance=heading.get('pitch_variance',float('nan'))
        if not math.isfinite(variance) or variance<=0:return 'heading_pitch_uncertainty_unknown'
        std=math.sqrt(variance)
        if std>self.max_pitch_std:return 'heading_pitch_uncertainty_high'
        bx,by,bz=self.baseline_vector
        z=-math.sin(p)*bx+math.cos(p)*math.sin(r)*by+math.cos(p)*math.cos(r)*bz
        expected=math.asin(max(-1.,min(1.,z/self.baseline)))
        # A signed convention requires a physical height-step validation. Until
        # then use magnitude consistency; never estimate an offset from bad RTK.
        residual=abs(heading['pitch']-self.baseline_pitch_sign*expected) if self.baseline_pitch_sign else abs(abs(heading['pitch'])-abs(expected))
        limit=min(self.max_pitch_residual,self.pitch_mount_tolerance+self.pitch_sigma_multiplier*std)
        self.pitch_diagnostics=dict(mode='signed' if self.baseline_pitch_sign else 'magnitude',
            predicted_magnitude_deg=math.degrees(abs(expected)),observed_pitch_deg=math.degrees(heading['pitch']),
            residual_deg=math.degrees(residual),limit_deg=math.degrees(limit),receiver_std_deg=math.degrees(std),
            body_roll_deg=math.degrees(r),body_pitch_deg=math.degrees(p),screening_only=True)
        return 'baseline_imu_pitch_inconsistent' if residual>limit else None

    def evaluate(self, fix, heading, quality, now_ns, attitude=None):
        self.valid = False
        reason = self.quality_reason(quality)
        if reason:
            self.reason = reason
            return None
        if not heading.get('valid') or not heading.get('fixed'):
            self.reason = 'heading_not_rtk_fixed'
            return None
        if fix.get('status', -1) < 0:
            self.reason = 'invalid_position_status'
            return None
        ptime, htime = fix['stamp_ns'], heading['stamp_ns']
        if ptime <= 0 or htime <= 0:
            self.reason = 'missing_measurement_time'
            return None
        if abs(ptime-htime)*1e-9 > self.pair_dt:
            self.reason = 'position_heading_time_mismatch'
            return None
        if abs(now_ns-ptime)*1e-9 > self.max_age:
            self.reason = 'measurement_clock_or_age_mismatch'
            return None
        length, pitch, azimuth = (heading[k] for k in
                                   ('baseline_length', 'pitch', 'heading'))
        if not all(math.isfinite(v) for v in (length, pitch, azimuth)):
            self.reason = 'non_finite_heading'
            return None
        if not 0 <= azimuth < 2*math.pi:
            self.reason = 'invalid_baseline_azimuth'
            return None
        if abs(length-self.baseline) > self.baseline_tolerance:
            self.reason = 'baseline_length_mismatch'
            return None
        reason = self.pitch_reason(heading, attitude)
        if reason:
            self.reason = reason
            return None
        try:
            ecef(fix['latitude'], fix['longitude'], fix['altitude'])
        except ValueError as exc:
            self.reason = str(exc)
            return None
        yaw = wrap(math.pi/2-azimuth-self.baseline_yaw+self.heading_offset)
        self.candidate_yaw = yaw
        if not self.mounting_verified:
            self.reason = 'mounting_direction_not_verified'
            return None
        if self.last_stamp is not None and ptime < self.last_stamp:
            self.reason = 'non_monotonic_measurement_time'
            return None
        self.valid = True
        if ptime == self.last_stamp:
            self.reason = 'ready_no_new_sample'
            return None
        if self.enu is None:
            self.enu = LocalENU(fix['latitude'], fix['longitude'], fix['altitude'])
        x, y = self.enu.horizontal(fix['latitude'], fix['longitude'], fix['altitude'])
        rx, ry = self.main_xy
        x -= math.cos(yaw)*rx-math.sin(yaw)*ry
        y -= math.sin(yaw)*rx+math.cos(yaw)*ry
        self.last_stamp = ptime
        self.reason = 'ready'
        return dict(stamp_ns=ptime, x=x, y=y, yaw=yaw)
