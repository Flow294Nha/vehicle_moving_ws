"""Simulation localization diagnostics; thresholds are engineering guards, not safety certification."""
import math

POLICY='amcl_quality_guard_v1'
ENDPOINT_PROTOCOL='one_post_stop_bounded_scan_update_v2'
ENDPOINT_MAX_SCAN_AGE_S=.5
DEFAULTS=dict(max_age_s=5.,future_tolerance_s=.1,nominal_position_std_m=.15,nominal_yaw_std_rad=.10,
    stop_position_std_m=.75,stop_yaw_std_rad=.50,max_innovation_m=.50,max_innovation_rad=.35)

def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def compose(a,b):
    c,s=math.cos(a[2]),math.sin(a[2])
    return (a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],wrap(a[2]+b[2]))
def inverse(a):
    c,s=math.cos(a[2]),math.sin(a[2])
    return (-c*a[0]-s*a[1],s*a[0]-c*a[1],-a[2])

def endpoint_scan_check(stamp_ns,before_stamp_ns,settling_start_ns,request_wall_ns,receipt, future_tolerance_s=.1):
    """Check a newly received scan-stamped pose, not service/scan time ordering.

    A no-motion request has no scan ID in its response. This establishes bounded
    freshness and receipt ordering, not proof that the service caused the update.
    Covariance acceptance is deliberately evaluated separately.
    """
    if receipt is None or receipt['stamp_ns']!=stamp_ns:
        return dict(accepted=False,reason='receipt_not_matched')
    if before_stamp_ns is not None and stamp_ns<=before_stamp_ns:
        return dict(accepted=False,reason='not_newer_than_before')
    if receipt['wall_ns']<request_wall_ns:
        return dict(accepted=False,reason='received_before_request')
    age=(receipt['sim_ns']-stamp_ns)/1e9
    reason=('scan_precedes_settling' if stamp_ns<settling_start_ns else
            'scan_stamp_in_future' if age < -future_tolerance_s else
            'scan_too_old_at_receipt' if age>ENDPOINT_MAX_SCAN_AGE_S else
            'new_pose_with_bounded_scan_age')
    return dict(accepted=reason=='new_pose_with_bounded_scan_age',reason=reason,
        scan_age_at_receipt_s=age,max_scan_age_s=ENDPOINT_MAX_SCAN_AGE_S,
        sample_stamp_ns=stamp_ns,receipt_sim_ns=receipt['sim_ns'],
        receipt_wall_ns=receipt['wall_ns'])

class LocalizationQuality:
    def __init__(self,config=None):
        self.config=dict(DEFAULTS);self.config.update(config or {})
        if any(not math.isfinite(v) or v<=0 for v in self.config.values()):raise ValueError('Invalid guard threshold')
        for nominal,stop in [('nominal_position_std_m','stop_position_std_m'),('nominal_yaw_std_rad','stop_yaw_std_rad')]:
            if self.config[nominal]>=self.config[stop]:raise ValueError('Nominal threshold must be below stop threshold')
        self.last=None;self.previous=None;self.fatal=None;self.samples=0
    def update(self,stamp_ns,map_pose,odom_pose,covariance):
        if self.last is not None and stamp_ns==self.last['stamp_ns']:return None
        reason=None
        values=tuple(map_pose)+tuple(odom_pose)+tuple(covariance)
        if len(map_pose)!=3 or len(odom_pose)!=3 or len(covariance)!=36 or any(not math.isfinite(v) for v in values):
            reason='invalid_localization_values'
        elif self.last is not None and stamp_ns<self.last['stamp_ns']:
            reason='nonincreasing_localization_stamp'
        if reason:
            self.fatal=self.fatal or reason
            return dict(stamp_ns=stamp_ns,state='lost',reason=reason)
        a,d=covariance[0],covariance[7];b=(covariance[1]+covariance[6])/2
        eigen_min=(a+d-math.hypot(a-d,2*b))/2
        eigen_max=(a+d+math.hypot(a-d,2*b))/2
        if abs(covariance[1]-covariance[6])>1e-6 or eigen_min < -1e-8 or covariance[35]<-1e-8:
            self.fatal=self.fatal or 'invalid_localization_covariance'
        position_std=math.sqrt(max(0,eigen_max));yaw_std=math.sqrt(max(0,covariance[35]))
        innovation_m=innovation_rad=0.
        if self.previous is not None:
            old_map,old_odom=self.previous
            predicted=compose(old_map,compose(inverse(old_odom),odom_pose))
            innovation_m=math.hypot(predicted[0]-map_pose[0],predicted[1]-map_pose[1])
            innovation_rad=abs(wrap(predicted[2]-map_pose[2]))
        if position_std>self.config['stop_position_std_m'] or yaw_std>self.config['stop_yaw_std_rad']:
            self.fatal=self.fatal or 'localization_uncertainty_above_stop_limit'
        if innovation_m>self.config['max_innovation_m'] or innovation_rad>self.config['max_innovation_rad']:
            self.fatal=self.fatal or 'motion_compensated_localization_jump'
        self.samples+=1;self.previous=(tuple(map_pose),tuple(odom_pose))
        self.last=dict(stamp_ns=stamp_ns,position_std_m=position_std,yaw_std_rad=yaw_std,
            innovation_m=innovation_m,innovation_rad=innovation_rad)
        return dict(self.last,**self.assess(stamp_ns))
    def assess(self,now_ns):
        if self.fatal:return dict(state='lost',reason=self.fatal)
        if self.last is None:return dict(state='waiting',reason='no_aligned_amcl_sample')
        age=(now_ns-self.last['stamp_ns'])/1e9
        if age < -self.config['future_tolerance_s']:return dict(state='lost',reason='localization_stamp_in_future',age_s=age)
        if age>self.config['max_age_s']:return dict(state='lost',reason='localization_stale',age_s=age)
        degraded=self.last['position_std_m']>self.config['nominal_position_std_m'] or self.last['yaw_std_rad']>self.config['nominal_yaw_std_rad']
        return dict(state='degraded' if degraded else 'nominal',reason='uncertainty_above_nominal_limit' if degraded else 'within_engineering_limits',age_s=age)
    def summary(self,now_ns):
        return dict(policy=POLICY,config=self.config,samples=self.samples,last_sample=self.last,
            assessment=self.assess(now_ns),latched_fatal_reason=self.fatal,
            limitation='Estimator covariance and odometry consistency do not prove localization accuracy or hardware safety')
