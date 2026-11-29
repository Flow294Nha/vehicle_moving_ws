"""Planar staging geometry. Does not implement AGV actuator kinematics."""
import math

def wrap(angle):
    return math.atan2(math.sin(angle),math.cos(angle))

def rectangle(x,y,yaw,length,width):
    if not all(math.isfinite(v) for v in (x,y,yaw,length,width)) or length<=0 or width<=0:
        raise ValueError('Finite pose and positive rectangle dimensions required')
    c,s=math.cos(yaw),math.sin(yaw)
    return [(x+c*a-s*b,y+s*a+c*b) for a,b in
            [(-length/2,-width/2),(length/2,-width/2),(length/2,width/2),(-length/2,width/2)]]

def overlap(a,b):
    for polygon in (a,b):
        for p,q in zip(polygon,polygon[1:]+polygon[:1]):
            axis=(p[1]-q[1],q[0]-p[0])
            pa=[x*axis[0]+y*axis[1] for x,y in a];pb=[x*axis[0]+y*axis[1] for x,y in b]
            if max(pa)<min(pb)-1e-10 or max(pb)<min(pa)-1e-10:
                return False
    return True

def validate_profile(profile):
    if profile.get('frame')!='map' or not profile.get('simulation_proxy'):
        raise ValueError('This prototype only supports the explicit map-frame simulation proxy profile')
    for section in ('agv','vehicle'):
        for key in ('length','width'):
            if not math.isfinite(profile[section][key]) or profile[section][key]<=0:
                raise ValueError(section+' '+key+' must be a positive finite metre value')
    for key in ('x','y','yaw'):
        if not math.isfinite(profile['vehicle'][key]):
            raise ValueError('Invalid vehicle pose')
    if not math.isfinite(profile['staging_gap']) or profile['staging_gap']<=0:
        raise ValueError('Positive staging gap required')
    if not math.isfinite(profile['footprint_padding']) or profile['footprint_padding']<0:
        raise ValueError('Invalid footprint padding')

def candidates(profile):
    validate_profile(profile)
    vehicle=profile['vehicle'];agv=profile['agv'];yaw=vehicle['yaw']
    offset=vehicle['length']/2+agv['length']/2+profile['staging_gap']
    # Body forward aligns with vehicle forward for both staging poses. Front
    # entry would require reversing; no underbody movement is commanded here.
    return [dict(side=side,x=vehicle['x']+sign*offset*math.cos(yaw),
        y=vehicle['y']+sign*offset*math.sin(yaw),yaw=wrap(yaw),
        future_entry_requires_reverse=side=='front') for side,sign in [('front',1),('rear',-1)]]

def sampled_path(path,translation_step=.025,rotation_step=.05):
    if not path:
        raise ValueError('Empty path')
    yield path[0]
    for a,b in zip(path,path[1:]):
        delta=wrap(b[2]-a[2]);distance=math.hypot(b[0]-a[0],b[1]-a[1])
        count=max(1,math.ceil(distance/translation_step),math.ceil(abs(delta)/rotation_step))
        for i in range(1,count+1):
            w=i/count
            yield (a[0]+w*(b[0]-a[0]),a[1]+w*(b[1]-a[1]),wrap(a[2]+w*delta))

def footprint_clear(pose,profile,grid):
    agv=profile['agv'];padding=profile['footprint_padding']
    polygon=rectangle(*pose,agv['length']+2*padding,agv['width']+2*padding)
    v=profile['vehicle'];car=rectangle(v['x'],v['y'],v['yaw'],v['length'],v['width'])
    if overlap(polygon,car):
        return False,'vehicle_envelope_intersection'
    # Grid is ROS costmap row-major, no rotated grid origins in this prototype.
    res=grid['resolution'];ox,oy=grid['origin'];nx,ny=grid['width'],grid['height']
    ix0=math.floor((min(p[0] for p in polygon)-ox)/res)
    ix1=math.floor((max(p[0] for p in polygon)-ox)/res)
    iy0=math.floor((min(p[1] for p in polygon)-oy)/res)
    iy1=math.floor((max(p[1] for p in polygon)-oy)/res)
    if ix0<0 or iy0<0 or ix1>=nx or iy1>=ny:
        return False,'footprint_outside_costmap'
    for iy in range(iy0,iy1+1):
        for ix in range(ix0,ix1+1):
            cost=grid['data'][iy*nx+ix]
            if cost>=254:
                cell=rectangle(ox+(ix+.5)*res,oy+(iy+.5)*res,0.,res,res)
                if overlap(polygon,cell):
                    return False,'lethal_or_unknown_costmap_cell'
    return True,'clear'

def assess_path(path,goal,profile,grid):
    if not path or math.hypot(path[-1][0]-goal['x'],path[-1][1]-goal['y'])>.12:
        return dict(accepted=False,reason='planner_endpoint_not_staging_goal')
    # Explicit terminal footprint even if the global planner path has different yaw.
    ok,reason=footprint_clear((goal['x'],goal['y'],goal['yaw']),profile,grid)
    if not ok:return dict(accepted=False,reason=reason)
    samples=0
    for pose in sampled_path(path):
        ok,reason=footprint_clear(pose,profile,grid);samples+=1
        if not ok:return dict(accepted=False,reason=reason,samples_checked=samples)
    length=sum(math.hypot(a[0]-b[0],a[1]-b[1]) for a,b in zip(path,path[1:]))
    return dict(accepted=True,reason='sampled_geometric_footprint_clear',length_m=length,
        samples_checked=samples,kinematic_feasibility_verified=False)
