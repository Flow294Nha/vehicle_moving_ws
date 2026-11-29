#!/usr/bin/env python3
"""Plan vehicle exterior staging goals; optional simulation-proxy navigation."""
import argparse
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import uuid
from perimeter_core import candidates,assess_path,footprint_clear,wrap
from localization_quality import LocalizationQuality,ENDPOINT_PROTOCOL,endpoint_scan_check

def persist_endpoint_message(folder,message,aligned_receipt,gate_receipt,check):
    """Lossless serialization of the exact task-used message, after task decisions."""
    import hashlib,json
    from rclpy.serialization import serialize_message
    data=bytes(serialize_message(message))
    packet=folder/'endpoint_amcl.cdr';temporary=folder/'endpoint_amcl.cdr.tmp'
    temporary.write_bytes(data);temporary.replace(packet)
    metadata=dict(protocol='exact_task_endpoint_amcl_cdr_v1',schema='geometry_msgs/msg/PoseWithCovarianceStamped',serialization='ROS2 CDR reserialization of exact received message',sample_stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,frame=message.header.frame_id,aligned_receipt=aligned_receipt,gate_receipt=gate_receipt,sample_check=check,sha256=hashlib.sha256(data).hexdigest(),bytes=len(data),origin='Exact first new aligned message used by original v2 check; no selection by covariance, no synthetic estimate')
    (folder/'endpoint_amcl.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2)+'\n')
    return dict(protocol=metadata['protocol'],stored=True,message_file=packet.name,metadata_file='endpoint_amcl.json',sample_stamp_ns=metadata['sample_stamp_ns'],sha256=metadata['sha256'])

def poll_navigation_refresh(state):
    future=state.get('_future')
    if future is not None and future.done():
        try:future.result();state['ack_count']+=1
        except Exception:state['error_count']+=1
        state['_future']=None

def maybe_refresh_navigation(client,state,sample,assessment,result_future,now_ns,max_age_s):
    """Request a genuine next-scan update only while the observed nav result is pending."""
    poll_navigation_refresh(state)
    age=assessment.get('age_s')
    if result_future.done() or sample is None or assessment.get('state') not in ('nominal','degraded') or age is None or not (state['trigger_age_s']<=age<max_age_s):return
    if state.get('_future') is not None or state['last_requested_sample_stamp_ns']==sample['stamp_ns'] or not client.service_is_ready():return
    state['last_requested_sample_stamp_ns']=sample['stamp_ns']
    try:
        state['_future']=client.call_async(__import__('std_srvs.srv',fromlist=['Empty']).Empty.Request())
        state['request_count']+=1
        if state['first_request_sim_ns'] is None:state['first_request_sim_ns']=now_ns
        state['last_request_sim_ns']=now_ns
    except Exception:state['error_count']+=1

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def wait_single_simulation_publishers(node,spin_once,timeout_s=5.,now=time.monotonic):
    """Bound DDS discovery of missing publishers; never tolerate duplicates."""
    start=now();history=[]
    topics={'clock':'/clock','truth':'/experiment/truth/robot_a'}
    while True:
        counts={name:node.count_publishers(topic) for name,topic in topics.items()}
        elapsed=now()-start
        if not history or history[-1]['counts']!=counts:
            history.append(dict(elapsed_wall_s=elapsed,counts=counts))
        if any(value>1 for value in counts.values()):
            return dict(accepted=False,reason='duplicate_simulation_publishers',counts=counts,history=history)
        if all(value==1 for value in counts.values()):
            return dict(accepted=True,reason='single_simulation_publishers',counts=counts,history=history)
        if elapsed>=timeout_s:
            return dict(accepted=False,reason='simulation_publishers_not_discovered',counts=counts,history=history)
        spin_once(node,timeout_sec=min(.05,timeout_s-elapsed))

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data,ReliabilityPolicy,HistoryPolicy
    from rclpy.action import ActionClient
    from geometry_msgs.msg import PoseStamped,PoseWithCovarianceStamped
    from nav_msgs.msg import Path as PathMsg,Odometry
    from nav2_msgs.action import ComputePathToPose,NavigateToPose
    from nav2_msgs.srv import GetCostmap
    from lifecycle_msgs.srv import GetState
    from visualization_msgs.msg import Marker,MarkerArray
    from tf2_ros import Buffer,TransformListener
    from ament_index_python.packages import get_package_share_directory
    from std_srvs.srv import Empty
    from rcl_interfaces.srv import ListParameters,GetParameters
    from rclpy.parameter import parameter_value_to_python
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side',choices=['auto','front','rear'],default='auto')
    parser.add_argument('--execute-proxy',action='store_true',help='Simulation proxy only; never controls the real steer module')
    args=parser.parse_args()
    diagnostic_mode=os.environ.get('AGV_PERIMETER_DIAGNOSTICS','')
    if diagnostic_mode not in ('','particle_cloud_v1'):
        parser.error('Unsupported AGV_PERIMETER_DIAGNOSTICS mode')
    collect_diagnostics=diagnostic_mode=='particle_cloud_v1'
    package=Path(get_package_share_directory('agv_perimeter_nav'))
    profile=json.loads((package/'config/profile.json').read_text())
    goals=candidates(profile)
    rclpy.init();node=Node('perimeter_staging_task',parameter_overrides=[Parameter('use_sim_time',value=True)])
    tf_node=Node('perimeter_staging_tf_listener',enable_rosout=False,start_parameter_services=False)
    buffer=Buffer();listener=TransformListener(buffer,tf_node,spin_thread=True)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    marker_pub=node.create_publisher(MarkerArray,'/perimeter/staging_markers',qos)
    path_pub=node.create_publisher(PathMsg,'/perimeter/selected_path',qos)
    truth=[None];odom=[None];amcl=[None];amcl_receipt=[None];trace=[];quality_trace=[]
    aligned_message=[None];aligned_receipt=[None];endpoint_message=[None];endpoint_aligned_receipt=[None];endpoint_gate_receipt=[None];endpoint_check=[None]
    ingestion=dict(received_count=0,alignment_attempt_count=0,alignment_failure_count=0,aligned_count=0,latest_receipt=None,first_alignment_error=None,last_alignment_error=None,last_aligned_stamp_ns=None)
    quality_config=profile.get('localization_guard',{}).get('thresholds',{})
    quality=LocalizationQuality(quality_config)
    def receive(msg):
        truth[0]=msg;p=msg.pose.position
        trace.append([msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,p.x,p.y,yaw(msg.pose.orientation)])
    truth_sub=node.create_subscription(PoseStamped,'/experiment/truth/robot_a',receive,qos_profile_sensor_data)
    odom_sub=node.create_subscription(Odometry,'/odom',lambda msg:odom.__setitem__(0,msg),qos_profile_sensor_data)
    def receive_amcl(msg):
        amcl[0]=msg
        amcl_receipt[0]=dict(stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
            sim_ns=node.get_clock().now().nanoseconds,wall_ns=time.monotonic_ns())
        ingestion['received_count']+=1;ingestion['latest_receipt']=dict(amcl_receipt[0])
    amcl_sub=node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',receive_amcl,QoSProfile(depth=5,history=HistoryPolicy.KEEP_LAST,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE))
    planner=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
    navigator=ActionClient(node,NavigateToPose,'/navigate_to_pose')
    output_root=Path(os.environ.get('AGV_PERIMETER_RUNS', Path.home()/'ltc_nav_ws/data/perimeter')).expanduser().resolve()
    folder=output_root/('run_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:8])
    folder.mkdir(parents=True,exist_ok=False)
    data_root=output_root
    if not (data_root/'COLCON_IGNORE').exists():(data_root/'COLCON_IGNORE').write_text('')
    shutil.copytree(package,folder/'package_snapshot',ignore=shutil.ignore_patterns('__pycache__'))
    (folder/'package_snapshot/COLCON_IGNORE').write_text('')
    shutil.copy2(__file__,folder/'perimeter_task.py')
    shutil.copy2(Path(__file__).resolve().parent/'perimeter_core.py',folder/'perimeter_core.py')
    shutil.copy2(Path(__file__).resolve().parent/'localization_quality.py',folder/'localization_quality.py')
    report=dict(task='vehicle_exterior_staging',simulation_proxy=True,real_agv_kinematics_verified=False,
                requested_side=args.side,execution_requested=args.execute_proxy,underbody_entry_commanded=False,candidates=[])
    bag=None;bag_log=None;handle=None;grid=None;result_future=None
    navigation_refresh_client=None
    navigation_refresh=dict(trigger_age_s=2.5,request_count=0,ack_count=0,error_count=0,first_request_sim_ns=None,last_request_sim_ns=None,last_requested_sample_stamp_ns=None,_future=None)
    def await_result(future,timeout=20):
        deadline=time.monotonic()+timeout
        while not future.done():
            if time.monotonic()>deadline:
                raise RuntimeError('ROS operation timed out')
            rclpy.spin_once(node,timeout_sec=.05)
        return future.result()
    def service(name,kind,request):
        client=node.create_client(kind,name)
        try:
            if not client.wait_for_service(timeout_sec=15):raise RuntimeError('Service missing: '+name)
            return await_result(client.call_async(request))
        finally:node.destroy_client(client)
    def parameter_snapshot():
        snapshot=dict(protocol='read_only_runtime_parameters_v1',stamp_ns=node.get_clock().now().nanoseconds,nodes={})
        for server in ('amcl','controller_server','planner_server'):
            listing=service('/'+server+'/list_parameters',ListParameters,ListParameters.Request())
            names=sorted(listing.result.names)
            request=GetParameters.Request();request.names=names
            response=service('/'+server+'/get_parameters',GetParameters,request)
            if len(response.values)!=len(names):raise RuntimeError('Incomplete parameter snapshot: '+server)
            snapshot['nodes'][server]={name:parameter_value_to_python(value) for name,value in zip(names,response.values)}
        return snapshot
    def pose(x,y,angle):
        p=PoseStamped();p.header.frame_id='map';p.header.stamp=node.get_clock().now().to_msg()
        p.pose.position.x=float(x);p.pose.position.y=float(y)
        p.pose.orientation.z=math.sin(angle/2);p.pose.orientation.w=math.cos(angle/2)
        return p
    def update_quality():
        if amcl[0] is None:return
        msg=amcl[0];stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if quality.last is not None and stamp==quality.last['stamp_ns']:return
        if msg.header.frame_id!='map':raise RuntimeError('AMCL pose is not in map frame')
        ingestion['alignment_attempt_count']+=1
        try:tf=buffer.lookup_transform('odom','base_footprint',rclpy.time.Time.from_msg(msg.header.stamp))
        except Exception as ingestion_error:
            ingestion['alignment_failure_count']+=1
            event=dict(query_stamp_ns=stamp,sim_ns=node.get_clock().now().nanoseconds,error=type(ingestion_error).__name__+': '+str(ingestion_error))
            if ingestion['first_alignment_error'] is None:ingestion['first_alignment_error']=event
            ingestion['last_alignment_error']=event
            return  # Original behavior, no fallback or extra lookup.
        ingestion['aligned_count']+=1;ingestion['last_aligned_stamp_ns']=stamp
        p=msg.pose.pose.position;t=tf.transform.translation
        row=quality.update(stamp,(p.x,p.y,yaw(msg.pose.pose.orientation)),(t.x,t.y,yaw(tf.transform.rotation)),list(msg.pose.covariance))
        if row:
            quality_trace.append(row)
            aligned_message[0]=msg
            aligned_receipt[0]=dict(amcl_receipt[0]) if amcl_receipt[0] else None
    try:
        for server in ('controller_server','planner_server','bt_navigator'):
            if service('/'+server+'/get_state',GetState,GetState.Request()).current_state.id!=3:
                raise RuntimeError(server+' not active; wait for launch to finish')
        if args.execute_proxy:
            report['publisher_preflight']=wait_single_simulation_publishers(node,rclpy.spin_once)
            print('PUBLISHER PREFLIGHT: '+json.dumps(report['publisher_preflight']),flush=True)
            if not report['publisher_preflight']['accepted']:
                raise RuntimeError('Expected one clock and one simulation truth publisher: '+json.dumps(report['publisher_preflight']))
            qos_file=folder/'recording_qos.yaml'
            qos_file.write_text(''.join(f'{topic}:\n  durability: transient_local\n  reliability: reliable\n  history: keep_last\n  depth: 10\n' for topic in ['/map','/tf_static','/perimeter/staging_markers','/perimeter/selected_path']))
            bag_log=(folder/'recorder.log').open('w')
            contact_config=json.loads((package/'config/contact_manifest.json').read_text()) if (package/'config/contact_manifest.json').exists() else None
            topics=['/clock','/scan','/map','/odom','/amcl_pose','/tf','/tf_static','/cmd_vel','/cmd_vel_smoothed','/experiment/truth/robot_a','/perimeter/staging_markers','/perimeter/selected_path','/navigate_to_pose/_action/feedback','/navigate_to_pose/_action/status']
            if contact_config:topics += [e['topic'] for e in contact_config['sensors']]
            excluded_topics=[x for x in topics if x.startswith('/experiment/contacts/')or x=='/navigate_to_pose/_action/feedback']
            topics=[x for x in topics if x not in excluded_topics]
            report['recording_topic_policy']=dict(protocol='essential_terminal_evidence_v1',excluded_topics=excluded_topics,motion_or_acceptance_changed=False)
            extra_record_args=[]
            if collect_diagnostics:
                topics.append('/particle_cloud');extra_record_args.append('--include-hidden-topics')
                with qos_file.open('a') as stream:
                    stream.write('/particle_cloud:\n  durability: volatile\n  reliability: best_effort\n  history: keep_last\n  depth: 100\n')
                report['diagnostic_collection']=dict(protocol=diagnostic_mode,passive_only=True,
                    hidden_action_topics_enabled=True,initialization_unchanged=True,
                    runtime_parameter_snapshot='runtime_parameters_before_goal.json')
                snapshot=parameter_snapshot()
                (folder/'runtime_parameters_before_goal.json').write_text(json.dumps(snapshot,indent=2))
                (folder/'recording_topics.json').write_text(json.dumps(dict(topics=topics,include_hidden_topics=True),indent=2))
            # Trial-only queue override for the independent truth recorder.
            with qos_file.open('a') as stream:
                stream.write('/experiment/truth/robot_a:\n  durability: volatile\n  reliability: reliable\n  history: keep_last\n  depth: 1000\n')
            report['recording_truth_qos_override']=dict(topic='/experiment/truth/robot_a',depth=1000,history='keep_last',reliability='reliable',durability='volatile',changes_motion_or_acceptance=False)
            bag=subprocess.Popen(['ros2','bag','record','--use-sim-time',*extra_record_args,
                '--qos-profile-overrides-path',str(qos_file),'-o',str(folder/'bag'),*topics],
                stdout=bag_log,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+30
            while True:
                rclpy.spin_once(node,timeout_sec=.05)
                log=(folder/'recorder.log').read_text(errors='replace')
                required_subscriptions=['/clock','/experiment/truth/robot_a','/perimeter/selected_path']
                if collect_diagnostics:required_subscriptions+=['/particle_cloud','/navigate_to_pose/_action/status']
                if 'Sim time /clock found, starting recording.' in log and all("Subscribed to topic '"+t+"'" in log for t in required_subscriptions):break
                if bag.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Recorder startup failed')
            report['recording_truth_qos_observed']=[dict(node=info.node_name,depth=int(info.qos_profile.depth),history=info.qos_profile.history.name,reliability=info.qos_profile.reliability.name,durability=info.qos_profile.durability.name) for info in node.get_subscriptions_info_by_topic('/experiment/truth/robot_a') if info.node_name=='rosbag2_recorder']
            report['startup_sequence']=dict(protocol='recorder_before_initial_update_v1',recorder_ready_stamp_ns=node.get_clock().now().nanoseconds)

            # Resolve stationary localization before obtaining the planning start.
            # This does not request physical movement or reset the robot pose.
            initial_before_stamp=(amcl[0].header.stamp.sec*10**9+amcl[0].header.stamp.nanosec) if amcl[0] is not None else None
            initial_request_wall=time.monotonic_ns()
            report['startup_sequence'].update(initial_request_stamp_ns=node.get_clock().now().nanoseconds,initial_request_count=1,before_stamp_ns=initial_before_stamp)
            service('/request_nomotion_update',Empty,Empty.Request())
            deadline=time.monotonic()+12
            while True:
                rclpy.spin_once(node,timeout_sec=.05);update_quality()
                assessment=quality.assess(node.get_clock().now().nanoseconds)
                new_initial=(quality.last is not None and (initial_before_stamp is None or quality.last['stamp_ns']>initial_before_stamp) and amcl_receipt[0] is not None and amcl_receipt[0]['wall_ns']>=initial_request_wall)
                if new_initial:
                    if assessment['state']!='nominal':raise RuntimeError('Initial fresh localization: '+assessment['reason'])
                    break
                if assessment['state']=='lost' and quality.fatal:raise RuntimeError('Localization preflight: '+assessment['reason'])
                if time.monotonic()>deadline:raise RuntimeError('Localization preflight: '+assessment['reason'])
            report['localization_preflight']=quality.summary(node.get_clock().now().nanoseconds)
        deadline=time.monotonic()+15
        while True:
            rclpy.spin_once(node,timeout_sec=.05)
            try:
                tf=buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
                break
            except Exception:
                if time.monotonic()>deadline:raise RuntimeError('map to base_footprint TF unavailable')
        start=pose(tf.transform.translation.x,tf.transform.translation.y,yaw(tf.transform.rotation))
        costmap=service('/global_costmap/get_costmap',GetCostmap,GetCostmap.Request()).map
        m=costmap.metadata
        if costmap.header.frame_id!='map' or abs(yaw(m.origin.orientation))>1e-6 or m.resolution<=0:
            raise RuntimeError('Expected axis-aligned map-frame costmap')
        grid=dict(resolution=float(m.resolution),width=m.size_x,height=m.size_y,
            origin=[m.origin.position.x,m.origin.position.y],data=list(costmap.data))
        if len(grid['data'])!=grid['width']*grid['height']:
            raise RuntimeError('Costmap dimensions mismatch')
        (folder/'planning_costmap.json').write_text(json.dumps(grid))
        markers=MarkerArray()
        for i,goal in enumerate(goals):
            marker=Marker();marker.header=start.header;marker.ns='exterior_staging';marker.id=i
            marker.type=Marker.ARROW;marker.action=Marker.ADD
            marker.pose=pose(goal['x'],goal['y'],goal['yaw']).pose
            marker.pose.position.z=.15;marker.scale.x=.8;marker.scale.y=.12;marker.scale.z=.12
            marker.color.a=1.;marker.color.g=1. if goal['side']=='rear' else .4;marker.color.b=1.
            markers.markers.append(marker)
        marker_pub.publish(markers)
        if not planner.wait_for_server(timeout_sec=15):raise RuntimeError('ComputePathToPose missing')
        successful=[]
        for goal in goals:
            entry=dict(goal)
            if args.side!='auto' and goal['side']!=args.side:
                entry.update(accepted=False,reason='not_requested');report['candidates'].append(entry);continue
            free,why=footprint_clear((goal['x'],goal['y'],goal['yaw']),profile,grid)
            if not free:
                entry.update(accepted=False,reason=why);report['candidates'].append(entry);continue
            request=ComputePathToPose.Goal();request.goal=pose(goal['x'],goal['y'],goal['yaw'])
            request.start=start;request.use_start=True;request.planner_id='GridBased'
            planning_handle=await_result(planner.send_goal_async(request))
            if not planning_handle.accepted:
                entry.update(accepted=False,reason='planner_goal_rejected');report['candidates'].append(entry);continue
            future=planning_handle.get_result_async()
            try:
                response=await_result(future,20)
            except Exception:
                await_result(planning_handle.cancel_goal_async(),5);raise
            error_code=getattr(response.result,'error_code',None)
            if response.status!=4 or error_code not in (None,0):
                entry.update(accepted=False,reason='global_planner_failed',error_code=error_code)
            else:
                path=response.result.path
                if path.header.frame_id!='map':raise RuntimeError('Unexpected planned path frame')
                points=[(p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation)) for p in path.poses]
                entry.update(assess_path(points,goal,profile,grid));entry['path_xyyaw']=points
                if entry['accepted']:successful.append((entry,path))
            report['candidates'].append(entry)
        if not successful:raise RuntimeError('No exterior staging path passed sampled footprint checks')
        selected,path=min(successful,key=lambda item:item[0]['length_m'])
        report['selected']={k:v for k,v in selected.items() if k!='path_xyyaw'}
        path_pub.publish(path)
        print('SELECTED: '+json.dumps(report['selected']),flush=True)
        print('PLAN ONLY: no goal sent. Use --execute-proxy only for this Gazebo proxy.' if not args.execute_proxy else 'SIMULATION PROXY EXECUTION',flush=True)
        if args.execute_proxy:
            if not navigator.wait_for_server(timeout_sec=15):raise RuntimeError('NavigateToPose missing')
            update_quality()
            if quality.assess(node.get_clock().now().nanoseconds)['state']!='nominal':
                raise RuntimeError('Localization quality changed before goal submission')
            request=NavigateToPose.Goal();request.pose=pose(selected['x'],selected['y'],selected['yaw'])
            report['localization_before_goal']=quality.summary(node.get_clock().now().nanoseconds)
            report['goal_sent_stamp_ns']=node.get_clock().now().nanoseconds
            handle=await_result(navigator.send_goal_async(request))
            if not handle.accepted:raise RuntimeError('Navigation goal rejected')
            result_future=handle.get_result_async();deadline=time.monotonic()+300
            navigation_refresh_client=node.create_client(Empty,'/request_nomotion_update')
            while not result_future.done():
                rclpy.spin_once(node,timeout_sec=.05)
                update_quality();assessment=quality.assess(node.get_clock().now().nanoseconds)
                if assessment['state'] in ('lost','waiting'):
                    raise RuntimeError('Localization guard stopped task: '+assessment['reason'])
                if time.monotonic()>deadline:raise RuntimeError('Navigation wall-time limit')
                maybe_refresh_navigation(navigation_refresh_client,navigation_refresh,quality.last,assessment,result_future,node.get_clock().now().nanoseconds,quality.config['max_age_s'])
                if truth[0] is not None:
                    t=truth[0].header.stamp.sec*10**9+truth[0].header.stamp.nanosec
                    if abs(node.get_clock().now().nanoseconds-t)>500_000_000:raise RuntimeError('Stale simulation truth')
                    p=truth[0].pose.position
                    clear,reason=footprint_clear((p.x,p.y,yaw(truth[0].pose.orientation)),profile,grid)
                    if not clear:raise RuntimeError('Observed configured footprint violation: '+reason)
            result=result_future.result();report['navigation_status']=result.status
            report['navigation_result_stamp_ns']=node.get_clock().now().nanoseconds
            # Record settling and independently check the simulator reference point.
            settling_start=node.get_clock().now().nanoseconds
            deadline=time.monotonic()+1
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.05);update_quality()
            # A motion-triggered AMCL sample may precede the final small turn.
            # Request once; poses carry scan acquisition timestamps, which can
            # precede the request. Require a newly received, bounded-age sample
            # acquired during settling. Never wait for covariance to pass.
            before_stamp=quality.last['stamp_ns'] if quality.last else None
            observation=dict(protocol=ENDPOINT_PROTOCOL,settling_start_ns=settling_start,
                before=quality.summary(node.get_clock().now().nanoseconds),fresh_sample_received=False,
                request_count=0,service_causality_verified=False)
            speed_before=math.hypot(odom[0].twist.twist.linear.x,odom[0].twist.twist.linear.y) if odom[0] else None
            rate_before=abs(odom[0].twist.twist.angular.z) if odom[0] else None
            observation['stationary_before']=speed_before is not None and speed_before<=.02 and rate_before<=.04
            if observation['stationary_before']:
                client=node.create_client(Empty,'/request_nomotion_update')
                try:
                    if not client.wait_for_service(timeout_sec=15):raise RuntimeError('No-motion update service missing')
                    request_wall=time.monotonic_ns()
                    observation.update(request_stamp_ns=node.get_clock().now().nanoseconds,
                        request_wall_ns=request_wall,request_count=1)
                    await_result(client.call_async(Empty.Request()))
                    observation['service_ack_stamp_ns']=node.get_clock().now().nanoseconds
                finally:node.destroy_client(client)
                deadline=time.monotonic()+12
                while time.monotonic()<deadline:
                    rclpy.spin_once(node,timeout_sec=.05);update_quality()
                    if quality.last is not None and (before_stamp is None or quality.last['stamp_ns']>before_stamp):
                        check=endpoint_scan_check(quality.last['stamp_ns'],before_stamp,settling_start,
                            request_wall,amcl_receipt[0],quality.config['future_tolerance_s'])
                        observation['sample_check']=check
                        observation['fresh_sample_received']=check['accepted']
                        endpoint_message[0]=aligned_message[0]
                        endpoint_aligned_receipt[0]=aligned_receipt[0]
                        endpoint_gate_receipt[0]=dict(amcl_receipt[0]) if amcl_receipt[0] else None
                        endpoint_check[0]=dict(check)
                        break  # One new observation, whether its quality passes or fails.
                    if quality.fatal:break
            observation['after']=quality.summary(node.get_clock().now().nanoseconds)
            report['endpoint_localization_observation']=observation
            if truth[0] is None:raise RuntimeError('No truth for endpoint verification')
            truth_stamp=truth[0].header.stamp.sec*10**9+truth[0].header.stamp.nanosec
            if abs(node.get_clock().now().nanoseconds-truth_stamp)>500_000_000:
                raise RuntimeError('Endpoint truth is stale')
            p=truth[0].pose.position;angle=yaw(truth[0].pose.orientation)
            distance=math.hypot(p.x-selected['x'],p.y-selected['y']);angle_error=abs(wrap(angle-selected['yaw']))
            speed=math.hypot(odom[0].twist.twist.linear.x,odom[0].twist.twist.linear.y) if odom[0] else None
            angular=abs(odom[0].twist.twist.angular.z) if odom[0] else None
            report['endpoint']=dict(x=p.x,y=p.y,yaw=angle,truth_stamp_ns=truth_stamp,
                evaluation_stamp_ns=node.get_clock().now().nanoseconds,position_error_m=distance,yaw_error_rad=angle_error,
                measured_speed_mps=speed,measured_yaw_rate_radps=angular)
            report['staging_reached']=bool(result.status==4 and distance<=.15 and angle_error<=.10 and speed is not None and speed<=.02 and angular<=.04)
            observation['stationary_after']=speed is not None and speed<=.02 and angular<=.04
            report['localization_quality_accepted']=bool(observation['fresh_sample_received'] and observation['stationary_before'] and observation['stationary_after']
                and quality.assess(node.get_clock().now().nanoseconds)['state']=='nominal')
            report['task_accepted']=report['staging_reached'] and report['localization_quality_accepted']
            report['physical_collision_free_verified']=False
        else:
            # Give transient-local RViz subscribers a chance to receive the plan.
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
    except BaseException as exc:
        report['error']=str(exc) or type(exc).__name__
        if handle is not None:
            try:
                cancellation=await_result(handle.cancel_goal_async(),5)
                report['cancel_acknowledged']=bool(cancellation.goals_canceling)
                if result_future is not None and not result_future.done():
                    cancelled=await_result(result_future,5);report['navigation_status']=cancelled.status
                elif result_future is not None:
                    report['navigation_status']=result_future.result().status
            except Exception:pass
        report['task_accepted']=False
    finally:
        report['localization_guard']=quality.summary(node.get_clock().now().nanoseconds)
        report['localization_ingestion_summary']=ingestion
        report['amcl_subscription_qos']=dict(reliability=amcl_sub.qos_profile.reliability.name,history=amcl_sub.qos_profile.history.name,depth=amcl_sub.qos_profile.depth,durability=amcl_sub.qos_profile.durability.name)
        report['amcl_publisher_qos']=[dict(node=info.node_name,reliability=info.qos_profile.reliability.name,history=info.qos_profile.history.name,depth=info.qos_profile.depth,durability=info.qos_profile.durability.name) for info in node.get_publishers_info_by_topic('/amcl_pose')]
        poll_navigation_refresh(navigation_refresh)
        report['navigation_measurement_refresh']={k:v for k,v in navigation_refresh.items() if not k.startswith('_')}
        report['navigation_measurement_refresh']['pending_at_finalization']=navigation_refresh['_future'] is not None
        if endpoint_message[0] is not None:
            try:report['endpoint_sample_persistence']=persist_endpoint_message(folder,endpoint_message[0],endpoint_aligned_receipt[0],endpoint_gate_receipt[0],endpoint_check[0])
            except Exception as capture_error:report['endpoint_sample_persistence']=dict(protocol='exact_task_endpoint_amcl_cdr_v1',stored=False,error=type(capture_error).__name__+': '+str(capture_error))
        with (folder/'localization_trace.json').open('w') as stream:json.dump(quality_trace,stream,indent=2)
        if bag is not None and bag.poll() is None:
            bag.send_signal(signal.SIGINT)
            try:bag.wait(timeout=30)
            except subprocess.TimeoutExpired:
                bag.terminate();bag.wait(timeout=10);report['forced_bag_shutdown']=True
        if bag_log:bag_log.close()
        report['bag_finalized']=(folder/'bag/metadata.yaml').exists()
        with (folder/'truth_trace.csv').open('w',newline='') as stream:
            writer=csv.writer(stream);writer.writerow(['stamp_ns','x','y','yaw']);writer.writerows(trace)
        (folder/'report.json').write_text(json.dumps(report,indent=2))
        print('SAVED: '+str(folder),flush=True)
        print('RESULT: '+json.dumps({k:v for k,v in report.items() if k in ('error','navigation_status','endpoint','staging_reached','localization_quality_accepted','task_accepted')}),flush=True)
        tf_worker_shutdown=listener.executor.shutdown(timeout_sec=2.)
        listener.dedicated_listener_thread.join(timeout=5.)
        tf_worker_closed=not listener.dedicated_listener_thread.is_alive()
        with (folder/'tf_worker_cleanup.json').open('w') as worker_file:json.dump(dict(protocol='dedicated_tf_listener_worker_v1',completed=bool(tf_worker_shutdown) and tf_worker_closed,thread_stopped=tf_worker_closed,executor_shutdown_completed=bool(tf_worker_shutdown),same_stamp_lookup_preserved=True,worker_node=listener.node.get_name(),worker_node_use_sim_time=listener.node.get_parameter('use_sim_time').value),worker_file,indent=2)
        if tf_worker_closed:listener.node.destroy_node()
        if navigation_refresh_client is not None:node.destroy_client(navigation_refresh_client)
        planner.destroy();navigator.destroy();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if report.get('error'):raise RuntimeError(report['error'])

if __name__=='__main__':
    main()
