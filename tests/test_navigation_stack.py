"""Actual Humble SLAM + Nav2 processes with synthetic room/odometry, no hardware."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from geometry_msgs.msg import TransformStamped,Twist,PoseStamped,PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import ComputePathToPose,NavigateToPose
from std_srvs.srv import Trigger
from std_msgs.msg import String
from roscar_interfaces.msg import VoiceCommand
from roscar_interfaces.srv import AuthorizeMotion,SetControlMode
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from tf2_msgs.msg import TFMessage
from voice_command_router.router_node import VoiceCommandRouter

rclpy.init();n=Node('navigation_stack_fixture')
executor=SingleThreadedExecutor();executor.add_node(n)
voice=None
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
odom=n.create_publisher(Odometry,'/odom',10);scan=n.create_publisher(LaserScan,'/scan',10)
map_pub=n.create_publisher(OccupancyGrid,'/map',q)
tf=TransformBroadcaster(n);static=StaticTransformBroadcaster(n)
laser=TransformStamped();laser.header.frame_id='base_footprint';laser.child_frame_id='laser';laser.transform.rotation.w=1.
static.sendTransform(laser)
seen_maps=[];raw=[];final=[]
n.create_subscription(OccupancyGrid,'/map',lambda m:seen_maps.append(m),q)
n.create_subscription(Twist,'/navigation/cmd_vel_raw',lambda m:raw.append(m),10)
n.create_subscription(Twist,'/cmd_vel',lambda m:final.append(m),10)
mode='mapping';procs=[];started=time.monotonic()

def feed():
    stamp=n.get_clock().now().to_msg()
    o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_footprint';o.pose.pose.orientation.w=1.
    o.pose.pose.position.x=min(1.,(time.monotonic()-started)*.05) if mode=='mapping' else 0.
    odom.publish(o)
    t=TransformStamped();t.header=o.header;t.child_frame_id='base_footprint';t.transform.rotation.w=1.;t.transform.translation.x=o.pose.pose.position.x;tf.sendTransform(t)
    s=LaserScan();s.header.stamp=stamp;s.header.frame_id='laser';s.angle_min=-math.pi;s.angle_increment=2*math.pi/360;s.angle_max=s.angle_min+359*s.angle_increment;s.range_min=.05;s.range_max=10.;s.scan_time=.1
    s.ranges=[float(5/max(abs(math.cos(s.angle_min+i*s.angle_increment)),abs(math.sin(s.angle_min+i*s.angle_increment)))) for i in range(360)];scan.publish(s)

n.create_timer(.05,feed)
def wait(predicate,seconds=30):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        executor.spin_once(timeout_sec=.03)
        if predicate():return
    raise AssertionError('Timed out: '+str(predicate)+' map samples='+str([(len(m.data),min(m.data,default=-2),max(m.data,default=-2)) for m in seen_maps[-3:]]))
def launch(args,name):
    log=open('/tmp/'+name+'.log','w');p=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);procs.append((p,log));return p

def stop(p):
    os.killpg(p.pid,signal.SIGINT)
    try:p.wait(timeout=10)
    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()

try:
    from ament_index_python.packages import get_package_share_directory
    params=str(Path(get_package_share_directory('navigation_bringup'))/'config/slam.yaml')
    p=launch(['ros2','run','slam_toolbox','async_slam_toolbox_node','--ros-args','--params-file',params],'slam-test')
    wait(lambda:any(len(m.data)>0 and 100 in m.data for m in seen_maps),40)
    print('PASS actual SLAM Toolbox generated occupied/free room map',flush=True)
    stop(p);mode='external'
    # External mode's fixture map is fixed in odom. Publishing this as a static
    # transform avoids independent TF cache updates racing RPP's exact-time lookup.
    map_tf=n.create_publisher(TFMessage,'/tf_static',q)
    fixed=TransformStamped();fixed.header.frame_id='map';fixed.child_frame_id='odom';fixed.transform.rotation.w=1.
    map_tf.publish(TFMessage(transforms=[fixed]))
    m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg();m.info.resolution=.05;m.info.width=240;m.info.height=240;m.info.origin.position.x=-6.;m.info.origin.position.y=-6.;m.info.origin.orientation.w=1.
    data=[]
    for y in range(240):
        for x in range(240):
            wx=-6+(x+.5)*.05;wy=-6+(y+.5)*.05
            data.append(100 if x in (0,239) or y in (0,239) or (1.3<wx<1.7 and abs(wy)<.6) else 0)
    m.data=data;map_pub.publish(m)
    p=launch(['ros2','launch','navigation_bringup','navigation.launch.py','lidar:=n10p','mode:=external','publish_odom_tf:=false'],'nav2-test')
    planner=ActionClient(n,ComputePathToPose,'compute_path_to_pose')
    wait(lambda:planner.server_is_ready(),50)
    # Server discovery precedes lifecycle activation; wait for costmaps to settle.
    until=time.monotonic()+6;wait(lambda:time.monotonic()>until,10)
    goal=ComputePathToPose.Goal();goal.goal.header.frame_id='map';goal.goal.header.stamp=n.get_clock().now().to_msg();goal.goal.pose.position.x=3.5;goal.goal.pose.orientation.w=1.;goal.planner_id='GridBased'
    f=planner.send_goal_async(goal);wait(f.done);h=f.result();assert h.accepted
    f=h.get_result_async();wait(f.done);result=f.result();assert result.status==4,result
    poses=result.result.path.poses;assert len(poses)>20
    assert max(abs(p.pose.position.y) for p in poses)>.9,'Planner did not detour around wall'
    # Forward-only Dubins path: no cusps, curvature within the 0.4 m turning radius (sampled
    # over >=0.2 m windows so smoothing noise does not dominate).
    pts=[(p.pose.position.x,p.pose.position.y) for p in poses];thin=[pts[0]]
    for q in pts[1:]:
        if math.hypot(q[0]-thin[-1][0],q[1]-thin[-1][1])>=.2:thin.append(q)
    heads=[math.atan2(b[1]-a[1],b[0]-a[0]) for a,b in zip(thin,thin[1:])]
    for (a,b),h0,h1 in zip(zip(thin[1:],thin[2:]),heads,heads[1:]):
        turn=abs(math.atan2(math.sin(h1-h0),math.cos(h1-h0)))
        assert turn<math.pi/2,'Path reverses direction'
        assert turn/max(math.hypot(b[0]-a[0],b[1]-a[1]),1e-6)<=1.5/.4,'Path tighter than turning radius'
    print('PASS actual Smac Hybrid-A* (Dubins, R=0.4 m) path detours around obstacle, poses='+str(len(poses)),flush=True)
    nav=ActionClient(n,NavigateToPose,'navigate_to_pose');wait(nav.server_is_ready)
    g=NavigateToPose.Goal();g.pose=goal.goal
    f=nav.send_goal_async(g);wait(f.done);h=f.result();assert h.accepted
    wait(lambda:any(abs(v.linear.x)+abs(v.angular.z)>.001 for v in raw),20)
    assert not any(abs(v.linear.x)+abs(v.angular.z)>.00001 for v in final),'Unexpected final motion'
    assert all(v.linear.x>=-1e-6 for v in raw),'Pure pursuit reversed'
    assert not any(abs(v.angular.z)>.01 and v.linear.x<.005 for v in raw),'Rotation in place on a car-like base'
    f=h.cancel_goal_async();wait(f.done)
    f=h.get_result_async();wait(f.done)
    client=n.create_client(Trigger,'/navigation/start_follow');wait(client.service_is_ready)
    f=client.call_async(Trigger.Request());wait(f.done);assert not f.result().success
    print('PASS actual BT/RPP commands use isolated raw topic, forward-only without in-place rotation; uncalibrated follow rejected; final velocity zero',flush=True)
    stop(p)
    # Goal task: no camera, motion_guard EXTERNAL. Test-only safety file with confirmations.
    import yaml
    safety=yaml.safe_load(Path(get_package_share_directory('motion_guard'),'config/safety.yaml').read_text())
    # This threaded ROS fixture shares the VM with build/test workloads. Avoid
    # scheduling starvation masking the goal transitions. The bridge suite still
    # exercises expiry with the production time bound.
    safety['/**']['ros__parameters'].update(geometry_confirmed=True,mount_calibrated=True,
                                           stopping_model_confirmed=True,request_timeout_s=.6)
    Path('/tmp/goal-safety.yaml').write_text(yaml.safe_dump(safety))
    states=[];guard=[]
    n.create_subscription(String,'/navigation/state',lambda m:states.append(m.data),10)
    n.create_subscription(String,'/control/state',lambda m:guard.append(m.data),10)
    goal_pub=n.create_publisher(PoseStamped,'/navigation/goal_pose',10)
    voice_pub=n.create_publisher(VoiceCommand,'/voice/command',10)
    voice=VoiceCommandRouter(parameter_overrides=[Parameter('enabled',value=False),
                                                   Parameter('voice_estop_enabled',value=False)])
    executor.add_node(voice)
    p=launch(['ros2','launch','navigation_bringup','navigation.launch.py','lidar:=n10p','mode:=external',
              'publish_odom_tf:=false','task:=goal','motion_enabled:=true','emergency_kws_required:=false',
              'safety_config:=/tmp/goal-safety.yaml'],'goal-test')
    nav=ActionClient(n,NavigateToPose,'navigate_to_pose');wait(nav.server_is_ready,50)
    until=time.monotonic()+6;wait(lambda:time.monotonic()>until,10)
    target=PoseStamped();target.header.frame_id='map';target.pose.position.x=.5;target.pose.orientation.w=1.
    target.header.stamp=n.get_clock().now().to_msg();goal_pub.publish(target)
    wait(lambda:any('authorize_motion_guard_external_first' in s for s in states),10)
    mode_client=n.create_client(SetControlMode,'/control/set_mode');wait(mode_client.service_is_ready)
    f=mode_client.call_async(SetControlMode.Request(mode='EXTERNAL'));wait(f.done);assert f.result().success,f.result()
    epoch=f.result().authority_epoch
    until=time.monotonic()+1;wait(lambda:time.monotonic()>until,5)  # fresh zero requests
    auth=n.create_client(AuthorizeMotion,'/control/authorize');wait(auth.service_is_ready)
    f=auth.call_async(AuthorizeMotion.Request(authority_epoch=epoch,mode='EXTERNAL'));wait(f.done)
    assert f.result().success,f.result().message+' / '+(guard[-1] if guard else '')
    wait(lambda:guard and json.loads(guard[-1]).get('authority_state')=='ARMED_MANUAL',5)
    wait(lambda:states and json.loads(states[-1]).get('ready')
         and json.loads(states[-1]).get('armed_epoch')==epoch,5)

    def new_goal():
        final.clear();raw.clear()
        target.header.stamp=n.get_clock().now().to_msg();goal_pub.publish(target)
        try:
            wait(lambda:any(abs(v.linear.x)>.01 for v in final),20)
        except AssertionError as exc:
            raise AssertionError(f'Goal output missing: guard={guard[-1:]}, navigation={states[-1:]}, '
                                 f'raw_peak={max((abs(v.linear.x) for v in raw), default=0.)}') from exc
    new_goal()
    for v in final:
        assert v.linear.x>=-1e-6,'Reversing on goal navigation'
        assert abs(v.angular.z)<=.5+1e-6,'Angular limit exceeded'
        assert abs(v.angular.z)<=abs(v.linear.x)/.4+1e-6,'Final command tighter than turning radius'
    cancel=n.create_client(Trigger,'/navigation/cancel_goal');wait(cancel.service_is_ready)
    f=cancel.call_async(Trigger.Request());wait(f.done);assert f.result().success
    until=time.monotonic()+1.5;wait(lambda:time.monotonic()>until,5);final.clear()
    until=time.monotonic()+1;wait(lambda:time.monotonic()>until,5)
    assert final and all(abs(v.linear.x)+abs(v.angular.z)<1e-9 for v in final),'Motion after cancel'
    assert json.loads(guard[-1]).get('authority_state')=='ARMED_MANUAL',guard[-1]
    assert json.loads(states[-1]).get('reason')=='operator_cancel',states[-1]
    print('PASS goal task: rejected before EXTERNAL authorization, guarded car-like /cmd_vel while navigating, zero after cancel',flush=True)
    new_goal()
    voice_pub.publish(VoiceCommand(action='STOP', request_id='navigation-stop'))
    wait(lambda:guard and json.loads(guard[-1]).get('command_mode')=='IDLE'
         and states and not json.loads(states[-1]).get('active'),5)
    final.clear()
    until=time.monotonic()+.5;wait(lambda:time.monotonic()>until,2)
    assert final and all(abs(v.linear.x)+abs(v.angular.z)<1e-9 for v in final),'Motion after voice STOP'
    print('PASS stop-only voice router disarms goal navigation and clears commanded motion',flush=True)
    executor.remove_node(voice);voice.destroy_node();voice=None
    stop(p);mode='localization';n.destroy_publisher(map_pub);n.destroy_publisher(map_tf)
    Path('/tmp/navigation-map.pgm').write_bytes(b'P5\n240 240\n255\n'+bytes(0 if v==100 else 254 for v in data))
    Path('/tmp/navigation-map.yaml').write_text(yaml.safe_dump(dict(image='navigation-map.pgm',resolution=.05,origin=[-6.,-6.,0.],negate=0,occupied_thresh=.65,free_thresh=.25)))
    poses=[]
    n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m:poses.append(m),10)
    initial=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    def initialize():
        if poses:return
        m=PoseWithCovarianceStamped();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg();m.pose.pose.orientation.w=1.
        m.pose.covariance[0]=.25;m.pose.covariance[7]=.25;m.pose.covariance[35]=.1;initial.publish(m)
    timer=n.create_timer(1.,initialize)
    p=launch(['ros2','launch','navigation_bringup','navigation.launch.py','lidar:=n10p','mode:=localization','map:=/tmp/navigation-map.yaml','publish_odom_tf:=false'],'amcl-test')
    wait(lambda:len(poses)>0,40)
    assert all(math.isfinite(v) for v in (poses[-1].pose.pose.position.x,poses[-1].pose.pose.position.y))
    print('PASS actual map_server + AMCL activation and initial-pose localization output',flush=True)

finally:
    for p,log in reversed(procs):
        if p.poll() is None:stop(p)
        log.close()
    if voice is not None:voice.destroy_node()
    executor.shutdown();n.destroy_node();rclpy.shutdown()
