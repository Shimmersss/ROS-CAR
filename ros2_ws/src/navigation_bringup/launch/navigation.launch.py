"""Local navigation stack; never opens chassis ports or automatically arms motion.

lidar:=mid360 (default) uses MID360 + Point-LIO odometry, a MID360 LaserScan and, for
localization, small_gicp against a saved map cloud. lidar:=n10p keeps the N10P/AMCL chain."""
from pathlib import Path
import math
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from motion_guard.safety import SafetyConfig, directional_bounds
from navigation_bringup import mid360_launch
from navigation_bringup import last_pose
from navigation_bringup.speed_gears import SPEEDS, check_profile
from navigation_bringup.guard_profile import guard_parameters, read_safety

LIO_ODOM='/navigation/lio_odom'
LOCAL_MARGIN_M=.01


def start(context):
    get=lambda k:LaunchConfiguration(k).perform(context)
    root=Path(get_package_share_directory('navigation_bringup'))
    lidar=get('lidar');mid360=lidar=='mid360'
    odom_tf=get('publish_odom_tf');scan_arg=get('guard_scan_required')
    if mid360:
        if get('with_radar')=='true':raise ValueError('with_radar starts N10P /scan; not allowed with lidar:=mid360')
        if odom_tf=='true':raise ValueError('lidar:=mid360 owns odom->base_footprint; publish_odom_tf must be auto/false')
        cfg=mid360_launch.load(get('mid360_config'))
        if cfg['mount'].get('confirmed') is not True:
            raise ValueError('MID360 mount unconfirmed: measure base_footprint->mid360, set mount.confirmed in a private '
                             'copy of mid360.yaml and pass mid360_config:=...; use mid360_sensor.launch.py for bring-up')
    odom_tf=(odom_tf=='true') if odom_tf!='auto' else not mid360
    task=get('task')  # follow: guarded person following (FOLLOW); goal: map goals via EXTERNAL
    if get('runtime_gateway')=='true' and task!='goal':raise ValueError('runtime_gateway needs task:=goal')
    maneuvers=get('ackermann_maneuvers')=='true'
    directional=get('directional_clearance')=='true'
    if (maneuvers or directional) and (task!='goal' or not mid360 or scan_arg=='false'
                                      or (get('with_guard')!='true' and get('runtime_gateway')!='true')):
        raise ValueError('Ackermann maneuvers and directional clearance require task:=goal and the MID360 scan guard')
    turn_radius=float(get('min_turn_radius_m'))
    if not math.isfinite(turn_radius) or not .1<=turn_radius<=5.:
        raise ValueError('min_turn_radius_m must be within [0.1, 5] m for the car-like chassis')
    safety=read_safety(get('safety_config'))
    nav_speed=float(get('nav_speed_mps')) or float(safety['max_linear_mps'])
    dynamic = get('nav_controller') == 'mppi'
    if dynamic:
        if not (maneuvers and directional and get('mode') == 'localization'
                and get('runtime_gateway') == 'true' and get('rectangular_footprint') == 'true'):
            raise ValueError('MPPI requires saved-map MID360 gateway, maneuvers and directional rectangle')
        get_package_share_directory('nav2_mppi_controller')
        turn_radius = max(turn_radius, .5)
        reverse = float(get('nav_reverse_mps'))
        nav_speed = float(get('nav_speed_mps')) or .10
    gears = get('nav_gears') == 'true'
    if gears:
        if not (mid360 and task == 'goal' and get('mode') == 'localization'
                and get('runtime_gateway') == 'true' and directional):
            raise ValueError('Navigation gears require saved-map MID360 goals and directional clearance')
        check_profile(safety)
        nav_speed = SPEEDS[-1]  # controller ceiling; adapter enforces the active gear
    resume_on_clear=get('resume_on_clear') == 'true';blocked_wait=float(get('blocked_wait_s'))
    if not math.isfinite(nav_speed) or not 0.<nav_speed<=float(safety['max_linear_mps']):
        raise ValueError('nav_speed_mps must not exceed the guard max_linear_mps')
    if resume_on_clear and (not mid360 or task!='goal'):
        raise ValueError('resume_on_clear requires MID360 goal navigation')
    if mid360:
        # Returns hidden from Nav2 and the guard as "vehicle" never exceed the guarded body.
        for key in ('length_m','width_m'):
            cfg['scan']['body_'+key]=min(float(cfg['scan']['body_'+key]),float(safety[key]))
    follow=yaml.safe_load(Path(get('follow_config')).read_text())['navigation_follow_goal']['ros__parameters']
    if follow.get('base_frame','base_footprint')!='base_footprint':
        raise ValueError('Navigation base_frame must match chassis base_footprint')
    sensors=yaml.safe_load(Path(get('sensors_config')).read_text())
    use_depth=get('gemini_obstacles')=='true'
    if use_depth and (not mid360 or sensors['camera'].get('confirmed') is not True
                      or sensors['camera'].get('parent')!='base_footprint'):
        raise ValueError('Gemini obstacles require MID360 and a confirmed navigation camera optical mount')
    use_rectangle=get('rectangular_footprint')=='true'
    if use_rectangle and safety['geometry_confirmed'] is not True:
        raise ValueError('Rectangular footprint requires measured and confirmed chassis geometry')
    nav=yaml.safe_load((root/'config/nav2.yaml').read_text())
    # Match the guard's conservative stopping disk, including scan sampling margin.
    speed=max(safety['max_linear_mps'],safety['max_reverse_mps']) if maneuvers else safety['max_linear_mps']
    travel=speed*safety['reaction_s']+speed**2/(2*safety['deceleration_mps2'])
    radius=(math.hypot(safety['length_m'],safety['width_m'])/2+safety['margin_m']+travel+
            safety['sampling_margin_m']+.01+math.radians(2)*travel)
    if not math.isfinite(radius) or radius<=0:raise ValueError('Invalid safety geometry')
    padding=radius-math.hypot(safety['length_m'],safety['width_m'])/2
    x,y=safety['length_m']/2+padding,safety['width_m']/2+padding
    if directional:
        footprint=SafetyConfig(**{key:safety[key] for key in SafetyConfig.__dataclass_fields__})
        # Nav2 uses the stationary padded body. The guard checks the live directional
        # stopping envelope from scan and wheel feedback independently of the costmaps.
        _,x,y=directional_bounds(footprint,0,0.)
        if get('path_clearance')=='true':
            # The guard then checks the padded body itself. The wider box closed 0.6 m passages to a
            # 0.2 m car that the guard lets through (simulation, 2026-12-24).
            x,y=(safety[key]/2+safety['margin_m']+safety['sampling_margin_m'] for key in ('length_m','width_m'))
        radius=math.hypot(x,y)
    for key in ('local_costmap','global_costmap'):
        c=nav[key][key]['ros__parameters'];c['robot_radius']=radius
        c['inflation_layer']['inflation_radius']=radius+.15
        if use_rectangle:
            c['footprint']=str([[x,y],[x,-y],[-x,-y],[-x,y]])
        if dynamic and key=='local_costmap' and get('path_clearance')=='true':
            # MPPI gives up at once when all its samples touch, also when only the margin does: 8 stops in
            # one drive with 5 to 10 cm still free (car, 2026-12-24). The planner and the guard keep the margin.
            lx,ly=(safety[key]/2+LOCAL_MARGIN_M for key in ('length_m','width_m'))
            c['footprint']=str([[lx,ly],[lx,-ly],[-lx,-ly],[-lx,ly]])
        if resume_on_clear:
            # A +inf MID360 bin (nothing within range) also erases an obstacle that has left;
            # otherwise a person seen against a long corridor stays in the costmap for good.
            c['obstacle_layer']['scan']['inf_is_valid']=True
        if use_depth:
            layer=c['obstacle_layer']
            layer['observation_sources']='scan gemini'
            layer['gemini']={'topic':'/navigation/depth_obstacles','data_type':'PointCloud2',
                             'marking':True,'clearing':False,'expected_update_rate':.35,
                             'min_obstacle_height':.035,'max_obstacle_height':.8,
                             'obstacle_min_range':.10,'obstacle_max_range':2.5}
    controller=nav['controller_server']['ros__parameters']
    if gears:
        controller['speed_limit_topic'] = '/navigation/speed_limit'
    if dynamic:
        from navigation_bringup.mppi import configure
        configure(root, nav, safety, nav_speed, reverse, turn_radius,
                  motion_enabled=get('motion_enabled') == 'true' or get('with_guard') == 'true')
    if get('check_progress')=='false':
        # Humble's SimpleProgressChecker uses distance > radius. Reset the
        # progress baseline even at zero displacement when disabled.
        controller['progress_checker']['required_movement_radius']=-1.0
    f=controller['FollowPath']
    # 0.05 m/s did not move the car (WORKLOG); a reduced speed keeps its floor at 0.08.
    floor=min(.08 if gears or float(get('nav_speed_mps')) else .05,nav_speed)
    if not dynamic:
        f.update(desired_linear_vel=nav_speed,regulated_linear_scaling_min_speed=floor,
                 min_approach_linear_velocity=floor)
    # Path curvature never tighter than the steering; the adapter enforces the same bound.
    planner=nav['planner_server']['ros__parameters']['GridBased']
    planner['minimum_turning_radius']=turn_radius
    tree='follow_maneuvers.xml' if maneuvers else 'follow.xml'
    if maneuvers:
        tolerance=float(get('goal_xy_tolerance_m'))
        if not math.isfinite(tolerance) or tolerance<=0.:
            raise ValueError('goal_xy_tolerance_m must be finite and positive')
        if not dynamic:
            f.update(allow_reversing=True,min_lookahead_dist=.26,lookahead_time=1.5)
        controller['goal_checker']['xy_goal_tolerance']=tolerance
        planner.update(motion_model_for_search='REEDS_SHEPP', tolerance=min(.05,tolerance),
                       # Below 5 a tight turn became a chain of 9 cm legs with a direction change after each.
                       # They are shorter than the controller's cusp tolerance (car, 2026-12-24).
                       change_penalty=5.,cost_penalty=3.,smooth_path=False)
    nav['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']=str(root/'behavior_trees'/tree)
    nav['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml']=str(root/'behavior_trees/through_poses.xml')
    if mid360:
        # Wheel /odom no longer matches the TF tree; Nav2 reads the LIO odometry instead.
        nav['bt_navigator']['ros__parameters']['odom_topic']=LIO_ODOM
        nav['controller_server']['ros__parameters']['odom_topic']=LIO_ODOM
    # ROS parameter files preserve nested costmap namespaces.
    from launch_ros.parameter_descriptions import ParameterFile
    import tempfile
    import atexit
    out=tempfile.NamedTemporaryFile(mode='w',prefix='roscar-nav-',suffix='.yaml',delete=False)
    yaml.safe_dump(nav,out);out.close()
    atexit.register(lambda:Path(out.name).unlink(missing_ok=True))
    params=ParameterFile(out.name)
    nodes=[];managed=['controller_server','planner_server','bt_navigator']
    for package,executable in [('nav2_controller','controller_server'),('nav2_planner','planner_server'),('nav2_bt_navigator','bt_navigator')]:
        nodes.append(Node(package=package,executable=executable,name=executable,parameters=[params],
                          remappings=[('cmd_vel','/navigation/cmd_vel_raw')],output='screen'))
    if maneuvers:
        nodes.append(Node(package='navigation_bringup',executable='ackermann_smoother',output='screen',
                          additional_env={'OPENBLAS_NUM_THREADS':'1'},parameters=[{
                              'min_turn_radius_m':turn_radius,
                              'footprint_half_width_m':y if use_rectangle else radius,
                              'footprint_half_length_m':x if use_rectangle else radius,
                              'circular_footprint':not use_rectangle}]))
    mode=get('mode')
    if mode=='mapping' and mid360:
        # map == odom during MID360 mapping: SLAM Toolbox only rasterizes /scan at LIO poses, so the
        # grid and the recorded map cloud share one frame.
        nodes.extend([
            Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',
                 parameters=[str(root/'config/slam.yaml'),{'use_scan_matching':False,'do_loop_closing':False,
                             'transform_publish_period':0.,'max_laser_range':float(cfg['scan']['range_max'])}],
                 output='screen'),
            Node(package='tf2_ros',executable='static_transform_publisher',name='mapping_map_odom',
                 arguments=['--frame-id','map','--child-frame-id','odom'],output='screen'),
            Node(package='navigation_bringup',executable='cloud_map_recorder',
                 parameters=[{'leaf_m':float(cfg['cloud_map']['leaf_m'])}],output='screen')])
    elif mode=='mapping':
        nodes.append(Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',
                          parameters=[str(root/'config/slam.yaml')],output='screen'))
    elif mode=='localization' and mid360:
        mapfile=Path(get('map')).expanduser();cloud=Path(get('cloud_map')).expanduser()
        if not mapfile.is_file():raise ValueError('localization requires map:=/absolute/map.yaml')
        if not cloud.is_file() or cloud.suffix!='.pcd':raise ValueError('MID360 localization requires cloud_map:=/absolute/map.pcd')
        nodes.extend([Node(package='nav2_map_server',executable='map_server',name='map_server',
                           parameters=[params,{'yaml_filename':str(mapfile.resolve())}],output='screen'),
                      # Saved clouds are already in map: base_frame==lidar_frame keeps them untransformed.
                      Node(package='small_gicp_relocalization',executable='small_gicp_relocalization_node',
                           name='small_gicp_relocalization',output='screen',parameters=[{
                               'num_threads':2,'num_neighbors':20,'global_leaf_size':float(cfg['cloud_map']['leaf_m']),
                               'registered_leaf_size':float(cfg['cloud_map']['leaf_m']),'max_dist_sq':1.0,
                               'map_frame':'map','odom_frame':'odom','base_frame':'base_footprint',
                               'lidar_frame':'base_footprint','robot_base_frame':'base_footprint',
                               'prior_pcd_file':str(cloud.resolve()),'input_cloud_topic':'/navigation/lio_cloud',
                               'correction_odom_topic':LIO_ODOM, 'max_iterations':20, 'tracking_dist_sq':0.0225,
                               'init_pose':[0.]*6, 'max_result_age_s':1.25}])])
        managed=['map_server']+managed
    elif mode=='localization':
        mapfile=Path(get('map')).expanduser()
        if not mapfile.is_file():raise ValueError('localization requires map:=/absolute/map.yaml')
        nodes.extend([Node(package='nav2_map_server',executable='map_server',name='map_server',
                           parameters=[params,{'yaml_filename':str(mapfile.resolve())}],output='screen'),
                      Node(package='nav2_amcl',executable='amcl',name='amcl',parameters=[params],output='screen')])
        managed=['map_server','amcl']+managed
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='navigation_lifecycle',
                      parameters=[{'autostart':True,'node_names':managed,'bond_timeout':4.}],output='screen'))
    if odom_tf:
        nodes.append(Node(package='navigation_bringup',executable='odom_tf',output='screen'))
    if mid360:
        if get('start_lidar_driver')=='true':
            nodes.append(mid360_launch.driver_node(cfg))
        nodes.append(mid360_launch.point_lio_node(get('point_lio_config')))
        nodes.extend(mid360_launch.processing_nodes(cfg, check_pose_jump=get('check_lio_pose_jump')=='true'))
    if use_depth:
        nodes.append(Node(package='navigation_bringup',executable='depth_obstacles',
                          parameters=[{'optical_frame':sensors['camera']['child']}],output='screen'))
    for name,s in sensors.items():
        if not s['confirmed'] or (mid360 and name=='laser'):continue
        values=s['xyz']+s['quaternion_xyzw']
        if len(values)!=7 or not all(math.isfinite(v) for v in values):raise ValueError('Invalid sensor transform')
        if abs(sum(v*v for v in values[3:])-1)>.01:raise ValueError('Non-unit sensor quaternion')
        nodes.append(Node(package='tf2_ros',executable='static_transform_publisher',name='mount_'+name,
                          arguments=[str(v) for v in values]+[s['parent'],s['child']],output='screen'))
    odom_topic=LIO_ODOM if mid360 else '/odom'
    adapter={'min_turn_radius_m':turn_radius,'max_angular_rps':float(safety['max_angular_rps'])}
    if gears:
        adapter['nav_gears'] = True
    if maneuvers:
        adapter['max_reverse_mps']=float(safety['max_reverse_mps'])
    if dynamic:
        from navigation_bringup.mppi import yaw_limit
        # scale() slows down with the yaw rate, so a sharp turn keeps its radius.
        adapter.update(max_angular_rps=yaw_limit(safety), mppi_forward=nav_speed, max_reverse_mps=reverse, half_x=float(x), half_y=float(y),
                       # Slow down before the guard's own stopping distance reaches an obstacle.
                       preview_decel=float(safety['deceleration_mps2']), preview_reaction_s=float(safety['reaction_s']),
                       rear_axle_x_m=float(safety.get('directional_rear_axle_x_m') or 0.))
        if get('conformal_cbf_mode') != 'off':
            adapter.update(
                conformal_cbf_mode=get('conformal_cbf_mode'),
                conformal_cbf_samples=int(get('conformal_cbf_samples')),
                conformal_cbf_horizon=int(get('conformal_cbf_horizon')),
                guard_max_angular_rps=float(safety['max_angular_rps']),
                guard_length_m=float(safety['length_m']),
                guard_width_m=float(safety['width_m']),
                guard_margin_m=float(safety['margin_m']),
            )
    localization={'localization_health_timeout_s':1.25} if mid360 and mode=='localization' else {}
    if task=='goal':
        # Goal navigation needs no camera: motion_guard EXTERNAL mode (explicit set_mode +
        # authorize), requests on /chassis/cmd_vel in base_link. The chassis driver publishes
        # no TF, so base_link is pinned to base_footprint here (planar, identity).
        # runtime_gateway: demo_motion nav_runtime owns /chassis/cmd_vel (gamepad or navigation).
        gateway=get('runtime_gateway')=='true'
        adapter.update(output_topic='/navigation/cmd_vel_request' if gateway else '/chassis/cmd_vel',
                       base_frame='base_link')
        if gateway and mid360 and mode == 'localization':
            # Only the zero-output interval may use the guard's larger request budget.
            adapter['command_loss_s'] = max(.2, min(.5, float(safety.get('request_timeout_s', .2))))
        adapter['hold_on_gap'] = blocked_wait > 0
        runtime_gate={'runtime_state_topic':'/robot/state'} if gateway else {}
        goal_options={'retry_aborted_goal':True} if maneuvers else {}
        if gateway and mid360 and mode == 'localization':
            goal_options.update(last_pose_file=str(last_pose.default_path()), map_file=get('map'),
                                cloud_file=get('cloud_map'))
        if maneuvers and use_rectangle and directional and blocked_wait > 0:
            goal_options.update(escape_half_x_m=float(x), escape_half_y_m=float(y), min_turn_radius_m=turn_radius,
                                rear_axle_x_m=float(safety.get('directional_rear_axle_x_m') or 0.))
        goal_options.update(blocked_wait_s=blocked_wait,
                            accept_clicked_point=gateway and mid360 and mode=='localization')
        nodes.extend([
            Node(package='tf2_ros',executable='static_transform_publisher',name='base_link_on_footprint',
                 arguments=['--frame-id','base_footprint','--child-frame-id','base_link'],output='screen'),
            Node(package='navigation_bringup',executable='goal_navigator',
                 parameters=[{'odom_topic':odom_topic,'odom_timeout_s':1.0 if mid360 else float(follow.get('odom_timeout_s',.5)),
                              **localization, **runtime_gate, **goal_options}],
                 output='screen')])
    else:
        follow_overrides={'odom_topic':LIO_ODOM,'tf_wait_timeout_s':max(.25,float(follow.get('tf_wait_timeout_s',.15)))} if mid360 else {}
        nodes.append(Node(package='navigation_bringup',executable='follow_goal',
                          parameters=[get('follow_config'),follow_overrides,localization],output='screen'))
    nodes.append(Node(package='navigation_bringup',executable='velocity_adapter',parameters=[adapter],output='screen'))
    if get('with_guard')=='true':
        params=guard_parameters(get('safety_config'), follow, lidar=lidar, task=task, scan=scan_arg,
                                motion_enabled=get('motion_enabled')=='true',
                                emergency_kws_required=get('emergency_kws_required')=='true',
                                directional_clearance=directional,
                                resume_on_clear=resume_on_clear)
        if task=='goal' and blocked_wait>0: params.append({'auto_resume': True})
        nodes.append(Node(package='motion_guard',executable='guard',parameters=params,output='screen'))
    elif get('runtime_gateway')=='true':
        # The demo owns this launch as one module. Surface loss of any resident process
        # to its supervisor even when the other processes would keep launch alive.
        handlers=[RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=[Shutdown(reason='Navigation module process exited')]))
            for node in nodes]
        nodes=handlers+nodes
    if get('with_radar')=='true':
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(
            get_package_share_directory('perception_bringup'))/'launch/radar.launch.py'))))
    return nodes


def generate_launch_description():
    root=Path(get_package_share_directory('navigation_bringup'))
    args=[DeclareLaunchArgument('mode',default_value='mapping',choices=['mapping','localization','external']),
          DeclareLaunchArgument('map',default_value=''),
          DeclareLaunchArgument('motion_enabled',default_value='false',choices=['true','false']),
          DeclareLaunchArgument('with_guard',default_value='true',choices=['true','false']),
          DeclareLaunchArgument('with_radar',default_value='false',choices=['true','false']),
          DeclareLaunchArgument('lidar',default_value='mid360',choices=['mid360','n10p']),
          # follow: Nav2 person following (needs perception); goal: go to map goals, no camera.
          DeclareLaunchArgument('task',default_value='follow',choices=['follow','goal']),
          # Car-like chassis (mini_akm); same 0.4 m the direct follower uses.
          DeclareLaunchArgument('min_turn_radius_m',default_value='0.4'),
          DeclareLaunchArgument('ackermann_maneuvers',default_value='false',choices=['true','false']),
          DeclareLaunchArgument('directional_clearance',default_value='false',choices=['true','false']),
          # Must match the guard's path_clearance: plan with the body outline that check uses.
          DeclareLaunchArgument('path_clearance',default_value='false',choices=['true','false']),
          # task:=goal: pause (not FAULT) for an obstacle, resume after this many clear seconds; 0 = off.
          DeclareLaunchArgument('resume_on_clear',default_value='false', choices=['true','false']),
          # task:=goal: keep retrying a goal Nav2 gave up on for this long without progress; 0 = off.
          DeclareLaunchArgument('blocked_wait_s',default_value='0.0'),
          # Nav2 cruise speed; 0 = the guard max_linear_mps.
          DeclareLaunchArgument('nav_controller',default_value='rpp',choices=['rpp','mppi']),
          DeclareLaunchArgument('conformal_cbf_mode',default_value='off',choices=['off','shield_only','no_sysid','full_cbf_mppi']),
          DeclareLaunchArgument('conformal_cbf_samples',default_value='200'),
          DeclareLaunchArgument('conformal_cbf_horizon',default_value='20'),
          DeclareLaunchArgument('nav_reverse_mps',default_value='0.08'),
          DeclareLaunchArgument('nav_gears',default_value='false',choices=['true','false']),
          DeclareLaunchArgument('nav_speed_mps',default_value='0.0'),
          DeclareLaunchArgument('goal_xy_tolerance_m',default_value='0.08'),
          DeclareLaunchArgument('check_progress',default_value='true',choices=['true','false']),
          DeclareLaunchArgument('check_lio_pose_jump',default_value='true',choices=['true','false']),
          DeclareLaunchArgument('emergency_kws_required',default_value='true',choices=['true','false']),
          DeclareLaunchArgument('gemini_obstacles',default_value='false',choices=['true','false']),
          DeclareLaunchArgument('rectangular_footprint',default_value='false',choices=['true','false']),
          # task:=goal only: an external navigation runtime forwards the adapter output (see run_navigation_robot.sh).
          DeclareLaunchArgument('runtime_gateway',default_value='false',choices=['true','false']),
          DeclareLaunchArgument('cloud_map',default_value=''),
          DeclareLaunchArgument('start_lidar_driver',default_value='true',choices=['true','false']),
          # auto: wheel-odom TF only for n10p; MID360 LIO bridge owns odom->base_footprint.
          DeclareLaunchArgument('publish_odom_tf',default_value='auto',choices=['auto','true','false']),
          # auto: motion_guard checks the swept envelope on /scan for mid360 (legacy n10p: off).
          DeclareLaunchArgument('guard_scan_required',default_value='auto',choices=['auto','true','false']),
          DeclareLaunchArgument('safety_config',default_value=str(Path(get_package_share_directory('motion_guard'))/'config/safety.yaml'))]
    for key,file in [('follow_config','follow.yaml'),('sensors_config','sensors.yaml'),
                     ('mid360_config','mid360.yaml'),('point_lio_config','point_lio_mid360.yaml')]:
        args.append(DeclareLaunchArgument(key,default_value=str(root/'config'/file)))
    return LaunchDescription(args+[OpaqueFunction(function=start)])
