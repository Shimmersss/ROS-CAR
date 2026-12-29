"""Transport only IMU and point clouds to Nav2 and gate motion on localization health."""
import json
import math
import os
from pathlib import Path
import socket
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PolygonStamped, PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener

from ros_sensors import Sensors, ros_stamp
from retreat import DISTANCE, needs_retreat, rear_is_clear
from crossing import Crossing
from cruise import Cruise
from telemetry import Paths

GOAL_TOPIC = "/navigation/goal_pose"


class Bridge(Node):
    def __init__(self):
        super().__init__('webots_benchmark_bridge')
        self.clock_pub = self.create_publisher(Clock, '/clock', QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.sensors = Sensors(self)
        profile = json.loads(Path('/scene/vehicle.json').read_text())
        self.turn_radius = profile['turn_radius']
        self.crossing = None
        if os.environ['WEBOTS_PLANNING'] == 'adaptive':
            self.crossing = Crossing(profile)
            self.create_subscription(LaserScan, '/scan',
                                     lambda msg: self.crossing.observe(msg, self.estimate, self),
                                     qos_profile_sensor_data)
        self.tf = Buffer()
        self.display_paths = Paths(self)
        self.cruise = Cruise(self, profile) if os.environ['WEBOTS_SPEED'] == 'dynamic' else None
        self.tf_listener = TransformListener(self.tf, self)
        self.health_at = None
        self.health_hits = 0
        self.tf_age = None
        self.controller_pose_at = None
        self.create_subscription(Header, '/navigation/localization_health', self.health, 10)
        self.create_subscription(PolygonStamped, '/local_costmap/published_footprint',
                                 self.controller_pose, 10)
        self.last_status_at = 0.
        self.estimate = None
        self.map_ready = False
        self.map_data = None
        self.map_info = None
        self.target = None
        self.pending_goal = None
        self.preflight = None
        self.local_grid = None
        self.retreat_goal = None
        self.terminal_at = None
        self.ready_announced = False
        self.controller_fault_announced = False
        self.status = 'Initializing MID360 localization...'
        self.lio_fault = ''
        self.create_subscription(String, '/navigation/lio_state', self.lio_state, 10)
        self.last_mark_at = -1.
        self.path = NavPath()
        self.path.header.frame_id = 'map'
        self.pose_pub = self.create_publisher(MarkerArray, '/simulation/mini_akm', 2)
        self.path_pub = self.create_publisher(NavPath, '/simulation/trajectory', 2)
        self.status_pub = self.create_publisher(String, '/simulation/navigation_status',
                                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseStamped, GOAL_TOPIC, self.pick_goal, 10)
        self.create_subscription(OccupancyGrid, '/map', self.check_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.update_local_grid,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_service(Trigger, '/simulation/cancel_navigation', self.cancel_service)
        self.lifecycle = self.create_client(Trigger, '/navigation_lifecycle/is_active')
        self.lifecycle_check = None
        self.active = False
        self.requested = False
        self.cancel_requested = False
        self.goal_handle = None
        self.goal_attempts = 0
        self.retry_after = 0.
        self.state = 0
        self.cmd = 0., 0.
        self.command_at = -1.
        self.sim_time = 0.
        self.create_subscription(Twist, '/navigation/cmd_vel_raw', self.command, 10)

    def report(self, text, hud=None):
        self.status = hud or text
        print(text, flush=True)
        self.status_pub.publish(String(data=text))

    def pick_goal(self, msg):
        if msg.header.frame_id != 'map':
            self.report('请将 3D 面板显示参考系设为 map')
            return
        if self.requested or self.state != 0 or self.pending_goal is not None:
            self.report('当前目标仍在执行或停车核对，请稍后再点', 'Driving or settling: choose again after parking')
            return
        if not self.active or self.estimate is None or self.map_data is None:
            self.report('正在等待点云定位，出现“可以选点”后再点',
                        'MID360 localization lost: simulation must be reset' if self.lio_fault
                        else 'Waiting for MID360 localization...')
            return
        if not self.controller_pose_fresh():
            self.report('Nav2 局部代价地图位姿过期，目标未提交',
                        'Nav2 pose is stale: goal was not sent')
            return
        x, y = msg.pose.position.x, msg.pose.position.y
        q = msg.pose.orientation
        if not all(math.isfinite(v) for v in (x, y, q.x, q.y, q.z, q.w)):
            self.report('目标坐标或朝向无效')
            return
        info = self.map_info
        origin = info.origin.position
        col = math.floor((x - origin.x) / info.resolution)
        row = math.floor((y - origin.y) / info.resolution)
        if not (0 <= col < info.width and 0 <= row < info.height):
            self.report('请选择地图内的空白区域', 'Outside map: choose clear floor')
            return
        if self.map_data[row * info.width + col] != 0:
            self.report('目标在墙上或未知区，请点空白区域', 'Target in a wall: choose clear floor')
            return
        if math.hypot(q.x, q.y, q.z, q.w) < .5:
            self.report('请在选点后拖出目标朝向')
            return
        self.pending_goal = msg
        self.target = msg
        self.goal_attempts = 0
        self.path.poses.clear()
        self.path_pub.publish(self.path)
        self.report(f'已收到目标 ({x:.2f}, {y:.2f}) m', f'Goal ({x:.2f}, {y:.2f}) m')
        if self.planner.server_is_ready():
            self.preflight = msg
            self.state = -1
            self.retry_after = self.sim_time + 3.
            plan = ComputePathToPose.Goal(goal=msg, planner_id='GridBased')
            self.planner.send_goal_async(plan).add_done_callback(
                lambda future: self.preflight_accepted(msg, future))

    def preflight_accepted(self, selected, future):
        handle = future.result()
        if selected is not self.preflight:
            return
        if handle.accepted:
            handle.get_result_async().add_done_callback(
                lambda result: self.preflight_completed(selected, result))
        else:
            self.preflight = None
            self.retry_after = self.sim_time

    def preflight_completed(self, selected, future):
        if selected is not self.preflight:
            return
        self.preflight = None
        self.retry_after = self.sim_time
        result = future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or not needs_retreat(result.result.path.poses):
            return
        if (self.estimate is None or not self.controller_pose_fresh()
                or not self.local_grid_fresh() or not rear_is_clear(self.local_grid, self.estimate)):
            self.pending_goal = None
            self.state = GoalStatus.STATUS_ABORTED
            self.terminal_at = self.sim_time
            self.report('换向空间不足，未确认车后通道畅通，保持停车',
                        'Stopped: rear clearance could not be verified')
            return

        x, y, yaw = self.estimate
        retreat = PoseStamped()
        retreat.header.frame_id = 'map'
        retreat.pose.position.x = x - DISTANCE*math.cos(yaw)
        retreat.pose.position.y = y - DISTANCE*math.sin(yaw)
        retreat.pose.orientation.z = math.sin(yaw/2.)
        retreat.pose.orientation.w = math.cos(yaw/2.)
        self.retreat_goal = self.pending_goal = retreat
        self.report('起步路线需要连续换向，已确认后方畅通，正在自动倒车腾出空间',
                    'Backing up automatically to make room for the turn')

    def mark_pose(self, stamp):
        if self.sim_time-self.last_mark_at < .15 or self.estimate is None:
            return
        self.last_mark_at = self.sim_time
        x, y, yaw = self.estimate
        sample = PoseStamped()
        sample.header.frame_id, sample.header.stamp = 'map', stamp
        sample.pose.position.x, sample.pose.position.y = x, y
        sample.pose.orientation.z, sample.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        car = Marker()
        car.header, car.pose = sample.header, sample.pose
        car.ns, car.id, car.type = 'manual_pick', 0, Marker.ARROW
        car.scale.x, car.scale.y, car.scale.z = .55, .17, .12
        car.color.r, car.color.g, car.color.b, car.color.a = .06, .61, .80, 1.
        markers = [car]
        if self.target is not None:
            target = Marker()
            target.header = sample.header
            target.pose.position.x = self.target.pose.position.x
            target.pose.position.y = self.target.pose.position.y
            target.pose.position.z = .04
            target.pose.orientation = self.target.pose.orientation
            target.ns, target.id, target.type = 'manual_pick', 1, Marker.ARROW
            target.scale.x, target.scale.y, target.scale.z = .52, .13, .1
            target.color.r, target.color.g, target.color.b, target.color.a = .98, .42, .09, 1.
            markers.append(target)
        self.pose_pub.publish(MarkerArray(markers=markers))
        if self.state == -1 and len(self.path.poses) < 2000:
            self.path.poses.append(sample)
            self.path.header = sample.header
            self.path_pub.publish(self.path)

    def command(self, message):
        minimum, maximum = (-.30, .5) if self.cruise else (-.1, .2)
        v = max(minimum, min(maximum, message.linear.x))
        limit = min(.5, abs(v) / self.turn_radius)
        self.cmd = v, max(-limit, min(limit, message.angular.z))
        self.command_at = self.sim_time

    def goal_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            if self.cancel_requested:
                self.cancel_requested = False
                self.requested = False
                self.pending_goal = None
                self.finish_canceled()
            elif self.goal_attempts < 3:
                self.requested = False
                self.active = False
                self.retry_after = self.sim_time + 1.
                print('Nav2 did not accept the startup goal; checking lifecycle again', flush=True)
            else:
                self.state = 6
                self.pending_goal = None
                self.terminal_at = self.sim_time
                self.report('Nav2 未接收目标，请稍后重新选点')
            return
        self.state = -1
        self.pending_goal = None
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.goal_completed)
        if self.cancel_requested:
            self.cancel_action()
        elif self.retreat_goal is None:
            self.report('正在驶向你选择的目标', 'Driving to selected goal')

    def cancel_service(self, request, response):
        self.cancel_goal()
        response.success = True
        response.message = 'Cancellation requested'
        return response

    def cancel_goal(self):
        self.pending_goal = None
        self.preflight = None
        self.retreat_goal = None
        if self.terminal_at is not None or (not self.requested and self.state == 0):
            if self.state == 0:
                self.target = None
            self.report('已清除选点，可重新选点', 'Selection cleared: choose another point')
        elif not self.requested:
            self.finish_canceled()
        elif not self.cancel_requested:
            self.cancel_requested = True
            self.cmd = 0., 0.
            self.report('正在停车并取消导航', 'Stopping and canceling navigation')
            if self.goal_handle is not None:
                self.cancel_action()

    def cancel_action(self):
        def log_response(future):
            response = future.result()
            print(f'Nav2 cancel response: {response.return_code}, '
                  f'{len(response.goals_canceling)} goal(s) canceling', flush=True)

        self.goal_handle.cancel_goal_async().add_done_callback(log_response)

    def finish_canceled(self):
        self.state = GoalStatus.STATUS_CANCELED
        self.terminal_at = self.sim_time
        self.report('已取消导航，正在停稳', 'Canceled: vehicle settling')

    def goal_completed(self, future):
        status = future.result().status
        canceled = self.cancel_requested or status == GoalStatus.STATUS_CANCELED
        self.cancel_requested = False
        self.goal_handle = None
        self.cmd = (0., 0.)
        self.command_at = -1.
        retreat = self.retreat_goal
        self.retreat_goal = None
        if canceled:
            self.finish_canceled()
            return
        if retreat is not None and status == GoalStatus.STATUS_SUCCEEDED:
            retreat_xy = (retreat.pose.position.x, retreat.pose.position.y)
            if (self.estimate is not None and self.controller_pose_fresh()
                    and math.dist(retreat_xy, self.estimate[:2]) <= .08):
                self.pending_goal = self.target
                self.requested = False
                self.goal_attempts = 0
                self.retry_after = self.sim_time + .7
                self.report('倒车完成，正在重新规划到原目标', 'Retreat complete: replanning to your goal')
                return
            status = GoalStatus.STATUS_ABORTED
        self.state = status
        self.terminal_at = self.sim_time
        if self.state == 4 and self.target is not None:
            target_xy = (self.target.pose.position.x, self.target.pose.position.y)
            pose_valid = self.estimate is not None and self.controller_pose_fresh()
            error = math.dist(self.estimate[:2], target_xy) if pose_valid else math.inf
            if error > .10:
                self.state = 6
                self.report(f'Nav2 提前结束，定位距目标 {error:.2f} m，未到达',
                            f'Stopped {error:.2f} m from goal' if math.isfinite(error)
                            else 'Stopped: localization unavailable')
                return
        self.report('Nav2 已到达，正在停稳' if self.state == 4 else f'导航已结束，状态 {self.state}', 'Settling' if self.state == 4 else 'Navigation ended')

    def lio_state(self, msg):
        state = json.loads(msg.data)
        fault = state.get('fault') or ''
        if fault and fault != self.lio_fault:
            self.report(f'点云里程计故障 {fault}', 'MID360 localization lost: simulation must be reset')
        self.lio_fault = fault

    def health(self, msg):
        if msg.frame_id != 'map' or not (msg.stamp.sec or msg.stamp.nanosec):
            self.health_at = None
            return
        stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        if stamp != self.health_at:
            self.health_hits += 1
        self.health_at = stamp

    def check_map(self, msg):
        info = msg.info
        q = info.origin.orientation
        self.map_ready = (msg.header.frame_id == 'map' and info.width > 0 and info.height > 0
                          and info.resolution > 0. and len(msg.data) == info.width * info.height
                          and q.x == q.y == q.z == 0. and abs(q.w) == 1.)
        self.map_info = info if self.map_ready else None
        self.map_data = msg.data if self.map_ready else None
        if self.map_ready:
            print(f'Nav2 received {info.width}×{info.height} map at {info.resolution:.3f} m', flush=True)

    def fresh(self):
        return self.health_at is not None and 0 <= self.sim_time-self.health_at < 1.0

    def controller_pose(self, msg):
        stamp = msg.header.stamp
        self.controller_pose_at = stamp.sec + stamp.nanosec * 1e-9

    def controller_pose_fresh(self):
        return (self.controller_pose_at is not None
                and -.10 <= self.sim_time - self.controller_pose_at <= .70)

    def update_local_grid(self, msg):
        self.local_grid = msg

    def local_grid_fresh(self):
        if self.local_grid is None:
            return False
        stamp = self.local_grid.header.stamp
        return -.10 <= self.sim_time - (stamp.sec + stamp.nanosec * 1e-9) <= .75

    def update_estimate(self):
        self.tf_age = None
        if not self.fresh():
            self.estimate = None
            return
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            self.estimate = None
            return
        tf_stamp = t.header.stamp.sec + t.header.stamp.nanosec*1e-9
        self.tf_age = self.sim_time - tf_stamp
        if not -.10 <= self.tf_age <= .60:
            self.estimate = None
            return
        p, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.estimate = [p.x, p.y, yaw]

    def receive_sensors(self, payload):
        timestamp, imu, scan, click, cancel = payload
        self.sim_time = timestamp
        stamp = ros_stamp(timestamp)
        self.clock_pub.publish(Clock(clock=stamp))
        self.sensors.publish(timestamp, imu, scan)
        if self.cruise and scan:
            # Allow projection of this frame before advancing the simulation clock.
            deadline = time.monotonic() + .012
            while self.crossing.stamp < timestamp-1e-5 and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.001)
                self.update_estimate()
        self.update_estimate()
        self.mark_pose(stamp)
        if cancel:
            self.cancel_goal()
        elif click is not None:
            selected = PoseStamped()
            selected.header.frame_id = 'map'
            selected.pose.position.x, selected.pose.position.y = click
            selected.pose.orientation.w = 1.
            self.pick_goal(selected)
        if timestamp - self.last_status_at >= 5.0:
            self.last_status_at = timestamp
            age = f'{self.tf_age:.3f} s' if self.tf_age is not None else 'unavailable'
            control_age = (f'{timestamp-self.controller_pose_at:.3f} s'
                           if self.controller_pose_at is not None else 'unavailable')
            print(f't={timestamp:.2f}: healthy registrations={self.health_hits}, TF age={age}, '
                  f'controller TF age={control_age}, map pose={self.estimate}', flush=True)
        if not self.active and self.lifecycle.service_is_ready():
            if self.lifecycle_check is None:
                self.lifecycle_check = self.lifecycle.call_async(Trigger.Request())
            elif self.lifecycle_check.done():
                self.active = self.lifecycle_check.result().success
                self.lifecycle_check = None
        localized = (self.active and self.map_ready and self.client.server_is_ready()
                     and self.health_hits >= 3 and self.estimate is not None)
        ready = localized and self.controller_pose_fresh()
        if (localized and not ready and self.state <= 0
                and not self.cancel_requested and not self.controller_fault_announced):
            self.controller_fault_announced = True
            self.ready_announced = False
            self.report('Nav2 控制器位姿过期，仿真车保持停车', 'Nav2 pose is stale: vehicle stopped')
        if ready and self.state == 0 and not self.requested and not self.ready_announced:
            self.ready_announced = True
            self.controller_fault_announced = False
            self.report('可以选点', 'Ready: choose a point on the map')
        if self.terminal_at is not None and timestamp >= self.terminal_at + 3.5:
            reached = self.state == 4
            canceled = self.state == GoalStatus.STATUS_CANCELED
            self.state = 0
            self.requested = False
            self.terminal_at = None
            self.retreat_goal = None
            if reached:
                self.report('停车完成，可以选下一个目标', 'Parked: choose another point')
            elif canceled:
                self.target = None
                self.report('导航已取消并停稳，可重新选点', 'Canceled and parked: choose another point')
            else:
                self.report('未到达目标，可以重新选点', 'Goal not reached: choose another point')
        if (not self.requested and ready and self.pending_goal is not None
                and timestamp >= self.retry_after):
            self.preflight = None
            goal = NavigateToPose.Goal()
            goal.behavior_tree = os.environ.get('WEBOTS_BT', '/tmp/webots_navigate.xml')
            goal.pose = self.pending_goal
            goal.pose.header.stamp = stamp
            self.client.send_goal_async(goal).add_done_callback(self.goal_accepted)
            self.requested = True
            self.goal_attempts += 1

    def wait_for_callbacks(self):
        """Give ROS a bounded wall-clock budget without advancing Webots time."""
        self.update_estimate()
        if self.state == -1 and (self.tf_age is None or self.tf_age > .38
                or self.sim_time-self.crossing.stamp > .22
                or self.sim_time-self.command_at > .16):
            deadline = time.monotonic() + .018
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.001)
                self.update_estimate()
                if (self.estimate is not None and self.tf_age <= .38
                        and self.sim_time-self.crossing.stamp <= .22
                        and self.sim_time-self.command_at <= .16):
                    break

    def serve(self):
        port = int(os.environ.get('WEBOTS_BRIDGE_PORT', '18767'))
        with socket.create_server(('0.0.0.0', port), reuse_port=False) as listener:
            listener.settimeout(.05)
            print(f'Listening for the Webots controller on {port}', flush=True)
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0)
                try:
                    peer, _ = listener.accept()
                except socket.timeout:
                    continue
                with peer, peer.makefile('rb') as stream:
                    peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    peer.settimeout(10)
                    for packet in stream:
                        self.receive_sensors(json.loads(packet))
                        # Drain bursts of TF, health and action callbacks before using
                        # the latest control command for this physics tick.
                        for _ in range(20):
                            rclpy.spin_once(self, timeout_sec=0)
                        if self.cruise:
                            self.wait_for_callbacks()
                        v, w = self.cmd if (self.state == -1 and self.goal_handle is not None
                                            and not self.cancel_requested
                                            and self.estimate is not None
                                            and self.controller_pose_fresh()
                                            and self.sim_time-self.command_at < .25) else (0., 0.)
                        if self.retreat_goal is not None and (v > 0. or not self.local_grid_fresh()):
                            v, w = 0., 0.
                        if self.crossing:
                            v, w = self.crossing.limit(self.sim_time, self.command_at, v, w)
                        if self.cruise:
                            v, w = self.cruise.apply(self, v, w, rear_is_clear)
                        ready = (self.state == 0 and self.active and self.map_ready and not self.requested
                                 and self.pending_goal is None and self.estimate is not None
                                 and self.controller_pose_fresh() and self.client.server_is_ready())
                        peer.sendall(json.dumps([v, w, self.state, self.estimate,
                                                [self.target.pose.position.x, self.target.pose.position.y]
                                                if self.target is not None else None, self.status,
                                                ready, self.display_paths.snapshot()]).encode() + b'\n')
                return


if __name__ == '__main__':
    rclpy.init()
    bridge = Bridge()
    try:
        bridge.serve()
    finally:
        bridge.destroy_node()
        rclpy.try_shutdown()
