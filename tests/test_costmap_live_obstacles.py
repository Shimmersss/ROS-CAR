"""The shipped obstacle layer must keep live scan hits when map->odom is a 3D registration.

Runs the real Nav2 planner_server (which owns the global costmap) with the transforms recorded on the car (2026-12-22). With the
height limits left at the Nav2 defaults the costmap drops every scan point.
"""
import math
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

MAP_ODOM = (.06745745618367711, (.000356611348896376, .008272554437393529, .9987986274540355, -.048298441665970956))
RADIUS = 1.5  # obstacle ring around the lidar, on a map that is otherwise free


def params(layer, limits):
    path = get_package_share_directory('navigation_bringup') + '/config/nav2.yaml'
    c = yaml.safe_load(open(path))[layer][layer]['ros__parameters']
    c['obstacle_layer']['scan']['inf_is_valid'] = True
    c.update(update_frequency=5., publish_frequency=5.)
    c['inflation_layer']['inflation_radius'] = c['robot_radius'] = .1
    if not limits:
        for d in (c['obstacle_layer'], c['obstacle_layer']['scan']):
            d.pop('min_obstacle_height')
            d.pop('max_obstacle_height')
    f = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    planner = dict(planner_plugins=['GridBased'], GridBased=dict(plugin='nav2_navfn_planner/NavfnPlanner'))
    yaml.safe_dump({'global_costmap': {'global_costmap': {'ros__parameters': c}},
                    'planner_server': {'ros__parameters': planner}}, f)
    f.close()
    return f.name


def transform(stamp, parent, child, z=0., q=(0., 0., 0., 1.)):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.z = z
    r = t.transform.rotation
    r.x, r.y, r.z, r.w = q
    return t


def run(node, layer, limits):
    log = open('/tmp/costmap-live-test.log', 'a')
    proc = subprocess.Popen([get_package_prefix('nav2_planner') + '/lib/nav2_planner/planner_server',
                             '--ros-args', '--params-file', params(layer, limits)], stdout=log, stderr=log)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    tf, scans, maps = TransformBroadcaster(node), node.create_publisher(LaserScan, '/scan', 5), \
        node.create_publisher(OccupancyGrid, '/map', latched)
    seen = {}
    sub = node.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                   lambda m: seen.update(n=sum(v == 100 for v in m.data)), latched)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width = grid.info.height = 200
    grid.info.resolution = .05
    grid.info.origin.position.x = grid.info.origin.position.y = -5.
    grid.info.origin.orientation.w = 1.
    grid.data = [0] * 40000
    maps.publish(grid)
    static = StaticTransformBroadcaster(node)
    static.sendTransform(transform(node.get_clock().now().to_msg(), 'base_footprint', 'mid360_scan'))

    def spin(seconds, distance):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = node.get_clock().now().to_msg()
            tf.sendTransform([transform(now, 'map', 'odom', *MAP_ODOM), transform(now, 'odom', 'base_footprint')])
            # As on the car the scan follows its transform. Sent together they can stall tf2's filter.
            time.sleep(.03)
            s = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=math.radians(1.),
                          range_min=.1, range_max=10., scan_time=.1)
            s.header.stamp, s.header.frame_id = now, 'mid360_scan'
            s.ranges = [distance] * 361
            scans.publish(s)
            rclpy.spin_once(node, timeout_sec=.05)

    try:
        change = node.create_client(ChangeState, '/planner_server/change_state')
        assert change.wait_for_service(20.), 'planner_server missing'
        for transition in (1, 3):
            request = ChangeState.Request()
            request.transition.id = transition
            future = change.call_async(request)
            end = time.monotonic() + 20
            while not future.done() and time.monotonic() < end:
                spin(.1, RADIUS)
            assert future.done() and future.result().success, f'transition {transition}'
        spin(5., RADIUS)
        marked = seen.get('n')
        assert marked is not None, 'no costmap published'
        spin(5., math.inf)
        return marked, seen['n']
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:  # an active planner_server may hang on SIGINT
            proc.kill()
            proc.wait()
        node.destroy_subscription(sub)
        node.destroy_client(change)
        for x in (scans, maps):
            node.destroy_publisher(x)


rclpy.init()
main = rclpy.create_node('costmap_live_test')
try:
    for layer in ('global_costmap', 'local_costmap'):
        marked, cleared = run(main, layer, True)
        print(f'{layer}: ring marked {marked}, after it left {cleared}', flush=True)
        # 1 degree rays can miss the corner of a cell.
        assert marked > 100 and cleared <= 2, (layer, marked, cleared)
    if '--defaults' in sys.argv:
        marked, _ = run(main, 'global_costmap', False)
        print(f'global_costmap with Nav2 default heights: marked {marked}', flush=True)
        assert marked == 0
finally:
    main.destroy_node()
    rclpy.shutdown()
print('live obstacle costmap test passed')
