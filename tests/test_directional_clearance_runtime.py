"""ROS guard with stamped synthetic wheel, scan and request input on a shared test clock."""
from argparse import ArgumentParser
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time

from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from roscar_interfaces.srv import AuthorizeMotion, SetControlMode
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from monotonic_ros_clock import MonotonicRosClock
from motion_guard.node import MotionGuard


def run_trial(executor, fixture, guard, obstacle_distance, resume_on_clear):
    clock = MonotonicRosClock(fixture)
    req_pub = fixture.create_publisher(TwistStamped, '/chassis/cmd_vel', 1)
    scan_pub = fixture.create_publisher(LaserScan, '/scan', 1)
    wheel_pub = fixture.create_publisher(Odometry, '/odom', 1)
    output, states = [], []
    fixture.create_subscription(Twist, '/cmd_vel', output.append, 10)
    fixture.create_subscription(String, '/control/state', lambda msg: states.append(json.loads(msg.data)), 10)
    static_tf = StaticTransformBroadcaster(fixture)
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'base_link', 'mid360_scan'
    transform.header.stamp = fixture.get_clock().now().to_msg()
    transform.transform.rotation.w = 1.
    static_tf.sendTransform(transform)
    scan = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=math.pi/180,
                     range_min=.1, range_max=10.)
    scan.header.frame_id = 'mid360_scan'
    wheels = Odometry(child_frame_id='base_footprint')
    wheels.header.frame_id = 'odom'
    request = TwistStamped()
    request.header.frame_id = 'base_link'
    rear_range, wheel_fresh = obstacle_distance, False
    next_input = 0.

    def wait(predicate, timeout=3.):
        nonlocal next_input
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            clock.tick()
            guard.get_clock().set_ros_time_override(clock.clock.now())
            if time.monotonic() >= next_input:
                next_input = time.monotonic()+.025
                stamp = clock.clock.now().to_msg()
                scan.header.stamp = request.header.stamp = wheels.header.stamp = stamp
                scan.ranges = [rear_range]+[3.]*359+[rear_range]
                req_pub.publish(request)
                scan_pub.publish(scan)
                if wheel_fresh:
                    wheel_pub.publish(wheels)
            executor.spin_once(timeout_sec=.005)
            if predicate():
                return
        raise AssertionError(states[-1:])

    def reason(value):
        return bool(states and states[-1]['reason'] == value)

    mode = fixture.create_client(SetControlMode, '/control/set_mode')
    authorize = fixture.create_client(AuthorizeMotion, '/control/authorize')
    wait(lambda: mode.service_is_ready() and authorize.service_is_ready())
    future = mode.call_async(SetControlMode.Request(mode='EXTERNAL'))
    wait(future.done)
    assert future.result().success
    epoch = future.result().authority_epoch
    wait(lambda: reason('wheel_feedback_stale'))
    assert output and output[-1].linear.x == 0.
    wheel_fresh = True
    wait(lambda: reason('clear'))
    future = authorize.call_async(AuthorizeMotion.Request(mode='EXTERNAL', authority_epoch=epoch))
    wait(future.done)
    assert future.result().success

    request.twist.linear.x = -.10
    wait(lambda: reason('requested_direction_blocked'))
    assert output[-1].linear.x == 0. and states[-1]['authority_epoch'] == epoch
    assert states[-1]['authority_state'] == 'ARMED_MANUAL'
    request.twist.linear.x = .15
    wait(lambda: output and output[-1].linear.x > 0.)
    print(f'PASS rear return at {obstacle_distance:.2f} m blocks reverse and permits forward under the same epoch',
          flush=True)

    rear_range = 3.
    request.twist.linear.x = -.10
    wait(lambda: reason('direction_change_wait'))
    held = time.monotonic()
    wait(lambda: output[-1].linear.x == 0.)
    wait(lambda: output[-1].linear.x < 0.)
    if guard.cfg['path_clearance']:
        # Standing wheels end the wait after the driver's own hold, not after the worst possible stop.
        assert .3 < time.monotonic()-held < 1., time.monotonic()-held
    print('PASS direction change held zero during braking before admitting reverse', flush=True)

    rear_range = obstacle_distance
    wheels.twist.twist.linear.x = -.08
    if resume_on_clear:
        wait(lambda: reason('obstacle_in_stopping_envelope') and output[-1].linear.x == 0.)
        wheels.twist.twist.linear.x = 0.
        for _ in range(2):
            rear_range = 3.
            output.clear()
            wait(lambda: output and output[-1].linear.x < 0., timeout=1.)
            assert states[-1]['authority_state'] == 'ARMED_MANUAL' and states[-1]['authority_epoch'] == epoch
            rear_range = obstacle_distance
            wait(lambda: states[-1]['obstacle_waiting'] and output[-1].linear.x == 0.)
        print('PASS immediate clear and reblock twice under the same epoch', flush=True)
        wheel_fresh = False  # any other failure still latches
        rear_range = obstacle_distance
        wait(lambda: states[-1]['authority_state'] == 'FAULT')
        assert states[-1]['last_fault'] == 'wheel_feedback_stale', states[-1]
        wheel_fresh = True
        rear_range = 3.
        output.clear()
        hold = time.monotonic()+1.
        wait(lambda: time.monotonic() > hold, timeout=3.)
        assert output and all(m.linear.x == 0. for m in output) and states[-1]['authority_state'] == 'FAULT'
        print('PASS a non-obstacle failure latched and never resumed by itself', flush=True)
        return
    wait(lambda: states and states[-1]['last_fault'] == 'obstacle_in_stopping_envelope')
    rear_range = 3.
    request.twist.linear.x = .15
    wait(lambda: reason('direction_change_wait') and output[-1].linear.x == 0.)
    assert states[-1]['authority_state'] == 'FAULT'
    print('PASS obstruction while already backing latches a fault and retains zero after obstacle removal', flush=True)


def main(calibrated_geometry, resume_on_clear, path_clearance):
    with TemporaryDirectory() as temp:
        rclpy.init()
        fixture = Node('directional_clearance_fixture', parameter_overrides=[Parameter('use_sim_time', value=True)])
        parameters = dict(use_sim_time=True, directional_clearance=True, motion_enabled=True,
                          geometry_confirmed=True, mount_calibrated=True, stopping_model_confirmed=True,
                          radar_required=True, emergency_kws_required=False, scan_frame='mid360_scan',
                          width_m=.5, margin_m=.05, max_reverse_mps=.1, reaction_s=.86,
                          deceleration_mps2=.5, estop_latch_path=str(Path(temp)/'estop.json'))
        if resume_on_clear:
            parameters['resume_on_clear'] = resume_on_clear
        if calibrated_geometry:
            parameters.update(directional_min_turn_radius_m=.35, directional_rear_axle_x_m=-.07)
        if path_clearance:
            try:
                MotionGuard(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
                    parameters, path_clearance=True, directional_rear_axle_x_m=0.).items()])
            except ValueError as error:
                assert 'rear axle' in str(error)
            else:
                raise AssertionError('path_clearance without the rear axle must be refused')
            parameters.update(path_clearance=True, directional_rear_axle_x_m=-.07)
        guard = MotionGuard(parameter_overrides=[Parameter(k, value=v) for k, v in parameters.items()])
        executor = SingleThreadedExecutor()
        executor.add_node(guard)
        executor.add_node(fixture)
        try:
            run_trial(executor, fixture, guard, .35 if path_clearance else .40 if calibrated_geometry else .50,
                      resume_on_clear)
        finally:
            executor.shutdown()
            guard.destroy_node()
            fixture.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    parser = ArgumentParser()
    parser.add_argument('--calibrated-geometry', action='store_true')
    parser.add_argument('--resume-on-clear', action='store_true')
    parser.add_argument('--path-clearance', action='store_true')
    options = parser.parse_args()
    main(options.calibrated_geometry, options.resume_on_clear, options.path_clearance)
