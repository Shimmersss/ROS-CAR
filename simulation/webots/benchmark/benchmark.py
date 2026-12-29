"""Run the Webots physical car and exchange its pose and commands with Nav2."""
import base64
import json
import math
import os
from pathlib import Path
import socket
import time

from controller import Supervisor
from sim_mid360 import BASIC_MS, SCAN_MS, Mid360
from pick_goal import MapPicker
from minimap import MiniMap
from moving_box import MOTIONS, lateral

ROOT = Path(__file__).resolve().parents[2]
PROFILE = json.loads((ROOT / 'vehicle.json').read_text())
STEP = 32
DT = STEP / 1000
WHEELBASE = PROFILE['geometry']['wheelbase_m']
HALF_TRACK = PROFILE['geometry']['track_m'] / 2
HALF_KINGPIN = .104 / 2
WHEEL_RADIUS = .033181


def update_motors(requested_v, w, previous_v, rear, steering):
    rate = PROFILE['coast_decel'] if requested_v == 0 and previous_v > 0 else .5
    v = max(previous_v - rate * DT, min(previous_v + rate * DT, requested_v))
    # Let the longitudinal velocity cross zero before applying the steering
    # sign for the next leg of a forward/reverse maneuver.
    yaw_limit = abs(v) / PROFILE['turn_radius']
    yaw_rate = max(-yaw_limit, min(yaw_limit, w)) if v * requested_v > 0. else 0.
    for i, sign in enumerate((1, -1)):
        target_speed = v - sign * yaw_rate * HALF_TRACK
        rear[i].setVelocity(-target_speed / WHEEL_RADIUS)
        wheel_speed = v - sign * yaw_rate * HALF_KINGPIN
        steer = math.atan(WHEELBASE * yaw_rate / wheel_speed) if wheel_speed else 0.
        steering[i].setPosition(-sign * max(-.39, min(.39, steer)))
    return v


def rear_pose(body):
    position = body.getPosition()
    tx, _, zx, ty, _, zy, tz, _, zz = body.getOrientation()
    # Rear axle midpoint, transformed from the dynamic chassis frame.
    rx, ry, rz = (-.069657 * tx + .0162 * zx,
                  -.069657 * ty + .0162 * zy,
                  -.069657 * tz + .0162 * zz)
    x, y = position[0] + rx, position[1] + ry
    yaw = math.atan2(ty, tx)
    vx, vy, _, wx, wy, wz = body.getVelocity()
    vx += wy * rz - wz * ry
    vy += wz * rx - wx * rz
    return x, y, yaw, vx * math.cos(yaw) + vy * math.sin(yaw), wz, math.hypot(vx, vy)


def main():
    robot = Supervisor()
    map_path = Path(os.environ.get('WEBOTS_MAP_YAML', ROOT / 'map.yaml'))
    panel = MiniMap(map_path)
    output = Path(os.environ.get('WEBOTS_OUTPUT_DIR', ROOT))
    reports = {int(path.stem.split('-')[1]): path for path in output.glob('goal-*.json')
               if path.stem.split('-')[1].isdigit()}
    count = max(reports, default=0)
    if count:
        panel.park_result(json.loads(reports[count].read_text()))
    panel.start()
    try:
        with (output / 'display.jsonl').open('w', buffering=1) as stream:
            run(robot, panel, output, count, stream)
    finally:
        panel.close()


def run(robot, panel, output, count, stream):
    scene = json.loads(Path(__file__).with_name('scene.json').read_text())
    scenario = scene['scenario']
    trial = os.getenv('WEBOTS_TRIAL') == '1'
    moving = scenario in MOTIONS
    last_display = -1.
    body = robot.getSelf()
    if initial_pose := os.environ.get('WEBOTS_INITIAL_POSE'):
        x, y, yaw = (float(value) for value in initial_pose.split())
        body.getField('translation').setSFVec3f(
            [x + .069657*math.cos(yaw), y + .069657*math.sin(yaw), .0173])
        body.getField('rotation').setSFRotation([0., 0., 1., yaw])
        body.resetPhysics()
    rear = [robot.getDevice(name) for name in ('lb_joint', 'rb_joint')]
    steering = [robot.getDevice(name) for name in ('left_joint', 'right_joint')]
    for wheel in [*rear, *(robot.getDevice(name) for name in ('lf_point', 'rf_joint'))]:
        wheel.setPosition(float('inf'))
        wheel.setVelocity(0.)
    for name in ('lf_point', 'rf_joint'):
        robot.getDevice(name).setAvailableTorque(0.)
    sensors = [robot.getDevice(name + '_sensor') for name in ('left_joint', 'right_joint')]
    for sensor in sensors:
        sensor.enable(STEP)
    sensor = Mid360(robot)
    picker = MapPicker(robot, BASIC_MS, panel.origin, panel.map_size)
    port = int(os.environ.get('WEBOTS_BRIDGE_PORT', '18767'))
    for attempt in range(150):
        try:
            sock = socket.create_connection(('127.0.0.1', port), timeout=3)
            break
        except OSError:
            time.sleep(.2)
    else:
        raise RuntimeError(f'Nav2 bridge unavailable on 127.0.0.1:{port}')
    print('Webots controller connected to Nav2', flush=True)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    response = sock.makefile('rb')
    command_v = 0.
    trace, first, finish = [], None, None
    result = 0
    reported = False
    frame = 0
    imu = []
    selected = None
    cancel_requested = False
    while robot.step(BASIC_MS) != -1:
        frame += 1
        now = robot.getTime()
        if moving and first is not None:
            y_box = lateral(now-first, scenario)
            robot.getFromDef('BOX_0').getField('translation').setSFVec3f([1.55, y_box, .775])
        imu.append([now, *sensor.imu()])
        x, y, yaw, speed, wz, xy_speed = rear_pose(body)
        point, cancel = picker.poll(x, y)
        if cancel:
            cancel_requested = True
            selected = None
        elif point is not None and not cancel_requested:
            selected = point
        if frame % (STEP // BASIC_MS):
            continue
        map_goal, map_cancel = panel.take_command()
        if map_cancel:
            cancel_requested = True
            selected = None
        elif map_goal is not None and not cancel_requested:
            selected = map_goal
        handled_map_command = map_goal is not None or map_cancel
        left, right = -sensors[0].getValue(), sensors[1].getValue()
        scan = None
        if frame % (SCAN_MS // BASIC_MS) == 0:
            scan = base64.b64encode(sensor.scan().tobytes()).decode('ascii')
        try:
            sock.sendall(json.dumps([now, imu, scan, selected, cancel_requested]).encode() + b'\n')
            packet = response.readline()
        except OSError:
            packet = b''
        selected = None
        cancel_requested = False
        imu.clear()
        if not packet:
            print('Nav2 sensor bridge disconnected', flush=True)
            robot.simulationQuit(0)
            return
        v, w, state, estimate, target, status, ready, display = json.loads(packet)
        if now-last_display >= .095:
            last_display = now
            boxes = [b[:4] for b in scene['boxes']]
            if moving and first is not None:
                boxes[0][1] = y_box
            display.update(run=output.name, scene=scenario, controller=os.environ['WEBOTS_CONTROLLER'],
                           boxes=boxes, time=round(now, 3), truth=[x, y, yaw], speed=speed, cmd=v,
                           contacts=sum(c.point[2] > .009 for c in body.getContactPoints(True)),
                           state=state, target=target, estimate=estimate, ready=ready)
            stream.write(json.dumps(display, allow_nan=False) + '\n')
            with panel.lock:
                panel.display = display
        panel.update(estimate, target, state, status, ready, handled_map_command)
        if trial:
            if now > 150:
                robot.simulationQuit(1)
                return
            if ready and now > 7 and not count and not handled_map_command:
                panel.send_goal([3.1, 0.0])
        picker.update(status, target, x, y, state)
        command_v = update_motors(v, w, command_v, rear, steering)
        if state == 0:
            trace.clear()
            first = finish = None
            reported = False
            continue
        if reported:
            continue
        if first is None:
            first = now
            print(f'Navigation to {target} started at sim time {now:.3f}', flush=True)
        wall_contacts = sum(contact.point[2] > .009 for contact in body.getContactPoints(True))
        error = math.dist((x, y), target)
        trace.append(dict(t=round(now-first, 6), x=x, y=y, yaw=yaw, speed=speed, xy_speed=xy_speed,
                          v=v, w=w, steer_left=left, steer_right=right,
                          wall_contacts=wall_contacts, estimate=estimate))
        if state > 0 and finish is None:
            finish, result = now, state
        if finish is not None and now - finish >= 3.:
            final_second = [p for p in trace if p['t'] >= trace[-1]['t'] - 1.]
            length = sum(math.dist((a['x'], a['y']), (b['x'], b['y']))
                         for a, b in zip(trace, trace[1:]))
            last_nonzero = next((p for p in reversed(trace) if abs(p['v']) > 1e-4), trace[0])
            summary = dict(status=result, goal=target, start=[trace[0]['x'], trace[0]['y']],
                           final=[x, y], estimated_final=estimate, yaw_deg=math.degrees(yaw), error_m=error, path_length_m=length,
                           nav_time_s=finish-first if finish is not None else None,
                           max_steer_deg=[math.degrees(max(abs(p[key]) for p in trace))
                                          for key in ('steer_left', 'steer_right')],
                           wall_contact_samples=sum(bool(p['wall_contacts']) for p in trace),
                           final_second_max_speed_mps=max(p['xy_speed'] for p in final_second),
                           coast_m=math.dist((last_nonzero['x'], last_nonzero['y']), (x, y)),
                           trace=trace)
            count += 1
            (output / f'goal-{count:02}.json').write_text(json.dumps(summary) + '\n')
            panel.park_result(summary)
            print(json.dumps({k: val for k, val in summary.items() if k != 'trace'}), flush=True)
            reported = True
            if trial:
                robot.simulationQuit(0)
                return


if __name__ == '__main__':
    main()
