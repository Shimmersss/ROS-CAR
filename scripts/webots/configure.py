"""Render the existing simulation adapter inside the disposable Humble container."""
import json
import math
from pathlib import Path

from vehicle import replace


def render(script, profile, tuned, simple_turns=False):
    point = profile['geometry']['lidar_xyz_from_rear_m']
    fp = profile['footprint']
    script = replace(script, 'xyz=[.031657,0.,.224981]', f'xyz={point}')
    script = replace(script, '[[.32,.15],[.32,-.15],[-.08,-.15],[-.08,.15]]', str(fp))
    if tuned:
        # The upstream launcher computes inflation from the old symmetric guard box.
        # Bound it to the padded polygon's circumscribed radius plus 15 cm instead.
        inflation = round(max(math.hypot(*p) for p in fp) + .15, 4)
        script = replace(script, 'path.write_text(text)', f'''text = text.replace("c['inflation_layer']['inflation_radius']=radius+.15",
                    "c['inflation_layer']['inflation_radius']={inflation}")
assert "c['inflation_layer']['inflation_radius']={inflation}" in text
path.write_text(text)''')
        script = replace(script, 'controller[\'failure_tolerance\'] = .7',
                         "controller['failure_tolerance'] = 1.5")
    if simple_turns:
        script = replace(script, 'change_penalty=.15, cost_penalty=3.0',
                         'change_penalty=2.0, cost_penalty=3.0')
    return script


if __name__ == '__main__':
    import os
    profile = json.loads(Path('/scene/vehicle.json').read_text())
    tuned = os.environ['WEBOTS_PLANNING'] == 'adaptive'
    target = Path('/tmp/roscar-nav.sh')
    target.write_text(render(target.read_text(), profile, tuned,
                             os.environ.get('WEBOTS_SIMPLE_TURNS') == '1'))
    bridge = Path('/sim/nav_bridge.py').read_text()
    bridge = replace(bridge, 'limit = min(.5, abs(v) / .4)',
                     f"limit = min(.5, abs(v) / {profile['turn_radius']})")
    if tuned:
        bridge = replace(bridge, '        self.sensors = Sensors(self)', """        self.sensors = Sensors(self)
        from crossing import Crossing
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        self.crossing = Crossing(json.loads(Path('/scene/vehicle.json').read_text()))
        self.create_subscription(LaserScan, '/scan',
                                 lambda msg: self.crossing.observe(msg, self.estimate, self), qos_profile_sensor_data)""")
        bridge = replace(bridge, '                        ready = (self.state == 0',
                         """                        v, w = self.crossing.limit(self.sim_time, self.command_at, v, w)
                        ready = (self.state == 0""")
    bridge = replace(bridge, '        self.tf = Buffer()', """        self.tf = Buffer()
        from telemetry import Paths
        self.display_paths = Paths(self)""")
    bridge = replace(bridge, 'ready]).encode()', 'ready, self.display_paths.snapshot()]).encode()')
    if os.environ.get('WEBOTS_SPEED') == 'dynamic':
        bridge = replace(bridge, '        self.sensors.publish(timestamp, imu, scan)', """        self.sensors.publish(timestamp, imu, scan)
        # Allow the laser projector to consume this frame before the next
        # simulation tick. The deadline is wall time, never added to ROS age.
        if scan:
            import time
            started = time.monotonic()
            while self.crossing.stamp < timestamp-1e-5 and time.monotonic()-started < .012:
                rclpy.spin_once(self, timeout_sec=.001)
                self.update_estimate()""")
        bridge = replace(bridge, '                        v, w = self.cmd if', '''                        # Give ROS callbacks a bounded wall-clock budget before
                        # advancing Webots time. No sensor validity window changes.
                        self.update_estimate()
                        if self.state == -1 and (self.tf_age is None or self.tf_age > .38
                                or self.sim_time-self.crossing.stamp > .22
                                or self.sim_time-self.command_at > .16):
                            import time
                            deadline = time.monotonic() + .018
                            while time.monotonic() < deadline:
                                rclpy.spin_once(self, timeout_sec=.001)
                                self.update_estimate()
                                if (self.estimate is not None and self.tf_age <= .38
                                        and self.sim_time-self.crossing.stamp <= .22
                                        and self.sim_time-self.command_at <= .16):
                                    break
                        v, w = self.cmd if''')
        bridge = replace(bridge, 'max(-.1, min(.2, message.linear.x))', 'max(-.30, min(.5, message.linear.x))')
        bridge = replace(bridge, '        self.display_paths = Paths(self)', '''        self.display_paths = Paths(self)
        from cruise import Cruise
        self.cruise = Cruise(self, json.loads(Path('/scene/vehicle.json').read_text()))''')
        bridge = replace(bridge, '                        ready = (self.state == 0',
                         '''                        v, w = self.cruise.apply(self, v, w, rear_is_clear)
                        ready = (self.state == 0''')
    Path('/tmp/roscar-bridge.py').write_text(bridge)
    target.write_text(replace(target.read_text(), 'python3 -u /sim/nav_bridge.py',
                              'PYTHONPATH=/setup:/sim:$PYTHONPATH python3 -u /tmp/roscar-bridge.py'))
