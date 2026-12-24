"""Demo mode policy and a systemd cgroup owner; no ROS or model imports."""
import math
import os
from pathlib import Path
import subprocess

MODES = frozenset(('IDLE', 'FOLLOW', 'PERCEPTION', 'ROS_CONTROL', 'RELATIVE',
                   'NAVIGATION', 'FACE', 'FACE_UPLOAD', 'PCB', 'HELMET', 'TONGUE'))
CAPTURE_MODES = frozenset(('FACE', 'FACE_UPLOAD', 'PCB', 'HELMET', 'TONGUE'))
# The navigation entry has no camera modules: gamepad driving or map-goal navigation only.
NAV_MODES = frozenset(('IDLE', 'ROS_CONTROL', 'NAVIGATION'))


def validate_nav_mode(mode, target_id=''):
    if mode not in NAV_MODES:
        raise ValueError('unknown_mode')
    if target_id:
        raise ValueError('invalid_target_id')
    return mode


def validate_mode(mode, target_id=''):
    if mode not in MODES:
        raise ValueError('unknown_mode')
    if target_id and (mode != 'FOLLOW' or len(target_id) > 64 or
                      len(target_id.split(':')) != 2 or
                      not all(s.isdecimal() for s in target_id.split(':'))):
        raise ValueError('invalid_target_id')
    return mode


def manual_command(values, age, frame, max_linear=.2, max_angular=.5, radius=.4, *, max_reverse=None):
    """Reject unsupported axes, stale/NaN input; Ackermann yaw requires translation."""
    if (frame != 'base_link' or not math.isfinite(age) or not 0 <= age <= .2 or
            not all(math.isfinite(v) for v in values) or
            any(v != 0 for v in (values[1], values[2], values[3], values[4]))):
        return 0., 0.
    reverse = max_linear if max_reverse is None else max_reverse
    v = max(-reverse, min(max_linear, values[0]))
    bound = min(max_angular, abs(v)/radius)
    return v, max(-bound, min(bound, values[5]))


MOVED_M = .05


def disturbed(before, after, control):
    """True when the vehicle really moved or was authorized while a map was prepared.

    before/after: (count of moving wheel messages, wheel position). Late messages are not motion:
    loading navigation delays them for more than a second, and the localization worker itself needs
    fresh inputs to confirm a pose. The position catches a move whose messages were lost.
    """
    return (before[0] != after[0] or math.dist(before[1], after[1]) > MOVED_M
            or control.get('authority_state') != 'DISARMED' or control.get('command_mode') != 'IDLE')


class UnitOwner:
    """All nested setsid children stay in one cgroup; stop waits for its removal.

    BindsTo also kills the module if the resident core exits unexpectedly.
    Script arguments are fixed mode names, never user-supplied shell text.
    """

    def __init__(self, root):
        self.root = Path(root).resolve()
        if not (self.root/self.script).is_file():
            raise ValueError('runtime_root_missing')

    @staticmethod
    def run(args, timeout=20):
        return subprocess.run(args, check=True, capture_output=True, text=True, timeout=timeout)

    def active(self):
        result = subprocess.run(['systemctl', '--user', 'show', self.unit,
                                 '-p', 'ActiveState', '--value'], capture_output=True, text=True, timeout=3)
        return result.stdout.strip() in ('active', 'activating', 'deactivating', 'reloading')

    def stop(self):
        # systemctl stop waits for every child, including camera launch subgroups.
        result = subprocess.run(['systemctl', '--user', 'stop', self.unit],
                                capture_output=True, text=True, timeout=20)
        if result.returncode not in (0, 5):
            raise RuntimeError(f'{self.kind}_stop_failed')
        if self.active():
            raise RuntimeError(f'old_{self.kind}_not_reaped')

    def start_unit(self, profile):
        if self.active():
            raise RuntimeError(f'{self.kind}_busy')
        # The transient user unit does not inherit the caller's environment.
        # Forward paths and ROS isolation only; the child sources the same private env file.
        environment = [f'--setenv={name}={os.environ[name]}'
                       for name in ('ROSCAR_ROBOT_ENV', 'XDG_STATE_HOME', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY')
                       if name in os.environ]
        log = self.root/'artifacts/demo-runtime'/f'{self.kind}-{profile.lower()}.log'
        self.run(['systemd-run', '--user', '--quiet', '--collect', '--unit='+self.unit,
                  '--property=KillMode=control-group', '--property=KillSignal=SIGINT', '--property=TimeoutStopSec=12',
                  '--property=StandardOutput=append:'+str(log),
                  '--property=StandardError=inherit',
                  '--property=BindsTo=roscar-robot.service', '--property=After=roscar-robot.service',
                  '--working-directory='+str(self.root), *environment, '/bin/bash',
                  str(self.root/self.script), profile])


class ModuleOwner(UnitOwner):
    unit = 'roscar-demo-module.service'
    kind = 'module'
    script = 'scripts/run_demo_module.sh'

    def start(self, mode):
        self.start_unit('MAPPING' if mode == 'MAPPING' else validate_mode(mode))


class GuardOwner(UnitOwner):
    unit = 'roscar-demo-guard.service'
    kind = 'guard'
    script = 'scripts/run_demo_guard.sh'

    def start(self, profile):
        if profile not in ('camera', 'lidar', 'mapping'):
            raise ValueError('unknown_guard_profile')
        self.start_unit(profile)
