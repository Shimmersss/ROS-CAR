"""Follow/navigation switching policy for the demo runtime.

Pure planning only: no ROS, systemd or process calls. The runtime manager is expected to
execute the returned steps in order (see docs/demo/导航跟随双切换设计.md).

Model
- module: the single on-demand heavy process group (one systemd unit, as today).
  PERCEPTION = camera + Pose/ReID (FOLLOW and PERCEPTION modes), NAVIGATION = MID360 +
  Point-LIO + Nav2 (no camera), plus the existing RELATIVE and capture modules.
- guard profile: the one motion_guard process. 'camera' is the follow guard
  (no scan); 'lidar' is the navigation guard (MID360 scan envelope, navigation safety profile).
  Exactly one guard runs; changing the profile means stopping one guard and starting the other.
- source: who may feed the velocity gateway: follow / navigation / manual / relative / none.

Gamepad takeover (user decision 2026-12-03): ROS_CONTROL keeps a PERCEPTION or NAVIGATION
module running and only switches the velocity source, so the takeover is immediate, mapping
and owner tracking survive, and LB+X / LB+Y hand back to FOLLOW / NAVIGATION.
"""
from dataclasses import dataclass
from .runtime import MODES, CAPTURE_MODES

MODULE_FOR_MODE = {'FOLLOW': 'PERCEPTION', 'PERCEPTION': 'PERCEPTION', 'NAVIGATION': 'NAVIGATION',
                   'RELATIVE': 'RELATIVE', **{m: m for m in CAPTURE_MODES}}
# Modules a gamepad takeover leaves running. Capture and RELATIVE hold task leases or their
# own motion, so a takeover stops them exactly as today.
TAKEOVER_KEEPS = frozenset(('PERCEPTION', 'NAVIGATION'))
# Modules a plain stop (B, /robot/stop, voice STOP) leaves running: the navigation stack, so the
# map and localization survive. Explicit /robot/set_mode IDLE still unloads everything.
STOP_KEEPS = frozenset(('NAVIGATION',))
ARM = {'FOLLOW': 'FOLLOW', 'NAVIGATION': 'EXTERNAL', 'ROS_CONTROL': 'EXTERNAL'}
SOURCE = {'FOLLOW': 'follow', 'NAVIGATION': 'navigation', 'ROS_CONTROL': 'manual', 'RELATIVE': 'relative'}


def guard_profile(module):
    return 'lidar' if module == 'NAVIGATION' else 'camera'


@dataclass(frozen=True)
class Plan:
    mode: str
    module: object  # module name or None
    guard: str
    source: str
    steps: tuple


def plan(current_module, target_mode, *, stop=False, current_guard=None, restart_navigation=False, new_map=False,
         load_navigation=False):
    """Steps from the running module to target_mode.

    current_module: the module now running (None when none). stop=True plans a plain stop:
    the target is IDLE and STOP_KEEPS decides whether the module stays.
    Every plan starts with 'zero_and_stop' (zero velocity, guard STOP, cancel goals/capture);
    'stop_guard' always precedes 'start_guard', and the module that needs the new guard starts
    after it, so two guards never run together.
    """
    if target_mode not in MODES:
        raise ValueError('unknown_mode')
    if load_navigation:  # idle with navigation loaded: start it when missing, keep a running one
        if target_mode != 'IDLE' or stop or restart_navigation or current_guard == 'mapping':
            raise ValueError('load_requires_idle')
    if current_module is not None and current_module not in set(MODULE_FOR_MODE.values()):
        raise ValueError('unknown_module')
    if stop and target_mode != 'IDLE':
        raise ValueError('stop_plans_target_idle')
    if new_map and not restart_navigation:
        raise ValueError('new_map_requires_navigation_restart')
    if restart_navigation:
        if target_mode != 'IDLE' or stop or current_module not in (None, 'NAVIGATION', 'PERCEPTION'):
            raise ValueError('restart_requires_idle_or_navigation')
        module = 'NAVIGATION'
    elif load_navigation:
        module = 'NAVIGATION'
    elif target_mode == 'ROS_CONTROL':
        module = current_module if current_module in TAKEOVER_KEEPS else None
    elif target_mode == 'IDLE':
        module = current_module if stop and current_module in STOP_KEEPS else None
    else:
        module = MODULE_FOR_MODE[target_mode]
    steps = ['zero_and_stop']
    if (restart_navigation or module != current_module) and current_module is not None:
        steps.append('stop_module')
    if current_guard not in (None, 'camera', 'lidar', 'mapping'):
        raise ValueError('unknown_guard_profile')
    old_guard = current_guard or guard_profile(current_module)
    new_guard = guard_profile(module)
    # Mapping has its own lidar limits. Keep them during takeover and
    # ordinary STOP, but replace the guard before saved-map localization.
    if new_map or (module == 'NAVIGATION' and old_guard == 'mapping' and not restart_navigation):
        new_guard = 'mapping'
    if new_guard != old_guard:
        steps += ['stop_guard', 'start_guard:'+new_guard]
    if (restart_navigation or module != current_module) and module is not None:
        steps.append('start_module:'+module)
    if target_mode == 'FOLLOW':
        steps.append('claim_owner')
    if target_mode in ARM:
        steps.append('arm:'+ARM[target_mode])
    return Plan(target_mode, module, new_guard, SOURCE.get(target_mode, 'none'), tuple(steps))
