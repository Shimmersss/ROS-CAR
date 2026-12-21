"""Gamepad -> velocity request and operator events; no ROS dependencies.

The gamepad never arms by itself: motion needs a held deadman button, an explicit
deadman+arm combo (the node then asks the demo runtime for ROS_CONTROL, which does the
guard's epoch-bound authorization) and fresh /joy input. Releasing the deadman or losing
/joy yields zero immediately. Steering is a curvature (Ackermann): no speed, no turn.
"""
import math
from dataclasses import dataclass, fields


@dataclass
class GamepadConfig:
    # Default layout follows the vendor wheeltec_joy defaults for joy_node (Xbox style):
    # axes LX0 LY1 LT2 RX3 RY4 RT5; buttons A0 B1 X2 Y3 LB4 RB5 BACK6 START7.
    axis_linear: int = 1
    axis_angular: int = 3
    invert_linear: bool = False
    invert_angular: bool = False
    deadzone: float = 0.12
    deadman_button: int = 4
    arm_button: int = 7
    stop_button: int = 1
    estop_button: int = 6
    follow_button: int = -1  # -1 disables; deadman+button asks the runtime for FOLLOW
    navigation_button: int = -1  # -1 disables; deadman+button asks the runtime for NAVIGATION
    # -1 disables. Pressing this button with deadman held resets a latched ESTOP/FAULT
    # (user request 2026-12-04; hold time and centered sticks dropped 2026-12-14). Reset only disarms.
    reset_button: int = -1
    # -1 disables. Holding deadman + this axis (D-pad up or down) with centered sticks asks to
    # save the map (user request 2026-12-11). A pad without the axis keeps driving normally.
    map_action_axis: int = -1  # Xbox hat X, positive = left
    save_map_axis: int = -1
    save_map_hold_s: float = 1.0
    nav_gears: bool = False
    high_gear_enabled: bool = False
    gear_button: int = 5  # RB cycles the gear, with LB held and both sticks centered
    max_linear_mps: float = 0.10
    medium_linear_mps: float = 0.30
    max_reverse_mps: float = 0.10
    high_linear_mps: float = 0.50
    high_reverse_mps: float = 0.30
    max_angular_rps: float = 0.5
    min_turn_radius_m: float = 0.4  # full stick = this radius; |w| <= |v| / radius
    linear_accel_mps2: float = 0.4  # speed-up slew only; any decrease is immediate
    angular_accel_rps2: float = 1.5
    joy_timeout_s: float = 0.5

    def validate(self):
        for name in ('axis_linear', 'axis_angular', 'deadman_button', 'arm_button', 'stop_button', 'estop_button'):
            if getattr(self, name) < 0:
                raise ValueError(name + ' must be a valid index')
        if self.axis_linear == self.axis_angular:
            raise ValueError('Linear and angular axes must differ')
        if self.map_action_axis >= 0 and self.map_action_axis in (
                self.axis_linear, self.axis_angular, self.save_map_axis):
            raise ValueError('map_action_axis conflicts with another axis')
        if self.save_map_axis >= 0 and self.save_map_axis in (self.axis_linear, self.axis_angular):
            raise ValueError('save_map_axis must not be a driving axis')
        buttons = [self.deadman_button, self.arm_button, self.stop_button, self.estop_button]
        for optional in (self.follow_button, self.navigation_button, self.reset_button):
            if optional >= 0:
                buttons.append(optional)
        if self.high_gear_enabled or self.nav_gears:
            if self.gear_button < 0:
                raise ValueError('gear_button must be a valid index')
            buttons.append(self.gear_button)
        if len(set(buttons)) != len(buttons):
            raise ValueError('Each gamepad function needs its own button')
        values = [self.deadzone, self.max_linear_mps, self.max_reverse_mps,
                  self.medium_linear_mps, self.high_linear_mps, self.high_reverse_mps, self.max_angular_rps,
                  self.min_turn_radius_m, self.linear_accel_mps2, self.angular_accel_rps2, self.joy_timeout_s,
                  self.save_map_hold_s]
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
            raise ValueError('Gamepad limits must be finite numbers')
        if not 0 <= self.deadzone < 0.5:
            raise ValueError('deadzone must be within [0, 0.5)')
        if min(self.max_linear_mps, self.max_reverse_mps, self.max_angular_rps) < 0:
            raise ValueError('Speed limits must be non-negative')
        if self.max_linear_mps > 0.5 or self.max_reverse_mps > 0.5 or self.max_angular_rps > 1.0:
            raise ValueError('Gamepad limits above 0.5 m/s or 1.0 rad/s need a separate review')
        if self.high_gear_enabled and not (self.max_linear_mps < self.medium_linear_mps < self.high_linear_mps <= 0.5
                                          and self.max_reverse_mps <= self.high_reverse_mps <= 0.5):
            raise ValueError('Forward gears must increase and reverse limits must not decrease, up to 0.5 m/s')
        if not 0.2 <= self.min_turn_radius_m <= 5.0:
            raise ValueError('min_turn_radius_m must be within [0.2, 5] metres')
        if self.linear_accel_mps2 <= 0 or self.angular_accel_rps2 <= 0:
            raise ValueError('Acceleration limits must be positive')
        if not 0.1 <= self.joy_timeout_s <= 1.0:
            raise ValueError('joy_timeout_s must be within [0.1, 1.0] seconds')
        if not 0.5 <= self.save_map_hold_s <= 5.0:
            raise ValueError('save_map_hold_s must be within [0.5, 5] seconds')
        return self

    @classmethod
    def from_mapping(cls, values):
        names = {f.name for f in fields(cls)}
        unknown = set(values) - names
        if unknown:
            raise ValueError('Unknown gamepad settings: ' + ', '.join(sorted(unknown)))
        return cls(**values).validate()


def shape(value, deadzone):
    """Deadzone with rescale so the usable range still reaches +-1."""
    if not math.isfinite(value) or abs(value) <= deadzone:
        return 0.
    return math.copysign(min(1., (abs(value) - deadzone) / (1. - deadzone)), value)


def slew(previous, target, rate, dt):
    """Limit only growth in magnitude (and sign flips pass through zero)."""
    if target == 0 or previous == 0 or (previous > 0) != (target > 0):
        return math.copysign(min(abs(target), rate * dt), target) if target else 0.
    if abs(target) <= abs(previous):
        return target
    return math.copysign(min(abs(target), abs(previous) + rate * dt), target)


# Oldest accepted Joy sample. On the loaded Jetson /joy is usually <20 ms old but rare
# scheduling stalls reached ~200 ms; user 2026-12-21 chose 350 ms (still below joy_timeout_s).
MAX_JOY_AGE_NS = 350_000_000


class DriveWatchdog:
    """Joy autorepeat stamps cannot establish that the operator is still present."""
    def __init__(self):
        self.last_stamp = 0

    def valid_stamp(self, stamp_ns, now_ns):
        if stamp_ns <= self.last_stamp or not 0 <= now_ns - stamp_ns <= MAX_JOY_AGE_NS:
            return False
        self.last_stamp = stamp_ns
        return True


class TeleopLogic:
    """Feed every /joy sample to update(); call velocity() at the publish rate."""

    def __init__(self, config, *, physical_stick=True):
        self.physical_stick = physical_stick
        self.direction = 0
        self.neutral_since = self.reverse_since = None
        self.block_reverse = False
        self.cfg = config.validate()
        self.gear = 0
        self.axes, self.buttons = (), ()
        self.joy_at = -math.inf
        self.valid = False
        self.released = set()  # a button counts only after it was seen released once
        self.previous = set()
        self.output = (0., 0.)
        self.output_at = None
        self.hat_since, self.hat_neutral = None, False
        self.save_since = None
        self.save_sent = False
        self.save_released = False  # the axis counts only after it was seen at rest once

    def _pressed(self, index):
        return 0 <= index < len(self.buttons) and self.buttons[index] == 1

    def update(self, axes, buttons, now):
        """Returns the operator events on rising edges, highest priority first."""
        axes, buttons = tuple(axes), tuple(int(b) for b in buttons)
        cfg = self.cfg
        needed_axes = max(cfg.axis_linear, cfg.axis_angular)
        needed_buttons = max(cfg.deadman_button, cfg.arm_button, cfg.stop_button,
                             cfg.estop_button, cfg.follow_button, cfg.navigation_button, cfg.reset_button,
                             cfg.gear_button if cfg.high_gear_enabled or cfg.nav_gears else -1)
        self.valid = (len(axes) > needed_axes and len(buttons) > needed_buttons
                      and all(math.isfinite(a) and abs(a) <= 1.001 for a in axes)
                      and all(b in (0, 1) for b in buttons))
        gap = now - self.joy_at
        self.joy_at = now
        if not self.valid or gap > cfg.joy_timeout_s:
            self.hat_since, self.hat_neutral = None, False
        if not self.valid or gap < 0 or gap > cfg.joy_timeout_s:
            self.direction = 0
            self.neutral_since = self.reverse_since = None
        if not self.valid:
            self.axes, self.buttons = (), ()
            self.previous = set()
            self.save_since, self.save_sent = None, False
            return []
        self.axes, self.buttons = axes, buttons
        if self.physical_stick:
            self.filter_rebound(now, gap)
        pressed = {i for i, b in enumerate(buttons) if b == 1}
        self.released |= {i for i, b in enumerate(buttons) if b == 0}
        rising = {i for i in pressed - self.previous if i in self.released}
        self.previous = pressed
        events = []
        hat = axes[cfg.map_action_axis] if 0 <= cfg.map_action_axis < len(axes) else None
        if hat is None or abs(hat) <= .5:
            self.hat_since, self.hat_neutral = None, hat is not None
        else:
            self.save_since = None
            diagonal = 0 <= cfg.save_map_axis < len(axes) and abs(axes[cfg.save_map_axis]) > .5
            if pressed != {cfg.deadman_button} or diagonal or not self.sticks_centered():
                self.hat_since = None
            elif self.hat_neutral:
                direction = 'RELOCALIZE' if hat > .5 else 'NEW_MAP'
                if self.hat_since is None or self.hat_since[0] != direction:
                    self.hat_since = direction, now
                elif now-self.hat_since[1] >= 1.:
                    self.hat_neutral, self.hat_since = False, None
                    return [direction]
            # Never combine a localization gesture with reset, arm or map save.
            return [label for button, label in ((cfg.estop_button, 'ESTOP'), (cfg.stop_button, 'STOP'))
                    if button in rising]
        if cfg.estop_button in rising:
            events.append('ESTOP')
        if cfg.stop_button in rising:
            events.append('STOP')
        deadman = cfg.deadman_button in pressed
        if deadman and cfg.arm_button in rising and self.throttle_idle():
            events.append('ARM')
        if deadman and cfg.follow_button >= 0 and cfg.follow_button in rising:
            events.append('FOLLOW')
        if deadman and cfg.navigation_button >= 0 and cfg.navigation_button in rising:
            events.append('NAVIGATION')
        if (not events and (cfg.high_gear_enabled or cfg.nav_gears)
                and pressed == {cfg.deadman_button, cfg.gear_button} and cfg.gear_button in rising
                and self.sticks_centered() and not (0 <= cfg.save_map_axis < len(axes)
                                                   and abs(axes[cfg.save_map_axis]) > .5)):
            events.append('GEAR')
        if 'ESTOP' in events or 'STOP' in events:
            self.save_since = None  # a stop restarts the map-save hold
            return [e for e in events if e in ('ESTOP', 'STOP')]
        if deadman and cfg.reset_button >= 0 and cfg.reset_button in rising:
            events.append('RESET')  # one press, any stick position: reset never arms
        if self.save_held(pressed == {cfg.deadman_button}, now, gap):
            events.append('SAVE_MAP')
        return events

    def save_held(self, deadman, now, gap):
        """True once per continuous deadman + D-pad hold of save_map_hold_s."""
        cfg = self.cfg
        deflected = 0 <= cfg.save_map_axis < len(self.axes) and abs(self.axes[cfg.save_map_axis]) > .5
        if not deflected:
            self.save_released = True
        if not (deflected and self.save_released and deadman and self.sticks_centered()):
            self.save_since, self.save_sent = None, False
            return False
        if self.save_since is None or gap > cfg.joy_timeout_s:
            self.save_since = now
            return False
        if self.save_sent or now - self.save_since < cfg.save_map_hold_s:
            return False
        self.save_sent = True
        return True

    def filter_rebound(self, now, gap):
        # Only fresh Joy samples count, never repeated velocity timer ticks.
        # Keep raw axes intact for throttle_idle(), takeover and gear checks.
        if gap <= 0 or gap > .055:
            self.neutral_since = self.reverse_since = None
        value = shape(self.axes[self.cfg.axis_linear], self.cfg.deadzone)
        self.block_reverse = False
        if not value:
            self.reverse_since = None
            if self.neutral_since is None:
                self.neutral_since = now
            if now - self.neutral_since >= .100:
                self.direction = 0
            return
        self.neutral_since = None
        sign = 1 if value > 0 else -1
        if self.direction and sign != self.direction:
            if self.reverse_since is None:
                self.reverse_since = now
            if now - self.reverse_since < .060:
                self.block_reverse = True
                return
        self.direction = sign
        self.reverse_since = None

    def throttle_idle(self):
        return self.valid and shape(self.axes[self.cfg.axis_linear], self.cfg.deadzone) == 0

    def sticks_centered(self):
        return (self.throttle_idle()
                and shape(self.axes[self.cfg.axis_angular], self.cfg.deadzone) == 0)

    def fresh(self, now):
        return self.valid and 0 <= now - self.joy_at <= self.cfg.joy_timeout_s

    def deadman(self, now):
        return self.fresh(now) and self._pressed(self.cfg.deadman_button)

    def cycle_gear(self):
        if self.cfg.high_gear_enabled:
            self.gear = (self.gear + 1) % 3

    def target(self, now):
        if not self.deadman(now) or self.block_reverse:
            return 0., 0.
        cfg = self.cfg
        linear = shape(self.axes[cfg.axis_linear], cfg.deadzone) * (-1 if cfg.invert_linear else 1)
        steer = shape(self.axes[cfg.axis_angular], cfg.deadzone) * (-1 if cfg.invert_angular else 1)
        forward = (cfg.max_linear_mps, cfg.medium_linear_mps, cfg.high_linear_mps)[self.gear]
        reverse = cfg.high_reverse_mps if self.gear == 2 else cfg.max_reverse_mps
        turn = cfg.max_angular_rps
        v = linear * (forward if linear > 0 else reverse)
        # Car-like: stick sets curvature; reversing with the stick left gives w < 0.
        w = v * steer / cfg.min_turn_radius_m
        return v, max(-turn, min(turn, w))

    def velocity(self, now):
        v, w = self.target(now)
        dt = 0. if self.output_at is None else max(0., min(.2, now - self.output_at))
        self.output_at = now
        self.output = (slew(self.output[0], v, self.cfg.linear_accel_mps2, dt),
                       slew(self.output[1], w, self.cfg.angular_accel_rps2, dt))
        return self.output

    def reset_output(self):
        self.output, self.output_at = (0., 0.), None
