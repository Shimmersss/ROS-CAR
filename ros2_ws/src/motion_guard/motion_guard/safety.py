"""Pure conservative swept-envelope check. No motor commands or ROS imports."""
from dataclasses import dataclass
import math

STATIONARY_LINEAR_MPS = .005
STATIONARY_YAW_RPS = .03
SOFT_STOPS = frozenset(('requested_direction_blocked', 'direction_change_wait'))
OBSTACLE_STOPS = frozenset(('obstacle_in_stopping_envelope', 'requested_direction_blocked'))


def obstacle_pause(enabled, armed_external, ready, reason):
    """Suppress only obstacle faults while blocked. No state survives a clear check."""
    return enabled and armed_external and not ready and reason in OBSTACLE_STOPS


@dataclass(frozen=True)
class SafetyConfig:
    length_m: float = .5
    width_m: float = .4
    margin_m: float = .15
    max_linear_mps: float = .2
    max_reverse_mps: float = .2
    max_angular_rps: float = .5
    reaction_s: float = 1.0
    deceleration_mps2: float = .3
    scan_timeout_s: float = .3
    request_timeout_s: float = .2
    target_timeout_s: float = .5
    sampling_margin_m: float = .02
    allow_infinite_clear: bool = False

    def __post_init__(self):
        for key, value in vars(self).items():
            if key == 'allow_infinite_clear':
                continue
            if not math.isfinite(value) or value <= 0:
                raise ValueError(key+' must be finite and positive')
        if self.reaction_s < self.scan_timeout_s + .55:
            raise ValueError('reaction_s must cover scan age + 0.5s driver timeout + 0.05s gate period')
        if self.max_linear_mps > 1 or self.max_reverse_mps > 1 or self.max_angular_rps > 2:
            raise ValueError('Configured velocity exceeds project gate limits')
        if self.sampling_margin_m > .05:
            raise ValueError('sampling_margin_m must be <= .05')


def stopping_distance(speed, config):
    return speed*config.reaction_s + speed**2/(2*config.deceleration_mps2)


def lateral_travel_bound(speed, config, horizon):
    """Upper-bound lateral travel as heading grows from zero during braking."""
    previous_distance = limit = 0.
    for sample in range(1, 9):
        elapsed = horizon*sample/8
        braking = max(0., elapsed-config.reaction_s)
        distance = speed*elapsed - .5*config.deceleration_mps2*braking**2
        # The heading bound increases throughout this interval, so use its end.
        limit += (distance-previous_distance)*math.sin(config.max_angular_rps*elapsed)
        previous_distance = distance
    return limit


def directional_bounds(config, direction, step, *, min_turn_radius_m=0., rear_axle_x_m=0.):
    """Conservative bounds along a signed braking path.

    A positive radius is a calibrated lower bound at the rear axle, whose x
    origin is specified in the same body frame as the obstacle check.
    """
    half_x = config.length_m/2 + config.margin_m
    half_y = config.width_m/2 + config.margin_m
    corner = math.hypot(half_x, half_y)
    # Allow small undetected planar drift and yaw at rest. The scan sampling
    # margin still applies to all envelopes, including the stationary body.
    idle_horizon = config.reaction_s + STATIONARY_LINEAR_MPS/config.deceleration_mps2
    idle_margin = idle_horizon*(math.sqrt(2.)*STATIONARY_LINEAR_MPS + corner*STATIONARY_YAW_RPS)
    if direction == 0:
        return (-half_x-config.sampling_margin_m-idle_margin,
                half_x+config.sampling_margin_m+idle_margin,
                half_y+config.sampling_margin_m+idle_margin)

    speed = config.max_linear_mps if direction > 0 else config.max_reverse_mps
    travel = stopping_distance(speed, config)
    # Include possible lateral drift while the chassis decelerates.
    horizon = config.reaction_s + speed/config.deceleration_mps2
    margin = config.sampling_margin_m + travel*step + idle_margin + horizon*STATIONARY_LINEAR_MPS
    angle = config.max_angular_rps*horizon
    axle_offset = abs(rear_axle_x_m) if min_turn_radius_m > 0. else 0.
    if angle >= math.pi/2:
        extent = corner + travel + margin + 2.*axle_offset
        return -extent, extent, extent
    angle_x = min(angle, math.atan2(half_y, half_x))
    angle_y = min(angle, math.atan2(half_x, half_y))
    x_extent = half_x*math.cos(angle_x) + half_y*math.sin(angle_x) + margin
    y_extent = (half_y*math.cos(angle_y) + half_x*math.sin(angle_y)
                + lateral_travel_bound(speed, config, horizon) + margin)
    x_extent += axle_offset*(1.-math.cos(angle))
    y_extent += axle_offset*math.sin(angle)
    trailing_extent = x_extent
    if min_turn_radius_m > 0.:
        travel_bound = travel + horizon*STATIONARY_LINEAR_MPS
        turn = travel_bound/min_turn_radius_m
        yaw_error = STATIONARY_YAW_RPS*horizon
        if turn+yaw_error < math.pi/2:
            # At arc length s the axle has moved at least R*sin(s/R) away from
            # the obstacle (integral of cos(s/R)). Its trailing corner can gain
            # at most half_y*sin(s/R) in the opposite direction. Bound small
            # residual yaw separately for both the axle path and the corner.
            corner_from_axle = math.hypot(half_x + direction*rear_axle_x_m, half_y)
            trailing_extent = min(x_extent, half_x + margin
                                  + max(0., half_y-min_turn_radius_m)*math.sin(turn)
                                  + (travel_bound + corner_from_axle)*yaw_error)
    if direction > 0:
        return -trailing_extent, x_extent+travel, y_extent
    return -x_extent-travel, trailing_extent, y_extent


def inside_bounds(x, y, bounds):
    return bounds[0] <= x <= bounds[1] and abs(y) <= bounds[2]


def clearance(scan, transform, v, w, c, *, active_directions=None, min_turn_radius_m=0.,
              rear_axle_x_m=0., ignore_near_returns=False, mapping_zero_handoff=False):
    """Check scan returns in the chassis and its conservative braking range.

    Reject incomplete coverage: unknown/no-return bins cannot establish clearance
    unless the operator explicitly opts into the sensor's +inf free-space contract.
    transform = planar laser->base (x,y,yaw), from timestamped TF.
    """
    if (not all(map(math.isfinite,(v,w)))
            or not -c.max_reverse_mps <= v <= c.max_linear_mps
            or abs(w)>c.max_angular_rps):
        return False, 'invalid_velocity_request'
    fields = (scan.angle_min, scan.angle_max, scan.angle_increment, scan.range_min, scan.range_max)
    if (not all(math.isfinite(x) for x in fields) or scan.angle_increment <= 0
            or not 0 <= scan.range_min < scan.range_max or len(scan.ranges) < 16):
        return False, 'malformed_scan'
    span = (len(scan.ranges)-1)*scan.angle_increment
    if abs(scan.angle_max-scan.angle_min-span) > 2*scan.angle_increment or span < 2*math.pi-.1:
        return False, 'incomplete_scan_coverage'
    if scan.angle_increment > math.radians(2):
        return False, 'scan_resolution_too_low'
    x, y, yaw = transform
    if not all(math.isfinite(a) for a in transform):
        return False, 'invalid_mount'
    # A full angular scan still cannot see inside range_min. That blind disk
    # must lie inside the confirmed rectangular body, not in traversable space.
    if abs(x)+scan.range_min>c.length_m/2 or abs(y)+scan.range_min>c.width_m/2:
        return False, 'sensor_blind_zone_outside_body'
    direction = int(v > 0.) - int(v < 0.)
    if active_directions is None:
        # Without feedback, cover the maximum stopping distance in every direction.
        travel = stopping_distance(max(c.max_linear_mps, c.max_reverse_mps), c)
        radius = (math.hypot(c.length_m, c.width_m)/2 + c.margin_m + travel
                  + c.sampling_margin_m + travel*scan.angle_increment)
    else:
        if not direction and w:
            return False, 'invalid_velocity_request'
        geometry = dict(min_turn_radius_m=min_turn_radius_m, rear_axle_x_m=rear_axle_x_m)
        occupied_bounds = [directional_bounds(c, sign, scan.angle_increment, **geometry)
                           for sign in {0, *active_directions}]
        requested_bounds = directional_bounds(c, direction, scan.angle_increment, **geometry)
        radius = max(math.hypot(max(abs(lo), abs(hi)), width)
                     for lo, hi, width in (*occupied_bounds, requested_bounds))
    required_range = math.hypot(x,y) + radius
    if scan.range_max < required_range:
        return False, 'insufficient_sensor_range'
    requested_blocked = False
    # Only a validated zero command with wheel feedback and no residual
    # braking direction may hold authority alongside a nearby obstacle.
    stationary = (mapping_zero_handoff and active_directions is not None
                  and not active_directions and v == w == 0.)
    near_at_rest = False
    for i, value in enumerate(scan.ranges):
        if math.isinf(value) and value > 0 and c.allow_infinite_clear:
            continue
        if not math.isfinite(value) or not scan.range_min <= value <= scan.range_max:
            return False, 'unknown_scan_return'
        if ignore_near_returns:
            continue
        angle = scan.angle_min+i*scan.angle_increment+yaw
        px, py = x+value*math.cos(angle), y+value*math.sin(angle)
        if active_directions is None:
            if math.hypot(px,py) <= radius:
                return False, 'obstacle_in_stopping_envelope'
        elif any(inside_bounds(px, py, bounds) for bounds in occupied_bounds):
            if stationary:
                near_at_rest = True
                continue  # Validate every remaining beam.
            return False, 'obstacle_in_stopping_envelope'
        elif inside_bounds(px, py, requested_bounds):
            requested_blocked = True
    if near_at_rest:
        return True, 'stationary_near_obstacle'
    if requested_blocked:
        return False, 'requested_direction_blocked'
    if active_directions is not None and direction and -direction in active_directions:
        return False, 'direction_change_wait'
    return True, 'near_returns_ignored' if ignore_near_returns else 'clear'
