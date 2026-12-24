"""Forward speed profile and reverse speed envelope for Ackermann MPPI."""
import math

MAX_SPEED = .50
CRUISE_MIN = .10
ACCEL = .38
LATERAL_ACCEL = .25  # 0.50 m/s on a 1 m radius; tighter turns are limited by the yaw rate


def approach_speed(gap, decel, reaction):
    """Fastest speed whose reaction and braking distance fits in the gap."""
    lag = reaction*decel
    return math.sqrt(lag**2+2*decel*max(0., gap))-lag


def speed_profile(pose, goal, plan, clearance, decel, speed, reaction=.35):
    """Return (remaining arc, speed) samples and the first limiting constraint."""
    if (not pose or not goal or len(plan) < 2 or math.isnan(clearance)
            or not all(map(math.isfinite, (*pose, *goal, speed, decel))) or decel <= 0):
        return [], 'waiting'
    # Project onto the nearest segment. Truncate at the first gear reversal.
    best = math.inf
    for i, (a, b) in enumerate(zip(plan, plan[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length2 = dx*dx+dy*dy
        if length2 < 1e-8:
            continue
        u = max(0., min(1., ((pose[0]-a[0])*dx+(pose[1]-a[1])*dy)/length2))
        q = a[0]+u*dx, a[1]+u*dy
        error = math.dist(q, pose[:2])
        if error < best:
            best, start, first = error, i+1, q
    if best > .45:
        return [], 'waiting'

    arc, angles = [0.], []
    last, end = first, 'goal'
    for p in plan[start:]:
        ds = math.dist(last, p)
        if ds < .002:
            continue
        heading = math.atan2(p[1]-last[1], p[0]-last[0])
        if angles and math.cos(heading-angles[-1]) < 0:
            end = 'cusp'
            break
        angles.append(heading)
        arc.append(arc[-1]+ds)
        last = p
    if not angles:
        return [(0., 0.)], end
    if math.cos(angles[0]-pose[2]) < 0:
        return [], 'cusp'

    # Lateral acceleration bound at each vertex, with terminal rest at goal/cusp.
    limits = [MAX_SPEED]*len(arc)
    reasons = ['open']*len(arc)
    for i in range(1, len(angles)):
        angle = abs(math.remainder(angles[i]-angles[i-1], math.tau))
        k = 2*angle/(arc[i+1]-arc[i-1])
        if k > LATERAL_ACCEL/MAX_SPEED**2:
            limits[i] = max(CRUISE_MIN, math.sqrt(LATERAL_ACCEL/k))
            reasons[i] = 'turn'
    limits[-1], reasons[-1] = 0., end
    # Reverse pass propagates braking requirements to points before the turn.
    for i in range(len(arc)-2, -1, -1):
        bound = math.sqrt(limits[i+1]**2+2*decel*(arc[i+1]-arc[i]))
        if bound < limits[i]:
            limits[i], reasons[i] = bound, reasons[i+1]
    # Retain a response allowance for the front scan and goal pose uncertainty.
    for i, s in enumerate(arc[:-1]):
        for gap, label, delay in ((clearance-.08, 'obstacle', reaction),
                                  (math.dist(pose[:2], goal)-.12, 'goal', .35)):
            bound = max(CRUISE_MIN, approach_speed(gap-s, decel, delay))
            if bound < limits[i]:
                limits[i], reasons[i] = bound, label
    # Forward pass from the last delivered request constrains acceleration.
    limits[0] = min(limits[0], max(0., speed))
    for i in range(1, len(arc)):
        limits[i] = min(limits[i], math.sqrt(limits[i-1]**2+2*ACCEL*(arc[i]-arc[i-1])))
    return list(zip(arc, limits)), reasons[0]


def sample(profile, distance):
    for (a, u), (b, v) in zip(profile, profile[1:]):
        if distance <= b:
            return math.sqrt(max(0., u*u+(v*v-u*u)*(distance-a)/(b-a)))
    return profile[-1][1] if profile else 0.


def reverse_leg(pose, plan):
    """Distance left on a reverse prefix, without snapping onto an overlapping exit."""
    if not pose or len(plan) < 2:
        return 0.
    x, y, yaw = pose
    forward = math.cos(yaw), math.sin(yaw)
    last = plan[0]
    for point in plan[1:]:
        dx, dy = point[0]-last[0], point[1]-last[1]
        if dx*forward[0]+dy*forward[1] >= 0:
            break
        last = point
    if last == plan[0]:
        return 0.
    return max(0., (x-last[0])*forward[0]+(y-last[1])*forward[1])


def reverse_limit(remaining, clear):
    # Leave 7 cm for the MPPI cusp tolerance. A 150 ms response margin and
    # modest braking slope taper the speed before handover to fine adjustment.
    if not clear:
        return .08
    lag = .15*.20
    safe = math.sqrt(lag*lag + 2*.20*max(0., remaining-.07)) - lag
    return min(.30, max(.08, safe))
