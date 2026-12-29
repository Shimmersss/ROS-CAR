"""Choose a clear retreat when the planned path asks for closely spaced reversals."""
import math


DISTANCE = .34
MIN_LOOKAHEAD = .26
# The same conservative rear-axle footprint used by the simulated Nav2 stack.
REAR, FRONT, HALF_WIDTH = .08, .32, .15


def yaw_of(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def needs_retreat(poses):
    """Detect two direction changes near the start, spaced inside the lookahead."""
    distance = 0.
    previous_direction = 0
    previous_switch = -math.inf
    for first, second in zip(poses, poses[1:]):
        start, end = first.pose, second.pose
        dx = end.position.x - start.position.x
        dy = end.position.y - start.position.y
        step = math.hypot(dx, dy)
        if step < .01:
            continue
        yaw = yaw_of(start.orientation)
        direction = 1 if math.cos(yaw)*dx + math.sin(yaw)*dy > 0. else -1
        if previous_direction and direction != previous_direction:
            if distance - previous_switch < MIN_LOOKAHEAD:
                return True
            previous_switch = distance
        distance += step
        if distance > 2 * DISTANCE:
            break
        previous_direction = direction
    return False


def rear_is_clear(grid, pose, distance=DISTANCE):
    """Check the swept rectangle against lethal/unknown cells in the current local grid."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    info = grid.info
    resolution = info.resolution
    origin = info.origin.position
    if resolution <= 0. or grid.header.frame_id != 'map':
        return False

    # Expand by a cell's half diagonal so any intersecting cell center is tested.
    half_cell = resolution / math.sqrt(2.)
    rear = distance + REAR + half_cell
    front = FRONT + half_cell
    half_width = HALF_WIDTH + half_cell
    corners = [(x + c*u - s*v, y + s*u + c*v)
               for u in (-rear, front) for v in (-half_width, half_width)]
    cols = [math.floor((pt[0] - origin.x) / resolution) for pt in corners]
    rows = [math.floor((pt[1] - origin.y) / resolution) for pt in corners]
    if min(cols) < 0 or max(cols) >= info.width or min(rows) < 0 or max(rows) >= info.height:
        return False
    for row in range(min(rows), max(rows) + 1):
        dy = origin.y + (row + .5)*resolution - y
        for col in range(min(cols), max(cols) + 1):
            cost = grid.data[row * info.width + col]
            if 0 <= cost < 100:
                continue
            dx = origin.x + (col + .5)*resolution - x
            if -rear <= c*dx + s*dy <= front and abs(-s*dx + c*dy) <= half_width:
                return False
    return True
