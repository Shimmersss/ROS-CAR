"""Last confirmed vehicle pose on a saved map, kept across restarts. No ROS imports.

goal_navigator writes it only after the runtime accepted a localization. The demo runtime uses it as
the operator pose of the first NAVIGATION request, so fresh registration must still confirm it.
"""
import json
import math
import os
from pathlib import Path
import tempfile
import time

MOVED_M = .05
TURNED_RAD = math.radians(2.)


def default_path():
    return Path(os.environ.get('XDG_STATE_HOME') or Path.home()/'.local/state')/'roscar/last_pose.json'


def current_map():
    """(grid yaml, cloud pcd) the navigation module loads: the console's choice, else robot.env.

    Mirrors scripts/run_demo_module.sh; the module start still verifies the chosen files.
    """
    choice = Path.home()/'.config/roscar/navigation-map.json'
    if choice.exists():
        grid = Path.home()/'ROSCAR-maps'/(json.loads(choice.read_text())['name']+'.yaml')
        return str(grid), str(grid.with_suffix('.pcd'))
    return os.environ['NAV_MAP'], os.environ['NAV_CLOUD_MAP']


def map_key(grid, cloud):
    """Identify the map files: a replaced or edited map must not reuse an old pose."""
    key = []
    for path in (Path(grid), Path(cloud)):
        info = path.stat()
        key += [str(path), info.st_size, info.st_mtime_ns]
    return key


def moved(old, new):
    return (old is None or math.hypot(new[0]-old[0], new[1]-old[1]) >= MOVED_M
            or abs(math.remainder(new[2]-old[2], 2*math.pi)) >= TURNED_RAD)


def save(path, key, pose):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False) as f:
        try:
            json.dump(dict(map=key, pose=[round(float(v), 4) for v in pose], stamp_ns=time.time_ns()), f)
            f.flush()
            os.fsync(f.fileno())
            os.replace(f.name, path)
        finally:
            Path(f.name).unlink(missing_ok=True)


def load(path, key):
    """((x, y, yaw), stamp_ns), or None when absent, damaged or recorded on another map."""
    try:
        data = json.loads(Path(path).read_text())
        pose = tuple(float(v) for v in data['pose'])
        if data['map'] == key and len(pose) == 3 and all(map(math.isfinite, pose)):
            return pose, int(data['stamp_ns'])
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


def discard(path):
    Path(path).unlink(missing_ok=True)
