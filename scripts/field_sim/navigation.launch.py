"""The car's saved-map navigation launch without the lidar driver, Point-LIO and small_gicp."""
from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_directory

nav = runpy.run_path(str(Path(get_package_share_directory('navigation_bringup'))/'launch/navigation.launch.py'))
names = nav['generate_launch_description'].__globals__
names['mid360_launch'].point_lio_node = lambda *_: None
names['mid360_launch'].processing_nodes = lambda _cfg, **_options: []
start, make = names['start'], names['Node']


def node(**k):
    if k['package'] == 'small_gicp_relocalization':
        return None
    return make(**k)


names['Node'] = node
# start() registers an exit handler per node, so drop the missing ones before it does.
handler = names['OnProcessExit']


def on_exit(target_action=None, **k):
    return None if target_action is None else handler(target_action=target_action, **k)


register = names['RegisterEventHandler']
names['OnProcessExit'] = on_exit
names['RegisterEventHandler'] = lambda h: None if h is None else register(h)
names['start'] = lambda context: [a for a in start(context) if a is not None]
generate_launch_description = nav['generate_launch_description']
