import os
from glob import glob
from setuptools import setup
setup(name='navigation_bringup',version='0.1.0',packages=['navigation_bringup'],
      data_files=[('share/ament_index/resource_index/packages',['resource/navigation_bringup']),
                  ('share/navigation_bringup',['package.xml'])]+[
          # Files only: a stray __pycache__ directory must not break installation.
          ('share/navigation_bringup/'+d,[f for f in glob(d+'/*') if os.path.isfile(f)]) for d in ('config','launch','behavior_trees')],
      install_requires=['setuptools'],license='PolyForm-Noncommercial-1.0.0',maintainer='ROSCAR maintainers',
      maintainer_email='maintainer@example.invalid',description='Guarded Nav2 navigation',
      entry_points={'console_scripts':['odom_tf = navigation_bringup.odom_tf:main',
              'follow_goal = navigation_bringup.follow_goal:main',
              'velocity_adapter = navigation_bringup.velocity_adapter:main',
              'ackermann_smoother = navigation_bringup.ackermann_smoother:main',
              'lio_odom_bridge = navigation_bringup.lio_odom_bridge:main',
              'mid360_scan = navigation_bringup.mid360_scan:main',
              'cloud_map_recorder = navigation_bringup.cloud_map_recorder:main',
              'goal_navigator = navigation_bringup.goal_navigator:main',
              'depth_obstacles = navigation_bringup.depth_obstacles:main']})
