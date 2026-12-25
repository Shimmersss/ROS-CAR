from glob import glob
from setuptools import setup
setup(name='gamepad_teleop', version='0.1.0', packages=['gamepad_teleop'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/gamepad_teleop']),
                  ('share/gamepad_teleop', ['package.xml']),
                  ('share/gamepad_teleop/config', glob('config/*.yaml')),
                  ('share/gamepad_teleop/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools'], license='PolyForm-Noncommercial-1.0.0',
      maintainer='ROSCAR maintainers', maintainer_email='maintainer@example.invalid',
      description='Gamepad manual control through the demo ROS_CONTROL facade',
      entry_points={'console_scripts': ['gamepad_teleop = gamepad_teleop.node:main']})
