"""Execute demo wrapper with a recording stub: no ROS or hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

class DemoEntry(unittest.TestCase):
    def test_mapping_only_overrides_saved_map_for_one_child(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            shutil.copy(ROOT/'scripts/run_demo_module.sh', root)
            (root/'demo_runtime_env.sh').write_text(
                'ROOT="$PWD"\nMID360_CONFIG=lidar NAV_SAFETY_CONFIG=guard NAV_MAP=grid NAV_CLOUD_MAP=cloud\n')
            (root/'scripts').mkdir()
            (root/'scripts/run_navigation.sh').write_text('echo "$@"\n')
            def arguments(mode):
                return subprocess.check_output(['bash', 'run_demo_module.sh', mode], cwd=root, text=True).split()
            self.assertIn('mode:=mapping', arguments('MAPPING'))
            self.assertNotIn('map:=grid', arguments('MAPPING'))
            self.assertIn('mode:=localization', arguments('NAVIGATION'))
            self.assertIn('cloud_map:=cloud', arguments('NAVIGATION'))

    def run_wrapper(self, **overrides):
        with tempfile.TemporaryDirectory() as directory:
            scripts = Path(directory)/'scripts'; scripts.mkdir()
            shutil.copy(ROOT/'scripts/run_demo.sh', scripts)
            (scripts/'run_robot_onboard.sh').write_text(
                'env | sort\n')
            env = {k:v for k,v in os.environ.items() if not k.startswith(('FOLLOW_', 'MOTION_', 'WITH_'))}
            env.update(overrides)
            output = subprocess.check_output(['bash', str(scripts/'run_demo.sh')], env=env, text=True)
            return dict(line.split('=', 1) for line in output.splitlines() if '=' in line)

    def test_closed_default(self):
        env = self.run_wrapper()
        self.assertEqual(env['MOTION_ENABLED'], 'false')
        self.assertEqual(env['WITH_DEMO_MOTION'], 'true')
        self.assertEqual(env['AUTO_LOCK_SINGLE'], 'false')
        self.assertEqual(env['OWNER_LOST_TIMEOUT_S'], '20.0')
        self.assertEqual(env['SOT_ENABLED'], 'true')
        self.assertEqual(env['REID_REACQUIRE_ENABLED'], 'true')
        self.assertEqual(env['FOLLOW_AUTO_ARM'], 'false')
        self.assertEqual(env['FOLLOW_TARGET_AUTO_RECOVER'], 'false')
        self.assertEqual(env['FOLLOW_PAUSE_ON_FALL'], 'true')
        self.assertEqual(env['FOLLOW_TARGET_GRACE_S'], '0.6')
        self.assertEqual(env['FOLLOW_ACKERMANN'], 'true')
        self.assertEqual(env['FOLLOW_MIN_TURN_RADIUS_M'], '0.4')
        self.assertTrue(env['POSE_CONFIG'].endswith('pose_fixed_27cm_demo.yaml'))
        self.assertEqual(env['FOLLOW_TARGET_DISTANCE_M'], '1.3')
        self.assertEqual(env['FOLLOW_MAX_LINEAR_MPS'], '0.35')

    def test_explicit_motion_does_not_auto_arm(self):
        env = self.run_wrapper(MOTION_ENABLED='true', FOLLOW_AUTO_ARM='true', FOLLOW_TARGET_AUTO_RECOVER='true', REID_REACQUIRE_ENABLED='false', AUTO_LOCK_SINGLE='true', SOT_ENABLED='false', OWNER_LOST_TIMEOUT_S='5.0')
        self.assertEqual(env['MOTION_ENABLED'], 'true')
        self.assertEqual(env['AUTO_LOCK_SINGLE'], 'false')
        self.assertEqual(env['OWNER_LOST_TIMEOUT_S'], '20.0')
        self.assertEqual(env['SOT_ENABLED'], 'true')
        self.assertEqual(env['REID_REACQUIRE_ENABLED'], 'true')
        self.assertEqual(env['FOLLOW_AUTO_ARM'], 'false')
        self.assertEqual(env['FOLLOW_TARGET_AUTO_RECOVER'], 'true')

    def run_onboard_prefix(self, config_name, **overrides):
        # Test only the pre-device configuration. The real lock is a Linux utility.
        prefix = (ROOT/'scripts/run_robot_onboard.sh').read_text().split('for device in ')[0]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scripts = root/'scripts'
            scripts.mkdir()
            script = scripts/'run_robot_onboard.sh'
            script.write_text(prefix + '\nprintf "%s" "$' + config_name + '"')
            flock = root/'flock'
            flock.write_text('#!/bin/sh\nexit 0\n')
            flock.chmod(0o700)
            env = dict(os.environ, PATH=str(root)+os.pathsep+os.environ['PATH'],
                       ROBOT_MODE='follow', GEMINI_SERIAL='test', MODEL_PATH='/test',
                       YOLO_PYTHON='/test', POSE_CONFIG='/test')
            env.pop(config_name, None)
            env.update(overrides)
            return subprocess.check_output(['bash', str(script)], env=env, text=True)

    def test_onboard_preserves_reacquire_override(self):
        for value in ('false', 'true'):
            self.assertEqual(self.run_onboard_prefix('REID_REACQUIRE_ENABLED', REID_REACQUIRE_ENABLED=value), value)

    def test_onboard_owner_timeout_default_and_override(self):
        self.assertEqual(self.run_onboard_prefix('OWNER_LOST_TIMEOUT_S'), '5.0')
        self.assertEqual(self.run_onboard_prefix('OWNER_LOST_TIMEOUT_S', OWNER_LOST_TIMEOUT_S='20.0'), '20.0')

    def test_demo_guard_profiles_keep_limits_and_motion_lock(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scripts = root/'scripts'
            scripts.mkdir()
            launcher = scripts/'run_demo_guard.sh'
            shutil.copy(ROOT/'scripts/run_demo_guard.sh', launcher)
            (scripts/'demo_runtime_env.sh').write_text(
                'MOTION_ENABLED=false\nVOICE_ESTOP_ENABLED=false\nNAV_SAFETY_CONFIG=/test/safety.yaml\n'
                'DEMO_GAMEPAD_HIGH_GEAR=true\n')
            ros2 = root/'ros2'
            ros2.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
            ros2.chmod(0o700)
            env = dict(os.environ, PATH=str(root)+os.pathsep+os.environ['PATH'])
            invalid = subprocess.run(['bash', str(launcher), 'invalid'], env=env, capture_output=True)
            self.assertEqual(invalid.returncode, 2)
            camera = subprocess.check_output(['bash', str(launcher), 'camera'], env=env, text=True).splitlines()
            self.assertEqual(camera[:3], ['launch', 'motion_guard', 'follow.launch.py'])
            self.assertIn('motion_enabled:=false', camera)
            for profile in ('camera', 'lidar', 'mapping'):
                for value, expected in ((None, 'true'), ('true', 'true'), ('false', 'false')):
                    extra = {} if value is None else {'DEMO_AUTO_RESUME': value}
                    args = subprocess.check_output(['bash', str(launcher), profile], env=dict(env, NAV_SHARE='/test', **extra),
                                                   text=True).splitlines()
                    self.assertIn('auto_resume:='+expected, args)
            self.assertEqual(subprocess.run(['bash', str(launcher), 'camera'], env=dict(env, DEMO_AUTO_RESUME='yes'),
                                            capture_output=True).returncode, 2)
            self.assertIn('target_auto_recover:=false', camera)
            self.assertIn('external_max_linear_mps:=0.50', camera)
            self.assertIn('external_max_reverse_mps:=0.30', camera)
            lidar = subprocess.check_output(['bash', str(launcher), 'lidar'], env=env, text=True).splitlines()
            self.assertEqual(lidar[:3], ['launch', 'navigation_bringup', 'navigation_guard.launch.py'])
            self.assertIn('motion_enabled:=false', lidar)
            self.assertIn('safety_config:=/test/safety.yaml', lidar)
            self.assertIn('mapping_high_gear:=false', lidar)
            self.assertIn('mapping_zero_handoff:=true', lidar)
            off = subprocess.check_output(['bash', str(launcher), 'lidar'], env=dict(env, NAV_ZERO_HANDOFF='false'),
                                          text=True).splitlines()
            self.assertIn('mapping_zero_handoff:=false', off)
            bad = subprocess.run(['bash', str(launcher), 'lidar'], env=dict(env, NAV_ZERO_HANDOFF='yes'),
                                 capture_output=True)
            self.assertEqual(bad.returncode, 2)
            self.assertIn('manual_override:=true', lidar)
            self.assertIn('path_clearance:=false', lidar)
            for value, code in (('true', 0), ('yes', 2)):
                opted = subprocess.run(['bash', str(launcher), 'lidar'], env=dict(env, NAV_PATH_CLEARANCE=value),
                                       capture_output=True, text=True)
                self.assertEqual(opted.returncode, code)
                self.assertEqual('path_clearance:=true' in opted.stdout, code == 0)
            self.assertFalse(any(arg.startswith('manual_override') for arg in camera))
            off = subprocess.check_output(['bash', str(launcher), 'lidar'], env=dict(env, NAV_MANUAL_OVERRIDE='false'),
                                          text=True).splitlines()
            self.assertIn('manual_override:=false', off)
            bad = subprocess.run(['bash', str(launcher), 'lidar'], env=dict(env, NAV_MANUAL_OVERRIDE='yes'),
                                 capture_output=True)
            self.assertEqual(bad.returncode, 2)
            mapping = subprocess.check_output(['bash', str(launcher), 'mapping'], env=env, text=True).splitlines()
            self.assertIn('manual_override:=true', mapping)
            self.assertIn('mapping_high_gear:=true', mapping)
            self.assertIn('mapping_zero_handoff:=true', mapping)
            self.assertIn('motion_enabled:=false', mapping)

    def test_demo_foxglove_is_optional_and_switchable(self):
        text = (ROOT/'scripts/run_demo_runtime.sh').read_text()
        start = text.index('run_foxglove.sh')
        block = text[text.rindex('if [[ "$DEMO_FOXGLOVE" == true ]]', 0, start):text.index('fi', start)]
        # Started only when enabled, tracked as optional: its exit never stops voice/chassis/guard.
        self.assertIn('OPTIONAL+=("$!")', block)
        self.assertNotIn('PIDS+=', block)
        self.assertIn('DEMO_FOXGLOVE="${DEMO_FOXGLOVE:-true}"', text)
        self.assertIn("DEMO_FOXGLOVE must be true/false", text)


if __name__ == '__main__':
    unittest.main()
