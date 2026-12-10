"""The Jetson sync plan leaves Git-ignored files local; no ROS, SSH or rsync run is needed."""
import importlib.util
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('sync_to_jetson', ROOT/'scripts/sync_to_jetson.py')
sync = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sync)

AIUI = 'ros2_ws/src/wheeltec_mic_aiui/AIUI/cfg/aiui.cfg'


def git(root, *args):
    subprocess.run(['git', '-C', str(root), *args], check=True, capture_output=True)


class SyncPlanTest(unittest.TestCase):
    def test_ignored_files_are_not_planned(self):
        with tempfile.TemporaryDirectory(prefix='roscar-sync-') as folder:
            root = Path(folder)
            git(root, 'init', '-q')
            shutil.copyfile(ROOT/'.gitignore', root/'.gitignore')  # the project's real ignore rules
            tracked = ['README.md', 'scripts/tool.py', 'ros2_ws/src/pkg/pkg/node.py',
                       'ros2_ws/src/wheeltec_mic_aiui/AIUI/cfg/other.cfg', 'data/catalog/example.json']
            untracked = ['tests/test_new.py']
            ignored = [AIUI, 'tests/.pytest_cache/v/cache/nodeids',
                       'ros2_ws/src/pkg/.pytest_cache/README.md', 'ros2_ws/src/pkg/pkg/__pycache__/node.pyc',
                       'ros2_ws/src/pkg/notes.secret', 'deploy/local.env', 'models/weights/x.pt']
            for name in tracked + untracked + ignored + ['scripts/gone.py']:
                (root/name).parent.mkdir(parents=True, exist_ok=True)
                (root/name).write_text('placeholder\n')
            (root/'ros2_ws/src/pkg/.gitignore').write_text('*.secret\n')  # nested rules count too
            git(root, 'add', *tracked[:-1], 'scripts/gone.py', 'ros2_ws/src/pkg/.gitignore')
            git(root, 'add', '-f', 'data/catalog/example.json')  # tracked under an ignored folder
            (root/'scripts/gone.py').unlink()  # tracked but deleted locally

            plan = sync.planned_files(root, sync.PATHS + ['models/weights/x.pt'])

            for name in tracked + untracked:
                self.assertIn(name, plan)
            for name in ignored + ['scripts/gone.py']:
                self.assertNotIn(name, plan)
            self.assertFalse(any('.pytest_cache' in name or name.endswith('aiui.cfg') for name in plan))

    def test_outside_git_refuses(self):
        with tempfile.TemporaryDirectory(prefix='roscar-sync-') as folder:
            with self.assertRaises(SystemExit):
                sync.planned_files(Path(folder), ['scripts'])

    def test_real_tree_plan_has_no_ignored_file(self):
        plan = sync.planned_files(ROOT)
        self.assertIn('scripts/sync_to_jetson.py', plan)
        self.assertNotIn(AIUI, plan)
        ignored = subprocess.run(['git', '-C', str(ROOT), 'check-ignore', '--stdin'], input='\n'.join(plan),
                                 capture_output=True, text=True).stdout.split()
        tracked = set(subprocess.run(['git', '-C', str(ROOT), 'ls-files'], capture_output=True,
                                     text=True, check=True).stdout.splitlines())
        self.assertEqual([name for name in ignored if name not in tracked], [])

    def test_command_keeps_dry_run_default_and_never_deletes(self):
        preview = sync.rsync_command('/tmp/list', 'u@h', '/home/u/ROSCAR/x/')
        applied = sync.rsync_command('/tmp/list', 'u@h', '/home/u/ROSCAR/x/', apply=True)
        self.assertIn('--dry-run', preview)
        self.assertNotIn('--dry-run', applied)
        self.assertIn('--files-from=/tmp/list', applied)
        self.assertEqual(applied[-2:], ['.', 'u@h:/home/u/ROSCAR/x/'])
        for cmd in (preview, applied):
            self.assertFalse([arg for arg in cmd if arg.startswith('--del') or arg == '--remove-source-files'])


if __name__ == '__main__':
    unittest.main()
