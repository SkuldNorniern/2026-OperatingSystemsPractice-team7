import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from zipfile import ZipFile

from run_rust_base_v1 import (DEMO, REQUIRED_NODES, WORKSPACE, archive_recording, live_ros_environment,
                              prepare_live_demo, prepare_rust_base, registered_worktrees, rust_base_candidates,
                              save_desktop_logs)


class WorktreeStartupTests(unittest.TestCase):
    def test_missing_registered_checkout_uses_and_reuses_free_sibling(self):
        with TemporaryDirectory() as folder:
            root = Path(folder).resolve() / 'repo'
            root.mkdir()

            def git(*args, check=True):
                return subprocess.run(['git', *args], cwd=root, capture_output=True, text=True, check=check)

            git('init')
            for file in (DEMO, WORKSPACE / 'src/team7_bringup/launch/team7.launch.py'):
                (root / file).parent.mkdir(parents=True)
                (root / file).touch()
            git('add', '.')
            git('-c', 'user.name=Test', '-c', 'user.email=test@example.com', 'commit', '-m', 'fixture')
            revision = git('rev-parse', 'HEAD').stdout.strip()
            default = root.with_name('repo-rust_base')
            git('worktree', 'add', '--detach', str(default), revision)
            default.rename(root.with_name('moved'))
            self.assertNotEqual(git('worktree', 'add', '--detach', str(default), revision, check=False).returncode, 0)
            # The mission runs from a newer revision than the pinned upstream demo.
            git('-c', 'user.name=Test', '-c', 'user.email=test@example.com', 'commit', '--allow-empty', '-m', 'mission')
            occupied = default.with_name(default.name + '-1')
            occupied.write_text('existing file')

            def run(command, *, cwd):
                if command[0] == 'git':
                    subprocess.run(command, cwd=cwd, capture_output=True, check=True)
                else:
                    self.assertEqual(command[0], 'colcon')
                    install = cwd / 'install'
                    nodes = install / 'lib/team7_nodes'
                    nodes.mkdir(parents=True)
                    for node in REQUIRED_NODES:
                        (nodes / node).touch()
                    (install / 'setup.bash').touch()

            with (patch('run_rust_base_v1.RUST_BASE_COMMIT', revision),
                  patch('run_rust_base_v1.shutil.which', return_value='colcon')):
                for _ in range(2):
                    registered = registered_worktrees(root)
                    candidates = rust_base_candidates(root, default, None, registered)
                    actual = prepare_rust_base(root, default, candidates, SimpleNamespace(run=run), registered)
                    self.assertEqual(actual, default.with_name(default.name + '-2'))
            self.assertIn(default, registered_worktrees(root))
            self.assertEqual(occupied.read_text(), 'existing file')


class LiveRosEnvironmentTests(unittest.TestCase):
    def test_live_domain_defaults_to_seven_after_a_replay(self):
        for robot_domain in ({}, {'TB4_DOMAIN': ''}):
            with (self.subTest(robot_domain=robot_domain),
                  patch.dict(os.environ, {'ROS_DOMAIN_ID': '79', **robot_domain}, clear=True),
                  patch('run_rust_base_v1.subprocess.run', return_value=SimpleNamespace(stdout=''))):
                env = live_ros_environment(Path('/checkout'))
                self.assertEqual(env['TB4_DOMAIN'], '7')
                self.assertEqual(env['ROS_DOMAIN_ID'], '7')
                self.assertEqual(env['RMW_IMPLEMENTATION'], 'rmw_fastrtps_cpp')
                self.assertEqual(os.environ['ROS_DOMAIN_ID'], '79')

    def test_explicit_robot_domain_takes_priority(self):
        for domain in ('0', '15'):
            with (self.subTest(domain=domain),
                  patch.dict(os.environ, {'ROS_DOMAIN_ID': '79', 'TB4_DOMAIN': domain}, clear=True),
                  patch('run_rust_base_v1.subprocess.run', return_value=SimpleNamespace(stdout=''))):
                env = live_ros_environment(Path('/checkout'))
                self.assertEqual(env['TB4_DOMAIN'], domain)
                self.assertEqual(env['ROS_DOMAIN_ID'], domain)

    def test_demo_keeps_upstream_camera_setup_with_rust_detector_and_optional_recording(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            demo = root / 'run_demo.sh'
            original = (
                'HERE=upstream\n'
                'for package in team7_nodes team7_bringup turtlebot4_navigation '
                'aruco_opencv rosbag2_transport rosbag2_storage_mcap; do\n'
                '  ros2 pkg prefix "$package"\n'
                'done\n'
                'kill -0 "$RECORDER_PID" 2>/dev/null || {\n'
                "      echo 'error: recording failed; robot preparation cancelled' >&2\n"
                '      exit 1\n'
                '}\n'
                'ros2 param set /oakd oakd.rgb.preview.image_raw.compressed.jpeg_quality '
                '"${CAMERA_JPEG_QUALITY:-80}"\n'
            )
            demo.write_text(original)
            patched = prepare_live_demo(demo, root).read_text()
            self.assertIn('for package in team7_nodes team7_bringup turtlebot4_navigation; do', patched)
            self.assertIn('Warning: rosbag startup failed. See recorder.log.', patched)
            self.assertNotIn('exit 1', patched)
            self.assertEqual(original.splitlines()[-1], patched.splitlines()[-1])
            self.assertEqual(demo.read_text(), original)


class DesktopLogsTests(unittest.TestCase):
    def test_latest_logs_are_copied_to_the_configured_desktop(self):
        with TemporaryDirectory() as folder:
            home = Path(folder)
            desktop = home / '바탕화면'
            desktop.mkdir()
            destination = desktop / 'recorder.log'
            destination.write_text('previous run')
            recorder = home / 'recorder.log'
            recorder.write_text('MCAP error')
            mission = home / 'mission.log'
            mission.write_text('waiting_for_startup')
            with (patch('run_rust_base_v1.Path.home', return_value=home),
                  patch('run_rust_base_v1.subprocess.run', return_value=SimpleNamespace(stdout=f'{desktop}\n')),
                  patch('builtins.print')):
                save_desktop_logs(mission, recorder, home / 'missing.log')
            self.assertEqual(destination.read_text(), 'MCAP error')
            self.assertEqual(recorder.read_text(), 'MCAP error')
            self.assertEqual((desktop / 'mission.log').read_text(), 'waiting_for_startup')
            self.assertEqual(sorted(path.name for path in desktop.iterdir()), ['mission.log', 'recorder.log'])

    def test_rosbag_zip_contains_finalized_bag_and_logs_in_their_original_folders(self):
        with TemporaryDirectory() as folder:
            home = Path(folder)
            run = home / '20261202-202731-rust-base-v1'
            stack = run / 'rust_base'
            bag = stack / 'rosbag_finalized'
            bag.mkdir(parents=True)
            expected = {
                'rust_base/rosbag_finalized/metadata.yaml': 'rosbag2_bagfile_information:',
                'rust_base/rosbag_finalized/recording_0.mcap': 'segment 0',
                'rust_base/rosbag_finalized/recording_1.mcap': 'segment 1',
                'mission.log': 'mission output',
                'rust_base/recorder.log': 'recorder output',
            }
            for name, content in expected.items():
                (run / name).write_text(content)
            incomplete = stack / 'rosbag_unfinished'
            incomplete.mkdir()
            (incomplete / 'recording_0.mcap').write_text('incomplete recording')
            desktop = home / '바탕화면'
            with (patch('run_rust_base_v1.desktop_directory', return_value=desktop),
                  patch('builtins.print')):
                archive_recording(run, stack)
            destination = desktop / f'{run.name}-rosbag.zip'
            with ZipFile(destination) as archive:
                self.assertIsNone(archive.testzip())
                self.assertEqual(set(archive.namelist()), set(expected))
                for name, content in expected.items():
                    self.assertEqual(archive.read(name).decode(), content)
                    self.assertEqual((run / name).read_text(), content)
            self.assertEqual(list(desktop.iterdir()), [destination])
