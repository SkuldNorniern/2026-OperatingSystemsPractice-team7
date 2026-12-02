import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from run_rust_base_v1 import configure_camera_jpeg, live_ros_environment, save_desktop_logs


class LiveRosEnvironmentTests(unittest.TestCase):
    def test_live_domain_defaults_to_zero_after_a_replay(self):
        for robot_domain in ({}, {'TB4_DOMAIN': ''}):
            with (self.subTest(robot_domain=robot_domain),
                  patch.dict(os.environ, {'ROS_DOMAIN_ID': '79', **robot_domain}, clear=True),
                  patch('run_rust_base_v1.subprocess.run', return_value=SimpleNamespace(stdout=''))):
                env = live_ros_environment(Path('/checkout'))
                self.assertEqual(env['TB4_DOMAIN'], '0')
                self.assertEqual(env['ROS_DOMAIN_ID'], '0')
                self.assertEqual(env['RMW_IMPLEMENTATION'], 'rmw_fastrtps_cpp')
                self.assertEqual(os.environ['ROS_DOMAIN_ID'], '79')

    def test_explicit_robot_domain_takes_priority(self):
        with (patch.dict(os.environ, {'ROS_DOMAIN_ID': '79', 'TB4_DOMAIN': '15'}, clear=True),
              patch('run_rust_base_v1.subprocess.run', return_value=SimpleNamespace(stdout=''))):
            env = live_ros_environment(Path('/checkout'))
        self.assertEqual(env['TB4_DOMAIN'], '15')
        self.assertEqual(env['ROS_DOMAIN_ID'], '15')

    def test_camera_quality_uses_the_live_robot_ros_environment(self):
        checkout = Path('/checkout')
        processes = Mock()
        env = {'CAMERA_JPEG_QUALITY': '80', 'ROS_DOMAIN_ID': '7',
               'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}
        with patch('builtins.print'):
            configure_camera_jpeg(processes, checkout, env)
        processes.run.assert_called_once_with(
            ['timeout', '--kill-after=2s', '20s', 'ros2', 'param', 'set', '/oakd',
             'oakd.rgb.preview.image_raw.compressed.jpeg_quality', '80'],
            cwd=checkout, env=env,
        )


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
