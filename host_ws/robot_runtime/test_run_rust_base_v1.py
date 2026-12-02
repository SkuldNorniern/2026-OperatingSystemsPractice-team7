import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from run_rust_base_v1 import configure_camera_jpeg, live_ros_environment, save_desktop_recorder_log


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


class RecorderLogTests(unittest.TestCase):
    def test_latest_recorder_log_is_copied_to_the_configured_desktop(self):
        with TemporaryDirectory() as folder:
            home = Path(folder)
            desktop = home / '바탕화면'
            desktop.mkdir()
            destination = desktop / 'recorder.log'
            destination.write_text('previous run')
            source = home / 'recorder.log'
            source.write_text('MCAP error')
            with (patch('run_rust_base_v1.Path.home', return_value=home),
                  patch('run_rust_base_v1.subprocess.run', return_value=SimpleNamespace(stdout=f'{desktop}\n')),
                  patch('builtins.print')):
                save_desktop_recorder_log(source)
            self.assertEqual(destination.read_text(), 'MCAP error')
            self.assertEqual(source.read_text(), 'MCAP error')
            self.assertEqual(list(desktop.iterdir()), [destination])
