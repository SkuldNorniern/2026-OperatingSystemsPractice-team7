"""Verify that an in-flight Nav2 goal cannot overlap the next V1 action."""
from concurrent.futures import Future
import math
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from nav2_motion import Nav2GoalError, Nav2Motion, RustBaseMotion


class GoalHandle:
    accepted = True

    def __init__(self):
        self.result = Future()
        self.cancel_count = 0

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_count += 1


class Client:
    def __init__(self):
        self.requests = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, command):
        acceptance = Future()
        self.requests.append((command, acceptance))
        return acceptance

    def accept(self):
        handle = GoalHandle()
        self.requests[-1][1].set_result(handle)
        return handle


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.motion = Nav2Motion.__new__(Nav2Motion)
        self.motion.node = Mock()
        self.motion.lock = threading.RLock()
        self.motion.succeeded = 4
        self.motion._reset()
        self.nav, self.spin = Client(), Client()

    def test_cancel_pending_navigation_before_spin(self):
        motion = self.motion
        self.assertFalse(motion._request('waypoint', self.nav, 'go', 30))
        motion.cancel()
        self.assertFalse(motion._request('scan', self.spin, 'full turn', 30))
        self.assertEqual(self.spin.requests, [])
        handle = self.nav.accept()
        motion.cancel()
        self.assertEqual(handle.cancel_count, 1)
        self.assertFalse(motion._request('scan', self.spin, 'full turn', 30))
        self.assertEqual(self.spin.requests, [])
        self.assertEqual(handle.cancel_count, 1)
        handle.result.set_result(SimpleNamespace(status=5))
        motion.cancel()
        self.assertFalse(motion._request('scan', self.spin, 'full turn', 30))
        self.assertEqual(len(self.spin.requests), 1)

    def test_action_success_is_only_reported_after_result(self):
        self.assertFalse(self.motion._request('scan', self.spin, 'full turn', 30))
        handle = self.spin.accept()
        self.assertFalse(self.motion._request('scan', self.spin, 'full turn', 30))
        handle.result.set_result(SimpleNamespace(status=4))
        self.assertTrue(self.motion._request('scan', self.spin, 'full turn', 30))
        self.assertEqual(len(self.spin.requests), 1)

    def start_wall_extension(self):
        self.motion.navigation = self.nav
        self.motion.waypoint_tree = 'navigate_forward_xy.xml'
        self.motion.pose_goal = Mock(side_effect=lambda *_: SimpleNamespace())
        current, goal, pose = (1., 0.), (2., 0.), (.5, 0., 0.)
        self.motion.navigate(current, pose)
        first = self.nav.accept()
        self.motion.navigate(current, pose)
        self.assertTrue(self.motion.extend_waypoint(current, goal, pose))
        self.assertEqual([cmd.behavior_tree for cmd, _ in self.nav.requests],
                         ['navigate_forward_xy.xml'] * 2)
        self.assertEqual(first.cancel_count, 0)
        return first, goal, pose

    def test_wall_extension_uses_only_the_new_arrival(self):
        first, goal, pose = self.start_wall_extension()
        second = self.nav.accept()
        first.result.set_result(SimpleNamespace(status=6))
        self.assertFalse(self.motion.navigate(goal, pose))
        second.result.set_result(SimpleNamespace(status=4))
        self.assertTrue(self.motion.navigate(goal, pose))

    def test_rejected_extension_stops_original_before_retry(self):
        first, goal, pose = self.start_wall_extension()
        self.nav.requests[-1][1].set_result(SimpleNamespace(accepted=False))
        self.assertFalse(self.motion.navigate(goal, pose))
        self.assertEqual(first.cancel_count, 1)
        first.result.set_result(SimpleNamespace(status=5))
        with self.assertRaisesRegex(Nav2GoalError, 'rejected'):
            self.motion.navigate(goal, pose)

    def test_pause_during_extension_cancels_both_before_a_spin(self):
        first, _, _ = self.start_wall_extension()
        self.motion.cancel()
        second = self.nav.accept()
        self.motion.cancel()
        self.assertEqual((first.cancel_count, second.cancel_count), (1, 1))
        second.result.set_result(SimpleNamespace(status=5))
        self.motion._request('scan', self.spin, 'turn', 30)
        self.assertEqual(self.spin.requests, [])
        first.result.set_result(SimpleNamespace(status=5))
        self.motion.cancel()
        self.motion._request('scan', self.spin, 'turn', 30)
        self.assertEqual(len(self.spin.requests), 1)

    def test_rejection_is_not_reported_as_arrival(self):
        self.motion._request('waypoint', self.nav, 'go', 30)
        self.nav.requests[-1][1].set_result(SimpleNamespace(accepted=False))
        with self.assertRaisesRegex(Nav2GoalError, 'rejected'):
            self.motion._request('waypoint', self.nav, 'go', 30)

    def test_timeout_cancels_a_late_acceptance_before_retrying(self):
        motion = self.motion
        self.assertFalse(motion._request('scan', self.spin, 'turn', 30))
        with patch('nav2_motion.time.monotonic', return_value=motion.started + 31):
            with self.assertRaisesRegex(Nav2GoalError, 'timed out'):
                motion._request('scan', self.spin, 'turn', 30)
            handle = self.spin.accept()
            self.assertFalse(motion._request('scan', self.spin, 'retry', 30))
            self.assertFalse(motion._request('scan', self.spin, 'retry', 30))
            self.assertEqual(handle.cancel_count, 1)
            self.assertEqual(len(self.spin.requests), 1)

            handle.result.set_result(SimpleNamespace(status=5))
            self.assertFalse(motion._request('scan', self.spin, 'retry', 30))
            self.assertEqual(self.spin.requests[-1][0], 'retry')
            self.assertEqual(len(self.spin.requests), 2)

    def test_rust_scan_sends_a_quarter_turn_at_the_current_position(self):
        motion = RustBaseMotion.__new__(RustBaseMotion)
        motion._request = Mock(return_value=False)
        motion.pose_goal = Mock()
        motion.navigation = self.nav
        self.assertFalse(motion.turn(math.tau, 'scan', (2., 3., .25)))
        motion.pose_goal.assert_called_once_with((2., 3.), .25 + math.pi / 2)
        motion._request.assert_called_once_with(('spin', 'scan'), self.nav, motion.pose_goal.return_value, 65)

    def test_rust_navigation_waypoint_does_not_require_a_final_turn(self):
        motion = RustBaseMotion.__new__(RustBaseMotion)
        waypoint, turn = SimpleNamespace(behavior_tree=''), SimpleNamespace(behavior_tree='')
        motion.pose_goal = Mock(side_effect=[waypoint, turn])
        motion._request = Mock(return_value=False)
        motion.navigation = self.nav
        pose = (2., 3., .25)
        motion.navigate((3., 3.), pose)
        motion.turn(.5, 'face_marker', pose)
        self.assertEqual(waypoint.behavior_tree, 'xy_only')
        self.assertEqual(turn.behavior_tree, '')
        motion.pose_goal.assert_called_with(pose[:2], .75)
