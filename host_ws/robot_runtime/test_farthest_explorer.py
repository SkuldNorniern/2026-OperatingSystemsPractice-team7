import math
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from farthest_explorer import (FarthestExplorer, GOTO_FARTHEST_FREE, INIT_SPIN, LOCAL_SPIN_SCAN,
                               farthest_free_goal, marker_approach_goal)
from mission import Grid
from nav2_motion import Nav2GoalError


def grid():
    result = Grid()
    result.res, result.origin = .1, (0., 0.)
    result.n, result.size = 100, (100, 100)
    result.clearance = .189
    result.log = np.zeros((100, 100), dtype=np.float32)
    result.log[4:64, 4:54] = -4
    result.log[4:94, 64:94] = -4  # A distant free island separated by unknown cells.
    return result


def explorer():
    mission = FarthestExplorer.__new__(FarthestExplorer)
    mission.lock, mission.state_lock = threading.Lock(), threading.RLock()
    mission.event, mission.command, mission.show_markers = Mock(), Mock(), Mock()
    mission.transport = Mock()
    mission.cfg = {'marker_standoff': .8}
    mission.grid = grid()
    mission.frame, mission.status, mission.running = 'map', 'running', True
    mission.expected_targets = 3
    mission.markers, mission.candidates, mission.streaks = {}, {}, {}
    mission.retry_marker_after, mission.visited = {}, set()
    mission.last_image = -math.inf
    mission.face_since = mission.marker_key = mission.goal = mission.spin_pose = None
    mission.initial_scan_done = False
    mission.state = INIT_SPIN
    mission.face_streak, mission.blacklist, mission.scan_sites = [], [], []
    mission.next_plan, mission.waiting_for_goal = 0., None
    mission.pose = (1., 2., 0.)
    return mission


def marker(marker_id):
    return {'id': marker_id, 'x': 1.8, 'y': 2., 'normal_x': -1., 'normal_y': 0., 'size_m': .1}


class FarthestExplorerTests(unittest.TestCase):
    def test_max_min_ignores_disconnected_space_and_moves_away_from_blacklist(self):
        map_grid = grid()
        start, sites = (1., 1.), [(1., 1.), (1., 5.5)]
        first = farthest_free_goal(map_grid, start, sites, [])
        self.assertGreater(first[0], 4.8)
        self.assertLess(first[0], 5.4)
        self.assertTrue(2.9 < first[1] < 3.6)
        second = farthest_free_goal(map_grid, start, sites, [first])
        self.assertGreaterEqual(math.dist(first, second), .50 - 1e-9)

    def test_marker_goal_is_in_front_and_connected(self):
        map_grid = grid()
        target = marker_approach_goal(map_grid, (3., 2.), marker(8), .8)
        self.assertEqual(target, (1., 2.))
        hidden = dict(marker(8), x=8.)
        self.assertIsNone(marker_approach_goal(map_grid, (3., 2.), hidden, .8))

    def test_each_full_rotation_records_one_site_and_enables_navigation(self):
        mission = explorer()
        mission.transport.turn.return_value = False
        for state in (INIT_SPIN, LOCAL_SPIN_SCAN):
            mission.state = state
            for i in range(5):
                yaw = (i * math.pi / 2 + math.pi) % math.tau - math.pi
                mission.scan_site((1., 2., yaw), float(i))
            self.assertEqual(mission.state, GOTO_FARTHEST_FREE)
        self.assertEqual(mission.scan_sites, [(1., 2.), (1., 2.)])

    def test_aborted_goal_is_blacklisted_and_another_is_sent(self):
        mission = explorer()
        mission.scan_sites = [mission.pose[:2]]
        mission.transport.navigate.side_effect = [Nav2GoalError('blocked'), False]
        mission.advance_goal(mission.pose, 10.)
        rejected, = mission.blacklist
        self.assertIsNone(mission.goal)
        mission.advance_goal(mission.pose, 11.)
        self.assertGreaterEqual(math.dist(rejected, mission.goal), .50 - 1e-9)
        self.assertEqual(mission.transport.navigate.call_count, 2)

    def test_callback_checks_consecutive_frames_then_stops_on_third_front_confirmation(self):
        mission = explorer()
        mission.state = GOTO_FARTHEST_FREE
        mission.initial_scan_done = True
        mission.marker_measurements = Mock()
        time_index = 0

        def frame(marker_id=None):
            nonlocal time_index
            time_index += 1
            message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
                sec=time_index // 10, nsec=(time_index % 10) * 100_000_000)))
            mission.marker_measurements.return_value = [] if marker_id is None else [
                (str(marker_id), marker(marker_id), None)]
            mission.image_cb(message)

        for marker_id in (8, 19, 29):
            frame(marker_id)
            frame(marker_id)
            frame()
            frame(marker_id)
            self.assertNotIn(str(marker_id), mission.candidates)
            frame(marker_id)
            frame(marker_id)
            self.assertIn(str(marker_id), mission.candidates)
            mission.begin_marker_approach(mission.pose, float(time_index))
            mission.turn_to_marker(mission.pose, float(time_index))
            frame(marker_id)
            frame(marker_id)
            self.assertNotIn(str(marker_id), mission.visited)
            mission.command.reset_mock()
            frame(marker_id)
            mission.command.assert_called_once_with()

        self.assertEqual((mission.state, mission.status, mission.running), ('DONE', 'completed', False))
        mission.event.assert_called_with('mission_finished', frame='map',
                                         markers=[{'id': k, 'x': 1.8, 'y': 2.} for k in (8, 19, 29)])


if __name__ == '__main__':
    unittest.main()
