import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from mission import Grid, Mission
from wall_survey import WallStep, WallSurvey, visible_walls


def edges(vertices):
    points = np.array(vertices)
    return np.stack((points[:-1], points[1:]), axis=1)


def chair_legs(start, end):
    walls = []
    for i, x in enumerate(np.arange(start, end, .62)):
        y = (.16 if i % 3 == 1 else -.13) + .06 * math.sin(i)
        for dx, dy in ((0, 0), (.3, .04), (0, -.36), (.3, -.36)):
            a, b = x + dx, y + dy
            walls.extend(edges([(a-.025, b-.025), (a+.025, b-.025), (a+.025, b+.025),
                                (a-.025, b+.025), (a-.025, b-.025)]))
    return np.array(walls)


def table_legs():
    legs = []
    for center in (-1.65, 0., 1.65):
        for x in (center - .62, center + .62):
            for y in (0., -.70):
                d = .035
                legs.extend(edges([(x-d, y-d), (x+d, y-d), (x+d, y+d),
                                   (x-d, y+d), (x-d, y-d)]))
    return np.array(legs)


def synthetic_scan(segments, pose):
    def cross(a, b):
        return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]

    angle_step = math.tau / 360
    angles = pose[2] - math.pi + angle_step * np.arange(360)
    rays = np.column_stack((np.cos(angles), np.sin(angles)))[:, None, :]
    starts, ends = segments.transpose(1, 0, 2)
    edges = (ends - starts)[None, :, :]
    delta = (starts - pose[:2])[None, :, :]
    denominator = cross(rays, edges)
    with np.errstate(divide='ignore', invalid='ignore'):
        ranges = cross(delta, edges) / denominator
        position = cross(delta, rays) / denominator
    hit = (abs(denominator) > 1e-8) & (ranges > .1) & (position >= 0) & (position <= 1)
    distances = np.minimum(np.min(np.where(hit, ranges, np.inf), axis=1), 8.)
    return SimpleNamespace(angle_min=-math.pi, angle_step=angle_step, range_min=.1,
                           range_max=8., ranges=distances)


def trace(segments, count, pose=(-1., 1.2, 0.)):
    survey = WallSurvey(.8)
    for _ in range(count):
        step = survey.step(synthetic_scan(segments, pose), pose)
        if step is None:
            break
        x, y = step.target
        pose = (x, y, math.atan2(y-pose[1], x-pose[0]))
        survey.reached(step)
        yield step
        if survey.complete:
            break


class WallSurveyTests(unittest.TestCase):
    def test_follows_chair_legs_continuing_an_established_side(self):
        scene = np.concatenate((edges([(-12, 0), (-3, 0)]), chair_legs(-2.7, 12)))
        route = list(trace(scene, 10, (-4., 1.2, 0.)))
        self.assertEqual(len(route), 10)
        self.assertTrue(all(step.direct and step.corner is None for step in route[2:]))
        self.assertGreater(route[-1].target[0], 8.0)
        self.assertTrue(all(step.target[1] > .65 for step in route))

    def test_waits_for_wall_evidence_and_then_ignores_nearer_tables(self):
        pose = (0., 1.8, 0.)
        survey = WallSurvey(.8)
        tables = table_legs()
        scan = synthetic_scan(tables, pose)
        self.assertTrue(any(wall.inferred for wall in visible_walls(scan, pose)))
        self.assertIsNone(survey.step(scan, pose))
        self.assertIsNone(survey.wall)

        scene = np.concatenate((tables, edges([(-6., -3.), (6., -3.)])))
        step = survey.step(synthetic_scan(scene, pose), pose)
        np.testing.assert_allclose(step.target, (0., -2.2), atol=.10)

    def test_grazing_returns_from_a_row_do_not_seed_the_perimeter(self):
        self.assertEqual(list(trace(chair_legs(-7.5, 7.5), 1)), [])

    def test_perpendicular_tables_near_the_middle_of_a_wall_do_not_form_a_corner(self):
        tables = table_legs() @ np.array([[0, 1], [-1, 0]]) + [1., 2.68]
        scene = np.concatenate((edges([(-12., 0.), (12., 0.)]), tables))
        route = list(trace(scene, 8, (-2., 1.2, 0.)))
        self.assertGreater(route[-1].target[0], 8.)
        self.assertTrue(all(step.corner is None for step in route))
        np.testing.assert_allclose([step.target[1] for step in route], .8, atol=.10)

    def test_completes_the_lap_with_a_mix_of_chairs_and_solid_walls(self):
        room = np.concatenate((chair_legs(-7.5, 7.5), edges([(8, 0), (8, 8), (-8, 8), (-8, 0)])))
        route = list(trace(room, 40))
        corners = [step.corner for step in route if step.corner is not None]
        np.testing.assert_allclose(corners, [(8, 0), (8, 8), (-8, 8), (-8, 0)], atol=.35)
        self.assertTrue(route[-1].closing)
        self.assertEqual(route[-1].target, route[0].target)

    def test_isolated_obstacles_do_not_become_a_wall(self):
        clutter = np.array([[[-.1, 0], [.1, 0]], [[-.05, .2], [.1, .2]], [[2, -2.2], [2.2, -2.2]]])
        self.assertEqual(list(trace(clutter, 1)), [])

    def test_late_inside_corner_turns_onto_next_wall_after_passing_offset_waypoint(self):
        approach = (0., .8, 0.)
        incoming = edges([(-6, 0), (4, 0)])
        corner = edges([(-6, 0), (4, 0), (4, 6)])
        for x in (3.62, 3.70):
            with self.subTest(x=x):
                survey = WallSurvey(.8)
                survey.reached(survey.step(synthetic_scan(incoming, approach), approach))
                pose = (x, .8, 0.)
                turn = survey.step(synthetic_scan(corner, pose), pose)
                self.assertIsNotNone(turn)
                np.testing.assert_allclose(turn.corner, (4., 0.), atol=.03)
                np.testing.assert_allclose(turn.target, (3.2, 1.6), atol=.03)
                self.assertTrue(turn.direct)
                survey.reached(turn)
                pose = (*turn.target, math.pi / 2)
                forward = survey.step(synthetic_scan(corner, pose), pose)
                self.assertGreater(forward.target[1], pose[1] + 1.)
                self.assertAlmostEqual(forward.target[0], 3.2, places=2)

    def test_joins_shallow_setback_with_missing_connecting_face(self):
        incoming = edges([(-4., 0.), (3., 0.)])
        outgoing = edges([(3.25, -.62), (9., -.62)])
        survey = WallSurvey(.8)
        start = (1., .8, 0.)
        survey.reached(survey.step(synthetic_scan(incoming, start), start))
        pose = (2.9, .8, 0.)
        with_gap = np.concatenate((incoming, outgoing))
        step = survey.step(synthetic_scan(with_gap, pose), pose)
        self.assertTrue(step.direct)
        self.assertTrue(step.inspect_rear)
        self.assertIsNotNone(step.next_wall)
        np.testing.assert_allclose(step.target, (4.5, .18), atol=.03)
        survey.reached(step)
        self.assertEqual(survey.corners, [])
        pose = (*step.target, 0.)
        forward = survey.step(synthetic_scan(outgoing, pose), pose)
        np.testing.assert_allclose(forward.target, (6.1, .18), atol=.03)

    def test_offset_faces_generate_goals_when_connector_is_missing(self):
        incoming = edges([(-4., 0.), (3., 0.)])
        for depth in (-1.3, .6):
            with self.subTest(depth=depth):
                outgoing = edges([(3.25, depth), (9., depth)])
                scene = np.concatenate((incoming, outgoing))
                survey = WallSurvey(.8)
                start = (1., .8, 0.)
                survey.reached(survey.step(synthetic_scan(incoming, start), start))
                pose = (2.9, .8, 0.)
                step = survey.step(synthetic_scan(scene, pose), pose)
                if step.next_wall is None:
                    expected = (2.9, 1.4) if depth > 0 else (3.8, .8)
                    np.testing.assert_allclose(step.target, expected, atol=.04)
                    self.assertIsNone(step.next_wall)
                    survey.reached(step)
                    pose = (*step.target, 0.)
                    step = survey.step(synthetic_scan(scene, pose), pose)
                self.assertIsNotNone(step.next_wall)
                np.testing.assert_allclose(step.target, (pose[0] + 1.6, depth + .8), atol=.04)
                survey.reached(step)
                pose = (*step.target, 0.)
                forward = survey.step(synthetic_scan(outgoing, pose), pose)
                self.assertGreater(forward.target[0], 5.9)

    def test_side_view_stays_bounded_at_the_lost_endpoint(self):
        survey = WallSurvey(.8)
        pose = (2.9, .8, 0.)
        wall = edges([(-4., 0.), (3., 0.)])
        survey.reached(survey.step(synthetic_scan(wall, pose), pose))
        view = survey.side_view_step(pose)
        np.testing.assert_allclose(view.target, (2.9, 1.45), atol=.04)
        self.assertTrue(view.direct)
        self.assertIsNone(survey.side_view_step((*view.target, 0.)))

    def test_offset_wall_across_a_wide_gap_is_not_a_setback(self):
        incoming = edges([(-4., 0.), (3., 0.)])
        distant = edges([(5., -.62), (9., -.62)])
        survey = WallSurvey(.8)
        pose = (2.9, .8, 0.)
        survey.reached(survey.step(synthetic_scan(incoming, pose), pose))
        self.assertIsNone(survey.step(synthetic_scan(np.concatenate((incoming, distant)), pose), pose))

    def test_extends_a_running_waypoint_only_on_a_clear_straight(self):
        mission = Mission.__new__(Mission)
        mission.grid = Grid()
        mission.grid.log[:] = -4
        mission.wall_survey = WallSurvey(.8)
        wall = edges([(-4., 0.), (8., 0.)])
        start = (0., .8, 0.)
        scan = synthetic_scan(wall, start)
        mission.wall_survey.reached(mission.wall_survey.step(scan, start))
        mission.wall_step = mission.wall_survey.step(scan, start)
        mission.goal = original = mission.wall_step.target
        mission.next_wall_plan = 0.
        mission.transport, mission.event = Mock(), Mock()
        pose = (1., .8, 0.)
        scan = synthetic_scan(wall, pose)
        x, y = mission.grid.cell(2., .8)
        mission.grid.log[y, x] = 4
        mission.extend_straight_wall(scan, pose, 1.)
        mission.transport.extend_wall_goal.assert_not_called()
        mission.grid.log[y, x] = -4
        mission.extend_straight_wall(scan, pose, 2.)
        mission.transport.extend_wall_goal.assert_called_once_with(original, mission.goal, pose)
        np.testing.assert_allclose(mission.goal, (2.6, .8), atol=.03)
        self.assertTrue(mission.wall_direct)

    def test_rounds_a_protrusion_and_finishes_only_on_the_return_to_home(self):
        self.assert_full_wall_lap([(-8, 0), (3, 0), (3, 2), (6, 2), (6, 0),
                                   (12, 0), (12, 8), (-8, 8), (-8, 0)])

    def test_reacquires_the_setback_wall_when_there_is_no_straight_continuation(self):
        self.assert_full_wall_lap([(-8, 0), (3, 0), (3, -1.5), (16, -1.5),
                                   (16, 8), (-8, 8), (-8, 0)])

    def assert_full_wall_lap(self, vertices):
        room = edges(vertices)
        mission = Mission.__new__(Mission)
        mission.grid = Grid()
        mission.grid.log[:] = -4
        for start, end in room:
            for x, y in np.linspace(start, end, 500):
                col, row = mission.grid.cell(x, y)
                mission.grid.log[row, col] = 4
        mission.wall_survey = WallSurvey(.8)
        mission.goal = mission.wall_step = mission.wall_wait_since = mission.wall_rescan_position = None
        mission.next_wall_plan = mission.wait_print = 0.
        mission.wall_rescan_active = False
        mission.nav2 = True
        mission.command, mission.event, mission.finish_perimeter = Mock(), Mock(), Mock()
        pose = (-1., 1.2, 0.)

        goals = []

        def navigate(goal, current, **kwargs):
            nonlocal pose
            goals.append(goal)
            self.assertEqual(mission.grid.observed_wall_goal(current[:2], goal), goal)
            pose = (*goal, math.atan2(goal[1] - current[1], goal[0] - current[0]))
            mission.pose = pose
            return True

        def turn(angle, purpose):
            nonlocal pose
            if purpose == 'scan':
                return False
            self.assertEqual(purpose, 'wall_map_refresh')
            pose = (*pose[:2], pose[2] + angle)
            return True

        mission.transport = Mock()
        mission.transport.navigate.side_effect = navigate
        mission.transport.turn.side_effect = turn
        inspections = []
        mission.distance = 0.
        mission.state = 'WALL_SURVEY'
        for now in range(160):
            mission.pose = pose
            mission.follow_wall(synthetic_scan(room, pose), pose, float(now))
            if mission.state == 'SCAN_360':
                inspections.append(pose[:2])
                for quarter in range(1, 5):
                    mission.advance_scan(pose[2] + quarter * math.pi / 2, float(now))
                self.assertEqual(mission.state, 'WALL_SURVEY')
            if mission.wall_survey.complete:
                break
        mission.finish_perimeter.assert_called_once()
        self.assertGreater(mission.transport.turn.call_count, 0)
        np.testing.assert_allclose(mission.wall_survey.corners, room[:, 1], atol=.12)
        self.assertLess(math.dist(pose[:2], mission.wall_survey.home), .26)
        return goals, inspections

    def test_lost_wall_probe_requires_a_clear_route_and_stays_near_the_endpoint(self):
        wall_end = edges([(-12, 0), (3, 0)])
        survey = WallSurvey(.8)
        pose = (2.9, .8, 0.)
        survey.reached(survey.step(synthetic_scan(wall_end, pose), pose))
        mission = Mission.__new__(Mission)
        mission.wall_survey = survey
        mission.grid = Grid()
        mission.goal = mission.wall_step = mission.wall_wait_since = mission.wall_rescan_position = None
        mission.wall_rescan_active = False
        mission.next_wall_plan = mission.wait_print = 0.
        mission.nav2 = True
        mission.transport = Mock()
        mission.transport.turn.side_effect = [None, True]
        mission.transport.navigate.return_value = False
        mission.event = Mock()
        scan = synthetic_scan(wall_end, pose)
        for now in range(1, 10):
            mission.follow_wall(scan, pose, float(now))
        mission.transport.turn.assert_called_once()
        mission.transport.navigate.assert_not_called()
        for now in range(10, 15):
            mission.follow_wall(scan, pose, float(now))
        self.assertEqual(mission.transport.turn.call_count, 2)
        mission.transport.navigate.assert_not_called()
        mission.grid.log[:] = -4
        mission.follow_wall(scan, pose, 15.)
        goal, _ = mission.transport.navigate.call_args.args
        self.assertAlmostEqual(math.dist(goal, pose[:2]), .45)
        self.assertTrue(mission.transport.navigate.call_args.kwargs['direct'])
        self.assertIsNone(survey.recovery_step((4., .8, 0.)))

    def test_traces_inner_face_between_two_protrusions_before_finishing_lap(self):
        goals, inspections = self.assert_full_wall_lap([(-8, 0), (2, 0), (2, 2), (5, 2), (5, 0),
                                   (10, 0), (10, 2), (13, 2), (13, 0), (17, 0),
                                   (17, 9), (-8, 9), (-8, 0)])
        self.assertTrue(any(5. < x < 7. and abs(y - .8) < .1 for x, y in inspections))
        self.assertTrue(any(6. < x < 9. and abs(y - .8) < .1 for x, y in goals))

    def test_traces_a_recess_even_when_the_far_lip_is_visible(self):
        self.assert_full_wall_lap([(-8, 0), (3, 0), (3, -1.5), (8, -1.5), (8, 0),
                                   (16, 0), (16, 8), (-8, 8), (-8, 0)])

    def test_ignores_an_opening_without_a_visible_continuation(self):
        wall_end = edges([(-12, 0), (3, 0)])
        route = list(trace(wall_end, 8))
        self.assertGreater(len(route), 1)
        self.assertLess(len(route), 8)
        self.assertTrue(all(step.target[0] <= 3.05 and step.target[1] > .7 for step in route))

    def test_wall_waypoint_does_not_cross_an_unknown_or_occupied_gap(self):
        grid = Grid()
        grid.log[:] = -4
        start, goal = (0., .8), (1.6, .8)
        self.assertEqual(grid.observed_wall_goal(start, goal), goal)
        x, y = grid.cell(.8, .8)
        grid.log[y, x] = 0
        waypoint = grid.observed_wall_goal(start, goal)
        self.assertEqual(waypoint[1], .8)
        self.assertLess(waypoint[0], .8)
        grid.log[y, x] = 4
        self.assertLess(grid.observed_wall_goal(start, goal)[0], waypoint[0])

    def test_wall_mission_cancels_then_routes_around_a_new_obstruction(self):
        mission = Mission.__new__(Mission)
        mission.grid = Grid()
        mission.grid.log[:] = -4
        mission.goal = mission.wall_step = None
        mission.next_wall_plan = 0.
        mission.wall_rescan_active = False
        mission.wall_survey = Mock()
        mission.transport = Mock()
        mission.transport.navigate.return_value = False
        mission.event = Mock()
        mission.command = Mock()
        target, pose = (1.6, .8), (0., .8, 0.)
        mission.wall_survey.step.return_value = WallStep(target, direct=True)
        mission.follow_wall(None, pose, 1.)
        mission.transport.navigate.assert_called_once_with(target, pose, direct=True)

        x, y = mission.grid.cell(.8, .8)
        mission.grid.log[y, x] = 4
        mission.follow_wall(None, pose, 1.1)
        mission.command.assert_called_once_with()
        self.assertIsNone(mission.goal)
        self.assertEqual(mission.transport.navigate.call_count, 1)
        mission.nav2 = True
        mission.follow_wall(None, pose, 2.)
        mission.transport.navigate.assert_called_with(target, pose)
        self.assertFalse(mission.wall_direct)
        mission.event.assert_any_call('wall_detour_requested', robot_xy=pose[:2], goal=target)

    def test_wall_mission_scans_once_when_wall_is_visible_but_path_is_unknown(self):
        mission = Mission.__new__(Mission)
        mission.grid = Grid()
        mission.nav2 = True
        mission.goal = mission.wall_step = mission.wall_wait_since = mission.wall_rescan_position = None
        mission.wall_rescan_active = False
        mission.next_wall_plan = mission.wait_print = 0.
        mission.wall_survey = Mock()
        mission.wall_survey.step.return_value = WallStep((1.6, .8), direct=True)
        mission.wall_survey.room_side_views.return_value = ()
        mission.transport = Mock()
        mission.transport.turn.return_value = True
        mission.transport.navigate.return_value = False
        mission.event = Mock()
        pose = (0., .8, 0.)
        for now in (1., 2., 3., 4., 5., 6., 10.):
            mission.follow_wall(None, pose, now)
        mission.transport.turn.assert_called_once_with(math.pi / 2, 'wall_map_refresh')
        mission.transport.navigate.assert_not_called()

        mission.grid.log[:] = -4
        mission.follow_wall(None, pose, 11.)
        mission.transport.navigate.assert_called_once_with((1.6, .8), pose, direct=True)

    def test_survey_uses_a_clear_room_side_view_after_a_blocked_rescan(self):
        mission = Mission.__new__(Mission)
        mission.nav2 = True
        mission.grid = Grid()
        mission.grid.log[:] = -4
        mission.goal = mission.wall_step = mission.wall_wait_since = None
        mission.next_wall_plan = mission.wait_print = 0.
        mission.wall_rescan_active = False
        mission.wall_probe_allowed = True
        pose = (0., .8, 0.)
        mission.wall_rescan_position = pose[:2]
        mission.wall_survey = Mock()
        target, viewpoint = (.65, .8), (0., 1.45)
        mission.wall_survey.step.return_value = WallStep(target, direct=True)
        mission.wall_survey.room_side_views.return_value = (viewpoint,)
        mission.transport = Mock()
        mission.transport.navigate.return_value = False
        mission.event = Mock()
        col, row = mission.grid.cell(*target)
        mission.grid.log[row, col] = 4
        mission.follow_wall(None, pose, 1.)
        mission.transport.navigate.assert_called_once_with(viewpoint, pose, direct=True)
        self.assertIsNone(mission.wall_step)
        mission.event.assert_called_once_with('wall_observation_goal', robot_xy=pose[:2], goal=viewpoint)

    def test_wall_can_approach_through_a_short_observed_patch(self):
        grid = Grid()
        grid.res, grid.origin = .05, (0., 0.)
        grid.log[10:30, 10:30] = -4
        start, goal = (.95, 1.), (3., 1.)
        self.assertIsNone(grid.reachable_goal(start, goal))
        step = grid.reachable_goal(start, goal, minimum_progress=.30)
        self.assertGreater(step[0] - start[0], .30)
        self.assertEqual(grid.cell_status(step), 'free')
