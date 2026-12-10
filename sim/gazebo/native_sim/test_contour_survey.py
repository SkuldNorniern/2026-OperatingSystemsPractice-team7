import math
import unittest
from types import SimpleNamespace

import cv2
import numpy as np

from contour_survey import ContourSurvey
from mission import Grid


class Room:
    """Ground-truth occupancy with a lidar that reveals it to a mission Grid."""

    res = .025

    def __init__(self, width=9., height=6.):
        self.origin = np.array([-1., -1.])
        self.solid = np.ones((int((height + 2) / self.res), int((width + 2) / self.res)), dtype=bool)
        self.box(0, 0, width, height, False)

    def box(self, x0, y0, x1, y1, value=True):
        c0, r0 = np.floor((np.array([x0, y0]) - self.origin) / self.res).astype(int)
        c1, r1 = np.ceil((np.array([x1, y1]) - self.origin) / self.res).astype(int)
        self.solid[r0:r1, c0:c1] = value

    def occupied(self, points):
        cells = np.floor((points - self.origin) / self.res).astype(int)
        cols = np.clip(cells[..., 0], 0, self.solid.shape[1] - 1)
        rows = np.clip(cells[..., 1], 0, self.solid.shape[0] - 1)
        return self.solid[rows, cols]

    def scan(self, pose, reach=8.):
        count = 360
        angles = pose[2] - math.pi + np.arange(count) * math.tau / count
        radii = np.arange(.05, reach, .02)
        points = np.array(pose[:2]) + radii[None, :, None] * np.stack((np.cos(angles), np.sin(angles)), 1)[:, None, :]
        hits = self.occupied(points)
        ranges = np.where(hits.any(axis=1), radii[hits.argmax(axis=1)], math.inf)
        return SimpleNamespace(ranges=ranges.tolist(), angle_min=-math.pi, angle_step=math.tau / count,
                               range_min=.05, range_max=reach)


def slam_grid():
    grid = Grid()
    grid.res, grid.n, grid.origin = .05, 280, (-2., -2.)
    grid.size = (grid.n, grid.n)
    grid.clearance = .189
    grid.log = np.zeros((grid.n, grid.n), np.float32)
    return grid


def drive(room, survey, start, *, limit=400):
    """Move straight to each target, mapping and observing as the robot goes."""
    grid = slam_grid()
    pose = start
    trail = []
    stalls = 0
    events = []
    follow_chords = []
    looks = []
    survey.looks = looks

    def sense(pose):
        for _ in range(3):
            grid.update(room.scan(pose), pose)
        survey.observe(grid, pose)

    sense(pose)
    for _ in range(limit):
        step = survey.step(grid, pose)
        if survey.complete:
            break
        if step is None:
            stalls += 1
            # A real robot would rescan here; turning in place reveals the map.
            pose = (*pose[:2], pose[2] + math.pi / 2)
            sense(pose)
            if stalls > 8:
                break
            continue
        stalls = 0
        if survey.field(grid).open_line(pose[:2], step.target):
            route = [step.target]
        else:
            # Nav2 plans around obstacles for approach and viewpoint goals.
            route = grid.plan(pose[:2], step.target, None)[1::4] + [step.target]
        following = not step.viewpoint and not step.closing and survey.home is not None
        if following:
            follow_chords.append(len(route) == 1)
        interrupted = False
        for waypoint in route:
            target = np.asarray(waypoint)
            while not interrupted:
                offset = target - pose[:2]
                distance = float(np.linalg.norm(offset))
                if distance < 1e-6:
                    break
                move = min(distance, .1)
                heading = math.atan2(offset[1], offset[0])
                pose = (pose[0] + move * math.cos(heading), pose[1] + move * math.sin(heading), heading)
                assert not room.occupied(np.array(pose[:2])), f'collided at {pose}'
                if following:
                    trail.append(pose[:2])  # Only wall following must keep the standoff.
                sense(pose)
                if survey.look_back:
                    # Stop and turn 180 degrees clockwise, toward the wall, as the mission does.
                    looks.append((survey.look_back, pose[:2]))
                    for _ in range(6):
                        pose = (*pose[:2], pose[2] - math.pi / 6)
                        sense(pose)
                    survey.looked_back()
                    interrupted = True
        if interrupted:
            continue  # Plan again from here.
        event = survey.reached(step, pose)
        if event:
            events.append(event)
        if step.viewpoint:
            pose = (*pose[:2], math.atan2(step.face[1] - pose[1], step.face[0] - pose[0]))
            sense(pose)
            survey.viewed(step.face)
    # Every wall-following target must be a straight, clear drive.
    assert all(follow_chords), 'a wall-following target needed a detour'
    return grid, np.array(trail), events, stalls


class ContourSurveyTests(unittest.TestCase):
    def run_room(self, room, start=(4.5, 3., 0.)):
        survey = ContourSurvey(.8)
        grid, trail, events, stalls = drive(room, survey, start)
        self.assertTrue(survey.complete, f'events={events} stalls={stalls}')
        self.assertIn('wall_lap_closed', events)
        faces = survey.unseen_faces(survey.field(grid))
        return survey, trail, faces

    def assert_no_unseen_stretch(self, faces, res=.05, longest=.3):
        # Corner cells are only ever seen edge-on; a marker needs a longer flat stretch.
        count, labels = cv2.connectedComponents(faces.astype(np.uint8), connectivity=8)
        for label in range(1, count):
            rows, cols = np.nonzero(labels == label)
            extent = res * math.hypot(np.ptp(rows) + 1, np.ptp(cols) + 1)
            self.assertLessEqual(extent, longest, f'unseen wall stretch of {extent:.2f} m')

    def assert_wall_clearance(self, room, trail, minimum=.3):
        # The survey may come as close as its minimum clearance (0.35 m) in tight spots.
        for point in trail:
            ring = np.array(point) + minimum * np.array(
                [(math.cos(a), math.sin(a)) for a in np.linspace(0, math.tau, 24, endpoint=False)])
            self.assertFalse(room.occupied(ring).any(), f'too close to a wall at {point}')

    def test_plain_room_closes_one_lap_and_sees_every_wall(self):
        room = Room()
        survey, trail, faces = self.run_room(room)
        np.testing.assert_allclose(survey.bounds(), [0, 9, 0, 6], atol=.15)
        self.assert_no_unseen_stretch(faces)
        self.assert_wall_clearance(room, trail)

    def test_clutter_in_corners_is_rounded_without_stopping(self):
        room = Room()
        # Boxes and chair legs piled into two corners hide the corner itself.
        room.box(0, 0, .6, .9)
        room.box(.6, 0, 1.1, .4)
        room.box(1.3, .2, 1.4, .3)
        room.box(8.2, 5.1, 9, 6)
        room.box(7.6, 5.5, 8.2, 6)
        room.box(8.6, 4.4, 8.7, 4.5)
        survey, trail, faces = self.run_room(room)
        self.assertTrue(survey.complete)
        self.assert_wall_clearance(room, trail)

    def test_recess_and_protrusion_faces_are_all_seen(self):
        room = Room(10., 6.)
        room.box(3., -.9, 5., 0., False)  # Recess in the south wall.
        room.box(-1, 2.5, .9, 3.5)        # Pillar projecting from the west wall.
        room.box(6., 5.2, 6.3, 6.)        # Thin fin projecting from the north wall.
        survey, trail, faces = self.run_room(room, start=(5., 3., 0.))
        # The recess back wall and every side of the projections were in view.
        for x, y in ((4., -.92), (.92, 3.), (5.98, 5.6), (6.32, 5.6)):
            key = tuple(np.floor(np.array([x, y]) / .1).astype(int))
            near = [k for k in survey.seen if abs(k[0] - key[0]) <= 1 and abs(k[1] - key[1]) <= 1]
            self.assertTrue(near, f'face at {(x, y)} was never seen')
        self.assert_no_unseen_stretch(faces)
        self.assert_wall_clearance(room, trail)

    def test_chair_legs_setbacks_and_a_narrow_recess(self):
        room = Room(10., 7.)
        for x, y in ((.3, .3), (.75, .3), (.3, .75), (.75, .75), (9.2, 6.2), (9.65, 6.2), (9.2, 6.65), (9.65, 6.65)):
            room.box(x, y, x + .05, y + .05)  # Chair legs in two corners.
        room.box(9.5, 2., 10., 4.)          # Shallow 0.5 m step in the east wall.
        room.box(3., 6.6, 5., 7.)           # Shelf along the north wall.
        room.box(6.5, .5, 7., 1.)           # Column with a gap narrower than the robot.
        room.box(-.9, 4.5, 0., 5.5, False)  # Recess too narrow to follow at the standoff.
        survey, trail, faces = self.run_room(room, start=(5., 3.5, 0.))
        self.assert_no_unseen_stretch(faces)
        bounds = survey.bounds()
        self.assertLess(bounds[0], -.8)  # The recess back wall is inside the room bounds.
        np.testing.assert_allclose(bounds[1:], [10, 0, 7], atol=.15)
        self.assert_wall_clearance(room, trail)

    def test_chair_legs_in_front_of_glass_are_followed_as_the_wall(self):
        # The north wall is glass at y = 6: the lidar sees through it to y = 10.
        glass = Room(9., 10.)
        for x in np.arange(.4, 8.8, 1.2):
            glass.box(x, 5.7, x + .05, 5.75)  # Chair legs 1.2 m apart in front of the glass.
        survey = ContourSurvey(.8)
        grid, trail, events, stalls = drive(glass, survey, (4.5, 3., 0.))
        self.assertIn('wall_lap_closed', events)
        self.assertLess(max(y for _, y in trail), 5.7 - survey.min_clearance + .05)  # Never between the legs.
        self.assertLess(survey.bounds()[3], 8.)  # Not the far wall behind the glass at y = 10.

    def test_narrow_recess_is_entered_at_a_smaller_offset(self):
        room = Room()
        room.box(-.95, 2.3, 0., 3.7, False)  # 1.4 m wide, 0.95 m deep: too narrow for 0.8 m on both sides.
        survey, trail, faces = self.run_room(room)
        self.assertLess(min(x for x, _ in trail), -.2)  # Into the recess, not past its mouth (x = 0).
        self.assert_wall_clearance(room, trail)
        self.assert_no_unseen_stretch(faces)

    def test_looks_back_after_a_protrusion_and_a_recess(self):
        room = Room(10., 6.)
        room.box(3., -.9, 5., 0., False)  # Recess in the south wall.
        room.box(-1, 2.5, .9, 3.5)        # Pillar projecting from the west wall.
        survey, trail, faces = self.run_room(room, start=(5., 3., 0.))
        reasons = {reason for reason, _ in survey.looks}
        self.assertIn('protrusion', reasons)
        self.assertIn('recess', reasons)
        near = lambda x, y: any(math.dist(point, (x, y)) < 2.0 for _, point in survey.looks)
        self.assertTrue(near(1.5, 3.), f'no look back beside the pillar: {survey.looks}')
        self.assertTrue(near(4., .5), f'no look back beside the recess: {survey.looks}')

    def test_free_standing_table_is_skipped_for_the_room_boundary(self):
        room = Room()
        room.box(4., 2.6, 5.2, 3.6)   # Table nearer to the start than any wall.
        survey, trail, faces = self.run_room(room, start=(4.6, 4.5, 0.))
        np.testing.assert_allclose(survey.bounds(), [0, 9, 0, 6], atol=.15)


if __name__ == '__main__':
    unittest.main()
