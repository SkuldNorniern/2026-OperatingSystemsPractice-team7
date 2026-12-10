"""Explore an unknown room with 360-degree scans and immediate marker approaches.

On the TurtleBot4 Nav2 stack, start with inflation_radius=0.30 m in both
costmaps and cost_scaling_dist=0.27 m in regulated pure pursuit. Keep the
measured footprint and obstacle layer enabled. With this node's 0.23 m
clearance, a mapped passage between table legs needs about 0.46 m of width.
"""

import math
import sys
import threading
import time

import cv2
import numpy as np

from run_robot import main

from mission import Mission, stamp, wrap
from nav2_motion import Nav2GoalError


INIT_SPIN = 'INIT_SPIN'
GOTO_FARTHEST_FREE = 'GOTO_FARTHEST_FREE'
LOCAL_SPIN_SCAN = 'LOCAL_SPIN_SCAN'
CLEARANCE_M = .23
SITE_SEPARATION_M = .65
BLACKLIST_RADIUS_M = .50
GOAL_TIMEOUT_S = 65.
NO_PROGRESS_S = 12.
SCAN_TIMEOUT_S = 48.
FRAME_GAP_S = .35
OBSERVATIONS_REQUIRED = 3


def reachable_free(grid, position):
    """Find the observed free component connected to the robot."""
    width, height = grid.size
    observed = grid.log[:height, :width] < -.4
    padded = np.pad(observed.astype(np.uint8), 1)
    clearance = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1] * grid.res
    blocked = grid.blocked()[:height, :width]
    traversable = (observed & ~blocked).astype(np.uint8)
    col, row = grid.cell(*position)
    if not grid.contains((col, row)) or blocked[row, col]:
        return np.zeros_like(observed)
    # A SLAM update may leave part of the robot footprint unmapped. Seed its
    # current cell after checking the occupied footprint, without opening gaps.
    traversable[row, col] = 1
    cv2.floodFill(traversable, None, (col, row), 2, flags=4)
    return (traversable == 2) & (clearance >= CLEARANCE_M)


def farthest_free_goal(grid, position, scan_sites, blacklist, *, yaw=0.):
    rows, cols = np.nonzero(reachable_free(grid, position))
    if not len(rows):
        return None
    xs, ys = grid.xy((cols, rows))
    distances = (xs - position[0]) ** 2 + (ys - position[1]) ** 2
    score = np.full(xs.shape, np.inf)
    for x, y in scan_sites or [position]:
        np.minimum(score, (xs - x) ** 2 + (ys - y) ** 2, out=score)
    valid = (score >= SITE_SEPARATION_M ** 2) & (distances >= .40 ** 2)
    for x, y in blacklist:
        valid &= (xs - x) ** 2 + (ys - y) ** 2 >= BLACKLIST_RADIUS_M ** 2
    choices = np.flatnonzero(valid)
    if not len(choices):
        return None
    best_score = score[choices].max()
    tied = choices[np.isclose(score[choices], best_score, rtol=0., atol=1e-9)]
    # Preserve the Max-Min optimum and prefer a quicker departure among ties.
    heading = np.arctan2(ys[tied] - position[1], xs[tied] - position[0])
    rotation = np.abs((heading - yaw + math.pi) % math.tau - math.pi)
    travel_time = np.sqrt(distances[tied]) / .30 + rotation / .42
    index = tied[np.argmin(travel_time)]
    return float(xs[index]), float(ys[index])


def marker_approach_goal(grid, position, marker, standoff):
    reachable = reachable_free(grid, position)
    x, y = marker['x'], marker['y']
    nx, ny = marker['normal_x'], marker['normal_y']
    for lateral in (0., -.15, .15):
        for distance in (standoff, standoff + .15, standoff - .15, standoff + .30):
            target = (x + distance * nx - lateral * ny, y + distance * ny + lateral * nx)
            col, row = grid.cell(*target)
            if grid.contains((col, row)) and reachable[row, col]:
                return target
    return None


class FarthestExplorer(Mission):
    """One ROS node using the robot's shared ROS input adapter and action clients."""

    def __init__(self, args, transport):
        self.state_lock = threading.RLock()
        self.scan_sites = []
        self.blacklist = []
        self.streaks = {}
        self.candidates = {}
        self.retry_marker_after = {}
        self.marker_key = None
        self.face_since = None
        self.face_streak = []
        self.initial_scan_done = False
        self.spin_pose = None
        self.spin_failures = 0
        self.spin_deadline = 0.
        self.goal_since = self.progress_at = self.face_deadline = 0.
        self.last_progress = None
        self.next_plan = 0.
        self.waiting_for_goal = None
        super().__init__(args, transport)
        self.state = INIT_SPIN

    def image_cb(self, message):
        with self.lock:
            pose = self.pose
        if pose is None or not self.running:
            return
        frame_time = stamp(message)
        with self.state_lock:
            if frame_time <= self.last_image or not self.running:
                return
        measurements = {key: value for key, value, _ in self.marker_measurements(message, pose)}
        with self.state_lock:
            if self.running:
                self.update_observations(frame_time, measurements, self.pose or pose)

    def image_missed(self, message):
        with self.state_lock:
            if self.running and self.pose is not None:
                self.update_observations(stamp(message), {}, self.pose)

    def update_observations(self, frame_time, measurements, pose):
        if frame_time <= self.last_image:
            return
        consecutive = frame_time - self.last_image <= FRAME_GAP_S
        previous = self.streaks if consecutive else {}
        self.last_image = frame_time
        self.streaks = {}
        updated = False
        for key, measurement in measurements.items():
            if key in self.visited:
                continue
            history = previous.get(key, [])
            if history and self.marker_distance(measurement, history[-1]) > .35:
                history = []
            history = (history + [measurement])[-OBSERVATIONS_REQUIRED:]
            self.streaks[key] = history
            if len(history) == OBSERVATIONS_REQUIRED:
                first = key not in self.candidates
                marker = self.average_marker(history)
                marker['confirmed'] = False
                self.candidates[key] = marker
                self.markers[key] = marker
                updated |= first
                if first:
                    self.event('marker_candidate', id=marker['id'], x=marker['x'], y=marker['y'])

        key = self.marker_key
        measurement = measurements.get(key)
        if self.face_since is not None and frame_time > self.face_since:
            if (measurement is not None and self.is_facing(pose, measurement)
                    and self.marker_distance(measurement, self.target) <= .35):
                if not consecutive:
                    self.face_streak = []
                self.face_streak.append(measurement)
                if len(self.face_streak) == OBSERVATIONS_REQUIRED:
                    self.confirm_marker(key)
                    return
            else:
                self.face_streak = []
        if updated:
            self.show_markers()

    @staticmethod
    def marker_distance(a, b):
        return math.hypot(a['x'] - b['x'], a['y'] - b['y'])

    @staticmethod
    def average_marker(history):
        marker = history[-1].copy()
        for name in ('x', 'y'):
            marker[name] = sum(m[name] for m in history) / len(history)
        marker['observations'] = len(history)
        return marker

    def is_facing(self, pose, marker):
        dx, dy = pose[0] - marker['x'], pose[1] - marker['y']
        distance = math.hypot(dx, dy)
        heading_error = wrap(math.atan2(-dy, -dx) - pose[2])
        front = dx * marker['normal_x'] + dy * marker['normal_y']
        return .35 <= distance <= self.cfg['marker_standoff'] + .45 and front >= .85 * distance and abs(heading_error) <= .22

    def confirm_marker(self, key):
        marker = self.average_marker(self.face_streak)
        marker['confirmed'] = True
        self.markers[key] = marker
        self.visited.add(key)
        self.command()
        self.marker_key = self.face_since = self.goal = None
        self.face_streak = []
        self.spin_pose = None
        self.state = LOCAL_SPIN_SCAN if self.initial_scan_done else INIT_SPIN
        if any(math.dist(self.pose[:2], site) <= .35 for site in self.scan_sites):
            self.state = GOTO_FARTHEST_FREE
        self.event('marker_confirmed', id=marker['id'], x=marker['x'], y=marker['y'])
        self.show_markers()
        if len(self.visited) >= self.expected_targets:
            self.state, self.status, self.running = 'DONE', 'completed', False
            markers = [{f: self.markers[k][f] for f in ('id', 'x', 'y')} for k in sorted(self.visited, key=int)]
            self.event('mission_finished', frame=self.frame, markers=markers)

    def begin_marker_approach(self, pose, now):
        if self.marker_key is not None:
            return
        available = [key for key in self.candidates if key not in self.visited
                     and now >= self.retry_marker_after.get(key, 0.)]
        for key in sorted(available, key=lambda k: math.hypot(
                self.candidates[k]['x'] - pose[0], self.candidates[k]['y'] - pose[1])):
            marker = self.candidates[key]
            aligned = self.is_facing(pose, marker)
            goal = None if aligned else marker_approach_goal(
                self.grid, pose[:2], marker, self.cfg['marker_standoff'])
            if goal is None and not aligned:
                self.retry_marker_after[key] = now + 8.
                continue
            self.command()
            self.marker_key, self.target = key, marker
            self.face_since = None
            self.face_streak = []
            self.state = GOTO_FARTHEST_FREE
            self.set_goal(goal, pose, now)
            self.face_deadline = now + 20.
            self.event('marker_approach', id=marker['id'], goal=goal)
            return

    def set_goal(self, goal, pose, now):
        self.goal = goal
        self.goal_since = self.progress_at = now
        self.last_progress = pose[:2]

    def turn_to_marker(self, pose, now):
        if now >= self.face_deadline:
            self.fail_goal(now, 'marker_not_reacquired')
            return
        angle = wrap(math.atan2(self.target['y'] - pose[1], self.target['x'] - pose[0]) - pose[2])
        if abs(angle) > .14:
            self.face_since = None
            self.face_streak = []
            self.transport.turn(angle, 'face_marker')
        elif self.face_since is None:
            self.command()
            self.face_since = self.last_image
            self.face_streak = []

    def fail_goal(self, now, reason):
        self.command()
        if self.marker_key is not None:
            self.retry_marker_after[self.marker_key] = now + 20.
            self.event('marker_approach_failed', id=int(self.marker_key), reason=reason)
            self.candidates.pop(self.marker_key, None)
            self.streaks.pop(self.marker_key, None)
            self.marker_key = self.face_since = None
            self.face_streak = []
        elif self.goal is not None:
            self.blacklist.append(self.goal)
            self.event('exploration_goal_blacklisted', goal=self.goal, reason=reason)
        self.goal = None
        self.next_plan = now

    def advance_goal(self, pose, now):
        if self.goal is None:
            if self.marker_key is not None:
                self.turn_to_marker(pose, now)
                return
            if now < self.next_plan:
                return
            self.next_plan = now + .5
            goal = farthest_free_goal(self.grid, pose[:2], self.scan_sites, self.blacklist, yaw=pose[2])
            if goal is None:
                if self.waiting_for_goal is None:
                    self.waiting_for_goal = now
                    self.event('waiting_for_free_goal')
                elif now - self.waiting_for_goal >= 12.:
                    self.command()
                    self.status, self.running = 'search_exhausted', False
                    self.event('search_exhausted', confirmed=len(self.visited), scan_sites=len(self.scan_sites))
                return
            self.waiting_for_goal = None
            self.set_goal(goal, pose, now)
            self.event('exploration_goal', goal=goal)
        if math.dist(self.last_progress, pose[:2]) >= .12:
            self.progress_at, self.last_progress = now, pose[:2]
        if now - self.goal_since >= GOAL_TIMEOUT_S or now - self.progress_at >= NO_PROGRESS_S:
            self.fail_goal(now, 'goal_timeout')
            return
        try:
            arrived = self.transport.navigate(self.goal, pose, direct=True, retry=False)
        except Nav2GoalError as error:
            self.fail_goal(now, str(error))
            return
        if arrived:
            self.command()
            self.goal = None
            if self.marker_key is not None:
                self.face_deadline = now + 20.
            else:
                self.state, self.spin_pose = LOCAL_SPIN_SCAN, None

    def scan_site(self, pose, now):
        if self.spin_pose is None:
            self.spin_pose, self.last_yaw = pose[:2], pose[2]
            self.spin_total, self.spin_failures = 0., 0
            self.spin_deadline = now + SCAN_TIMEOUT_S
            self.event('exploration_scan_begin', state=self.state, robot_xy=pose[:2])
        self.spin_total += wrap(pose[2] - self.last_yaw)
        self.last_yaw = pose[2]
        if (now >= self.spin_deadline or math.dist(self.spin_pose, pose[:2]) > .25
                or self.spin_failures >= 2):
            self.command()
            self.blacklist.append(pose[:2])
            self.state, self.spin_pose = GOTO_FARTHEST_FREE, None
            self.event('exploration_scan_blocked', robot_xy=pose[:2], radians=self.spin_total)
            return
        remaining = math.tau - self.spin_total
        if remaining <= .11:
            self.command()
            self.scan_sites.append(pose[:2])
            self.initial_scan_done = True
            self.waiting_for_goal = None
            self.state, self.spin_pose = GOTO_FARTHEST_FREE, None
            self.event('exploration_scan_finished', robot_xy=pose[:2], radians=self.spin_total)
            return
        result = self.transport.turn(min(math.tau, remaining), 'scan')
        if result is None:
            self.spin_failures += 1

    def tick(self):
        now = time.monotonic()
        with self.lock:
            pose, fresh = self.pose, min(self.odom_seen, self.scan_seen)
        with self.state_lock:
            if not self.running:
                return
            if pose is None or now - fresh > 2. or not self.transport.ready():
                self.command()
                return
            if self.first_sim_time is None:
                self.first_sim_time = self.odom_t
            if self.last_pose is not None:
                self.total_distance += math.dist(pose[:2], self.last_pose[:2])
                self.total_rotation += abs(wrap(pose[2] - self.last_pose[2]))
            self.last_pose = pose
            if self.transport.consume_wall_contact():
                if self.state == GOTO_FARTHEST_FREE:
                    self.fail_goal(now, 'bumper_contact')
                else:
                    self.command()
                    self.blacklist.append(pose[:2])
                    self.state, self.spin_pose = GOTO_FARTHEST_FREE, None
            if self.state != INIT_SPIN or self.spin_pose is not None:
                self.begin_marker_approach(pose, now)
            if self.state == GOTO_FARTHEST_FREE:
                self.advance_goal(pose, now)
            else:
                self.scan_site(pose, now)
            if now - self.last_save >= 5.:
                self.save()
                self.last_save = now


if __name__ == '__main__':
    raise SystemExit(main(['--strategy', 'farthest', '--nav2', *sys.argv[1:]]))
