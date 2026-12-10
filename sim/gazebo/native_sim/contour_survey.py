"""Follow the room boundary on the occupancy grid and revisit wall faces the camera missed.

The robot keeps the boundary on its right at a fixed clearance. The route is the
iso-distance contour of the occupancy grid, so clutter in a corner, a recess or a
protrusion only bends the contour; there is no wall line to lose. After one lap,
wall faces inside the lap that the camera has not seen get a viewpoint each.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

OCCUPIED = 1.0
FREE = -.4
SEEN_KEY = .1  # Wall coverage is kept in world coordinates; the map object is replaced on every update.


def wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


@dataclass(frozen=True)
class ContourStep:
    target: tuple[float, float]
    closing: bool = False
    viewpoint: bool = False
    face: tuple[float, float] | None = None


class Field:
    """Route level set and wall distances on one map snapshot.

    The route is the zero level of `level` = distance to the boundary minus the
    offset wanted there. The offset is the preferred standoff in open space and
    shrinks with the local width of the free space (the radius of the largest
    disc that fits there), so the route runs into a recess or between clutter
    that is too narrow for the full standoff, but not below `min_clearance`.
    """

    def __init__(self, grid, *, standoff=.8, min_clearance=.35, bridge=1.2, margin=.1):
        width, height = grid.size
        self.res = float(grid.res)
        self.origin = np.asarray(grid.origin, dtype=float)
        log = grid.log[:height, :width]
        self.occupied = log > OCCUPIED
        self.free = log < FREE
        self.blocked = grid.blocked()[:height, :width]
        self.shape = self.occupied.shape
        raw = cv2.distanceTransform((~self.occupied).astype(np.uint8), cv2.DIST_L2, 5).astype(np.float32) * self.res
        self.raw = raw
        # Close gaps narrower than `bridge` (a morphological closing done with two
        # distance transforms) so the boundary runs along a row of chair legs in
        # front of glass instead of slipping through. Only the route uses it;
        # wall coverage still checks the real occupied cells.
        grown = (raw <= bridge / 2).astype(np.uint8)
        shrink = cv2.distanceTransform(grown, cv2.DIST_L2, 5) * self.res
        self.boundary = self.occupied | (shrink > bridge / 2)
        distance = cv2.distanceTransform((~self.boundary).astype(np.uint8), cv2.DIST_L2, 5).astype(np.float32) * self.res
        # Local width: the largest disc radius whose opening of the free space covers a cell.
        local = np.zeros(self.shape, np.float32)
        for radius in np.arange(min_clearance + margin, standoff + margin + 1e-6, .05):
            core = (distance > radius).astype(np.uint8)
            if not core.any():
                break
            covered = cv2.distanceTransform(1 - core, cv2.DIST_L2, 5) * self.res <= radius
            local[covered] = radius
        # Spread a narrow width back toward its entrance, so the route moves closer
        # to the wall before a recess instead of passing its mouth at full standoff.
        # Gaps too narrow for the robot (no disc fits) and unobserved cells, such as
        # holes in a wall line, do not pull the route in.
        wide = standoff + margin
        local[(local == 0) | self.boundary | ~self.free] = wide
        radius = math.ceil(standoff / self.res)
        disc = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))
        local = cv2.erode(local, disc)
        # A gentle slope keeps the distance growing away from the wall, so the
        # route stays a single line and its direction never flips.
        offset = np.clip(local - margin, min_clearance, standoff)
        self.offset = cv2.GaussianBlur(offset, (0, 0), .25 / self.res)
        # Smoothing rounds inside corners and eases the offset between wide and narrow parts.
        self.level = cv2.GaussianBlur(distance - self.offset, (0, 0), max(1., .08 / self.res))
        self.gy, self.gx = np.gradient(self.level, self.res)
        # Face normals for camera coverage come from the real walls, not the bridged route.
        self.ny, self.nx = np.gradient(cv2.GaussianBlur(raw, (0, 0), max(1., .08 / self.res)), self.res)

    def cell(self, point):
        col, row = np.floor((np.asarray(point, dtype=float) - self.origin) / self.res).astype(int)
        return int(col), int(row)

    def xy(self, cols, rows):
        return np.column_stack((self.origin[0] + (np.asarray(cols) + .5) * self.res,
                                self.origin[1] + (np.asarray(rows) + .5) * self.res))

    def inside(self, col, row):
        return 0 <= col < self.shape[1] and 0 <= row < self.shape[0]

    def passable(self, point):
        col, row = self.cell(point)
        return self.inside(col, row) and self.free[row, col] and not self.blocked[row, col]

    def sample(self, point, normals=False):
        x, y = (np.asarray(point, dtype=float) - self.origin) / self.res - .5
        col, row = math.floor(x), math.floor(y)
        if not (0 <= col < self.shape[1] - 1 and 0 <= row < self.shape[0] - 1):
            return None
        fx, fy = x - col, y - row
        weights = np.array([[(1 - fx) * (1 - fy), fx * (1 - fy)], [(1 - fx) * fy, fx * fy]])

        def bilinear(values):
            return float(np.sum(values[row:row + 2, col:col + 2] * weights))

        if normals:
            return bilinear(self.raw), np.array([bilinear(self.nx), bilinear(self.ny)])
        return bilinear(self.level), np.array([bilinear(self.gx), bilinear(self.gy)])

    def reachable(self, position):
        """Known free cells connected to the robot, leaving room for the footprint."""
        free = (self.free & ~self.blocked).astype(np.uint8)
        col, row = self.cell(position)
        if not self.inside(col, row):
            return np.zeros(self.shape, dtype=bool)
        free[row, col] = 1  # SLAM can leave the chassis cell unobserved.
        cv2.floodFill(free, None, (col, row), 2, flags=4)
        return free == 2

    def open_line(self, start, end, clearance=0.):
        """A straight drive through known free space, `clearance` away from walls."""
        samples = np.linspace(start, end, max(2, math.ceil(math.dist(start, end) / (.5 * self.res)) + 1))
        cols, rows = np.floor((samples - self.origin) / self.res).astype(int).T
        inside = (cols >= 0) & (cols < self.shape[1]) & (rows >= 0) & (rows < self.shape[0])
        if not inside.all():
            return False
        clear = self.free[rows, cols] & ~self.blocked[rows, cols] & (self.raw[rows, cols] >= clearance)
        clear[(cols == cols[0]) & (rows == rows[0])] = True  # The chassis cell may be unobserved.
        return bool(clear.all())

    def ray_to_wall(self, start, direction, reach):
        """Distance to the first occupied cell along a ray, or `reach` if none."""
        radii = np.arange(0., reach, .5 * self.res)
        points = np.asarray(start) + radii[:, None] * direction
        cols, rows = np.floor((points - self.origin) / self.res).astype(int).T
        inside = (cols >= 0) & (cols < self.shape[1]) & (rows >= 0) & (rows < self.shape[0])
        hits = np.zeros(len(radii), dtype=bool)
        hits[inside] = self.occupied[rows[inside], cols[inside]]
        return float(radii[hits.argmax()]) if hits.any() else reach

    def clear_line(self, start, end, margin=.2):
        distance = math.dist(start, end)
        if distance <= margin:
            return True
        samples = np.linspace(start, end, max(2, math.ceil(distance / (.5 * self.res)) + 1))
        samples = samples[np.linalg.norm(samples - end, axis=1) > margin]
        cols, rows = np.floor((samples - self.origin) / self.res).astype(int).T
        inside = (cols >= 0) & (cols < self.shape[1]) & (rows >= 0) & (rows < self.shape[0])
        return inside.all() and not self.occupied[rows, cols].any()


class ContourSurvey:
    lookahead = 1.4
    close_radius = .5
    max_viewpoints = 12
    max_deviation = .25

    def __init__(self, standoff, *, min_clearance=.35, bridge=1.2,
                 camera_fov=1.2, camera_range=2.5, view_angle=math.radians(70)):
        # `standoff` is only the preferred distance. Where the free space is
        # narrower the route moves to its middle, down to `min_clearance`.
        self.standoff = standoff
        self.min_clearance = min_clearance
        self.bridge = bridge
        self.camera_fov = camera_fov
        self.camera_range = camera_range
        self.view_cos = math.cos(view_angle)
        self.home = None
        self.path = []
        self.travelled = 0.0
        self.turn_sum = 0.0
        self.last_sample = None
        self.last_heading = None
        self.lap_done = False
        self.complete = False
        self.islands = []
        self.region = None
        self.seen = set()
        self.attempted = []
        self.viewpoints = 0
        # Look back at a face the camera passed with its back turned: after
        # rounding a protruding corner or passing a recess on the right.
        self.look_back = None
        self.look_backs = 0
        self.recent_turns = []
        self.corner_at = None
        self.opening = 0.0
        self.last_look = -math.inf
        self._field = None
        self._field_key = None

    # Map snapshot -----------------------------------------------------------

    def field(self, grid):
        # ROS replaces the grid on every map message; the Gazebo grid counts its updates.
        key = (grid, getattr(grid, 'version', 0))
        if self._field is None or self._field_key[0] is not key[0] or self._field_key[1] != key[1]:
            self._field = Field(grid, standoff=self.standoff, min_clearance=self.min_clearance, bridge=self.bridge)
            self._field_key = key
        return self._field

    # Per-tick bookkeeping ---------------------------------------------------

    def observe(self, grid, pose):
        """Track turning along the boundary and mark the wall faces in camera view."""
        field = self.field(grid)
        position = np.asarray(pose[:2], dtype=float)
        if self.home is not None and not self.lap_done:
            if self.last_sample is None:
                self.last_sample = position
            moved = float(np.linalg.norm(position - self.last_sample))
            if moved >= .2:
                self.travelled += moved
                self.path.append(tuple(map(float, position)))
                self.last_sample = position
                heading = self.tangent_heading(field, position)
                if heading is not None:
                    if self.last_heading is not None:
                        delta = wrap(heading - self.last_heading)
                        self.turn_sum += delta
                        self.watch_hidden_faces(field, position, heading, delta, moved)
                    self.last_heading = heading
        self.observe_camera(field, pose)

    def watch_hidden_faces(self, field, position, heading, delta, moved):
        """Ask for a look back once a protruding corner or a recess is behind the robot."""
        # A protruding corner: the route turns right (toward the wall) by 60 degrees or more.
        self.recent_turns = [(at, turn) for at, turn in self.recent_turns if self.travelled - at <= 1.5]
        self.recent_turns.append((self.travelled, delta))
        if self.corner_at is None and sum(min(turn, 0.) for _, turn in self.recent_turns) <= -1.0:
            self.corner_at = self.travelled
            self.recent_turns = []
        reason = None
        if self.corner_at is not None and self.travelled - self.corner_at >= .5:
            self.corner_at = None
            reason = 'protrusion'
        # A recess: the wall on the right falls away from the route, then returns.
        right = np.array([math.sin(heading), -math.cos(heading)])
        col, row = field.cell(position)
        offset = float(field.offset[row, col]) if field.inside(col, row) else self.standoff
        gap = field.ray_to_wall(position, right, offset + 2.)
        if gap > offset + .4:
            self.opening += moved
        elif gap <= offset + .2:
            if self.opening >= .3:
                reason = reason or 'recess'
            self.opening = 0.0
        if reason is not None and self.travelled - self.last_look >= 1.0:
            self.look_back = reason
            self.last_look = self.travelled

    def detoured(self):
        """The robot left the route (a marker visit); do not count that trip as boundary."""
        self.last_sample = None
        self.recent_turns = []
        self.corner_at = None
        self.opening = 0.0

    def looked_back(self):
        self.look_back = None
        self.look_backs += 1

    def tangent_heading(self, field, position):
        sample = field.sample(position)
        if sample is None:
            return None
        _, gradient = sample
        if np.linalg.norm(gradient) < .3:
            return None
        return math.atan2(-gradient[0], gradient[1])  # Gradient turned clockwise: boundary on the right.

    def observe_camera(self, field, pose):
        x, y, yaw = pose
        angles = yaw + np.linspace(-self.camera_fov / 2, self.camera_fov / 2, 81)
        directions = np.column_stack((np.cos(angles), np.sin(angles)))
        radii = np.arange(.15, self.camera_range, .5 * field.res)
        points = np.array([x, y]) + radii[None, :, None] * directions[:, None, :]
        cells = np.floor((points - field.origin) / field.res).astype(int)
        cols, rows = cells[..., 0], cells[..., 1]
        inside = (cols >= 0) & (cols < field.shape[1]) & (rows >= 0) & (rows < field.shape[0])
        hits = np.zeros(inside.shape, dtype=bool)
        hits[inside] = field.occupied[rows[inside], cols[inside]]
        for ray in np.flatnonzero(hits.any(axis=1)):
            first = int(hits[ray].argmax())
            sample = field.sample(points[ray, max(0, first - 3)], normals=True)
            if sample is None:
                continue
            _, normal = sample
            norm = np.linalg.norm(normal)
            # A face seen nearly edge-on cannot show a marker on it.
            if norm < .3 or -(directions[ray] @ normal) / norm < self.view_cos:
                continue
            col, row = cols[ray, first], rows[ray, first]
            center = field.xy([col], [row])[0]
            self.seen.add(tuple(np.floor(center / SEEN_KEY).astype(int)))

    # Planning ---------------------------------------------------------------

    def step(self, grid, pose):
        field = self.field(grid)
        if not field.occupied.any():
            return None
        position = np.asarray(pose[:2], dtype=float)
        if self.lap_done:
            return self.coverage_step(field, position)
        if self.home is None:
            target = self.approach_target(field, position)
            return None if target is None else ContourStep(target)
        return self.follow_step(field, position)

    def approach_target(self, field, position):
        """Nearest reachable point at the standoff from a boundary not yet known to be an island."""
        allowed = field.boundary & ~self.island_mask(field)
        if not allowed.any():
            return None
        distance = cv2.distanceTransform((~allowed).astype(np.uint8), cv2.DIST_L2, 5) * field.res
        reachable = field.reachable(position)
        for offset in np.linspace(self.standoff, self.min_clearance, 4):
            rows, cols = np.nonzero((np.abs(distance - offset) <= .75 * field.res) & reachable)
            if len(rows):
                points = field.xy(cols, rows)
                best = points[np.argmin(np.linalg.norm(points - position, axis=1))]
                return tuple(map(float, best))
        return None

    def project(self, field, start):
        point = np.asarray(start, dtype=float)
        for _ in range(40):
            sample = field.sample(point)
            if sample is None:
                break
            level, gradient = sample
            norm = np.linalg.norm(gradient)
            error = -level
            if norm < .3 or abs(error) < .5 * field.res:
                break
            moved = point + np.clip(error, -.1, .1) * gradient / norm
            if not field.passable(moved):
                break
            point = moved
        return point

    def trace(self, field, start, length):
        """March along the boundary on the right at the local offset."""
        step = max(.5 * field.res, .03)
        point = np.asarray(start, dtype=float)
        points = [point]
        heading = None
        travelled = 0.0
        for _ in range(int(3 * length / step)):
            sample = field.sample(point)
            if sample is None:
                break
            level, gradient = sample
            norm = np.linalg.norm(gradient)
            if norm >= .3:
                inward = gradient / norm
                tangent = np.array([inward[1], -inward[0]])
                correction = float(np.clip(-level, -step, step))
            elif heading is not None:
                # On the ridge of a narrow passage both sides are equally near.
                tangent, inward, correction = heading, np.zeros(2), 0.0
            else:
                break
            if heading is not None and tangent @ heading < -.2:
                tangent = heading
            moved = point + step * tangent + correction * inward
            if not field.passable(moved):
                break
            delta = moved - point
            travelled += float(np.linalg.norm(delta))
            heading = delta / max(np.linalg.norm(delta), 1e-9)
            point = moved
            points.append(point)
            if travelled >= length:
                break
        return points, travelled

    def lap_ready(self):
        return (self.travelled >= max(3., 4 * self.standoff)
                and abs(self.turn_sum) >= math.tau - 1.2)

    def follow_step(self, field, position):
        start = self.project(field, position)
        points, travelled = self.trace(field, start, self.lookahead)
        home = np.asarray(self.home)
        if self.lap_ready():
            if np.linalg.norm(position - home) <= self.close_radius:
                return ContourStep(tuple(map(float, home)), closing=True)
            for point in points:
                if np.linalg.norm(point - home) <= self.close_radius:
                    return ContourStep(tuple(map(float, point)), closing=True)
            if abs(self.turn_sum) >= math.tau + 1.5:
                # SLAM correction moved the start; the boundary has still been circled once.
                return ContourStep(tuple(map(float, position)), closing=True)
        # Aim at the farthest route point the robot can drive to in a straight line
        # that stays near the route, so a U-turn into a recess is driven, not skipped.
        route = np.array(points)
        for index in range(len(route) - 1, 0, -1):
            point = route[index]
            if np.linalg.norm(point - position) < .3:
                continue  # The route can curl back near the robot; keep looking.
            if self.deviation(position, point, route[:index]) > self.max_deviation:
                continue
            # A chord must not cut a nose closer than the route itself may go.
            if field.open_line(position, point, self.min_clearance - .05):
                return ContourStep(tuple(map(float, point)))
        return None

    @staticmethod
    def deviation(start, end, points):
        chord = end - start
        length = float(chord @ chord)
        if length < 1e-9:
            return 0.0
        along = np.clip((points - start) @ chord / length, 0, 1)
        return float(np.max(np.linalg.norm(points - (start + along[:, None] * chord), axis=1)))

    def island_mask(self, field):
        if not self.islands:
            return np.zeros(field.shape, dtype=bool)
        joined = cv2.dilate(field.boundary.astype(np.uint8), np.ones((3, 3), np.uint8))
        count, labels = cv2.connectedComponents(joined, connectivity=8)
        marked = set()
        for point in self.islands:
            col, row = field.cell(point)
            if field.inside(col, row) and labels[row, col]:
                marked.add(int(labels[row, col]))
        return np.isin(labels, list(marked)) & field.boundary

    # Wall coverage ----------------------------------------------------------

    def unseen_faces(self, field):
        free = field.free & self.region_mask(field)
        neighbour = np.zeros(field.shape, dtype=bool)
        neighbour[1:, :] |= free[:-1, :]
        neighbour[:-1, :] |= free[1:, :]
        neighbour[:, 1:] |= free[:, :-1]
        neighbour[:, :-1] |= free[:, 1:]
        faces = field.occupied & neighbour
        seen = np.zeros(field.shape, dtype=np.uint8)
        if self.seen:
            keys = np.array(list(self.seen), dtype=float)
            cols, rows = np.floor(((keys + .5) * SEEN_KEY - field.origin) / field.res).astype(int).T
            inside = (cols >= 0) & (cols < field.shape[1]) & (rows >= 0) & (rows < field.shape[0])
            seen[rows[inside], cols[inside]] = 1
            size = 2 * math.ceil(SEEN_KEY / field.res) + 1
            seen = cv2.dilate(seen, np.ones((size, size), np.uint8))
        return faces & ~seen.astype(bool)

    def region_mask(self, field):
        if self.region is None:
            return np.ones(field.shape, dtype=bool)
        polygon = np.floor((np.asarray(self.region) - field.origin) / field.res).astype(np.int32)
        mask = np.zeros(field.shape, dtype=np.uint8)
        cv2.fillPoly(mask, [polygon], 1)
        radius = math.ceil((self.standoff + 1.2) / field.res)  # Reach into recesses the bridged route skipped.
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))
        return cv2.dilate(mask, kernel).astype(bool)

    def coverage_step(self, field, position):
        if self.viewpoints >= self.max_viewpoints:
            self.complete = True
            return None
        faces = self.unseen_faces(field).astype(np.uint8)
        join = 2 * math.ceil(.15 / field.res) + 1
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            cv2.dilate(faces, np.ones((join, join), np.uint8)), connectivity=8)
        minimum = max(3, math.ceil(.15 / field.res))  # Smaller than the smallest marker.
        # The face normal points toward observed free space. SLAM marks only a thin
        # occupied layer with unknown cells behind it, so use the free side.
        open_side = cv2.GaussianBlur(field.free.astype(np.float32), (0, 0), 2.)
        open_y, open_x = np.gradient(open_side)
        clusters = []
        for label in range(1, count):
            rows, cols = np.nonzero((labels == label) & faces.astype(bool))
            if len(rows) < minimum:
                continue
            points = field.xy(cols, rows)
            center = points[np.argmin(np.linalg.norm(points - points.mean(axis=0), axis=1))]
            if any(math.dist(center, done) < .5 for done in self.attempted):
                continue
            normal = np.array([open_x[rows, cols].mean(), open_y[rows, cols].mean()])
            clusters.append((float(np.linalg.norm(center - position)), center, normal))
        reachable = None
        for _, center, normal in sorted(clusters, key=lambda item: item[0]):
            if reachable is None:
                reachable = field.reachable(position)
            viewpoint = self.viewpoint(field, reachable, center, normal)
            if viewpoint is None:
                self.attempted.append(tuple(map(float, center)))
                continue
            self.viewpoints += 1
            return ContourStep(viewpoint, viewpoint=True, face=tuple(map(float, center)))
        self.complete = True
        return None

    def viewpoint(self, field, reachable, center, normal):
        norm = np.linalg.norm(normal)
        base = math.atan2(normal[1], normal[0]) if norm > 1e-3 else 0.0
        offsets = (0., .4, -.4, .8, -.8) if norm > 1e-3 else np.linspace(0, math.tau, 12, endpoint=False)
        for distance in (1.0, .8, 1.3, 1.7, .6):
            for offset in offsets:
                angle = base + offset
                point = center + distance * np.array([math.cos(angle), math.sin(angle)])
                col, row = field.cell(point)
                # Keep Nav2 out of its inflation band at the viewpoint.
                if (field.inside(col, row) and reachable[row, col] and field.raw[row, col] >= .5
                        and field.clear_line(point, center)):
                    return tuple(map(float, point))
        return None

    # Progress ---------------------------------------------------------------

    def reached(self, step, pose):
        """Advance after arriving at `step`. Returns an event name for the mission log, or None."""
        position = tuple(map(float, pose[:2]))
        if step.viewpoint:
            return None
        if self.home is None:
            # Nav2 stops within its goal tolerance; the contour point is the reference.
            position = step.target
            self.home = position
            self.path = [position]
            self.last_sample = np.asarray(position)
            self.travelled = self.turn_sum = 0.0
            self.last_heading = None
            return 'wall_follow_started'
        if not step.closing:
            return None
        if self.turn_sum < 0:
            # Clockwise with the boundary on the right: this was a free-standing obstacle.
            field = self._field
            if field is not None:
                rows, cols = np.nonzero(field.occupied)
                if len(rows):
                    points = field.xy(cols, rows)
                    nearest = points[np.argmin(np.linalg.norm(points - np.asarray(position), axis=1))]
                    self.islands.append(tuple(map(float, nearest)))
            self.home = None
            self.path = []
            return 'wall_island_skipped'
        self.lap_done = True
        self.region = self.path + [position]
        return 'wall_lap_closed'

    def viewed(self, face):
        self.attempted.append(tuple(map(float, face)))

    def bounds(self):
        """Extent of the walls around the lap, including recesses mapped from viewpoints."""
        xs, ys = zip(*self.region)
        s = self.standoff
        box = [min(xs) - s, max(xs) + s, min(ys) - s, max(ys) + s]
        if self._field is None:
            return box
        rows, cols = np.nonzero(self.region_mask(self._field) & self._field.occupied)
        if not len(rows):
            return box
        points = self._field.xy(cols, rows)
        return [float(points[:, 0].min()), float(points[:, 0].max()),
                float(points[:, 1].min()), float(points[:, 1].max())]
