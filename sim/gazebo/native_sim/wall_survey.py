"""Trace the room perimeter from visible walls and rows of lidar returns."""
from dataclasses import dataclass
import math

import numpy as np


def cross(a, b):
    return float(a[0] * b[1] - a[1] * b[0])


@dataclass(frozen=True)
class Wall:
    start: np.ndarray
    direction: np.ndarray
    length: float
    inferred: bool = False

    @property
    def inward(self):
        return np.array([-self.direction[1], self.direction[0]])

    def station(self, point):
        return float((point - self.start) @ self.direction)

    def position(self, station):
        return self.start + station * self.direction

    def distance(self, point):
        return float(np.linalg.norm(point - self.position(np.clip(self.station(point), 0, self.length))))


def fit_wall(points, position, *, inferred=False):
    center = np.mean(points, axis=0)
    _, _, vectors = np.linalg.svd(points - center, full_matrices=False)
    direction = vectors[0]
    if cross(direction, position - center) < 0:
        direction = -direction
    along = (points - center) @ direction
    return Wall(center + min(along) * direction, direction, float(np.ptp(along)), inferred=inferred)


def sparse_walls(points, position):
    """Estimate a wall from several separated lidar returns along the same row."""
    # Deduplicate close returns so a single nearby chair leg cannot dominate.
    _, indices = np.unique(np.floor(points / .12), axis=0, return_index=True)
    points = points[np.sort(indices)]
    for _ in range(4):
        if len(points) < 4:
            break
        anchors = points[np.linspace(0, len(points) - 1, min(48, len(points)), dtype=int)]
        first, last = np.triu_indices(len(anchors), k=1)
        chords = anchors[last] - anchors[first]
        lengths = np.linalg.norm(chords, axis=1)
        long = lengths >= 1.6
        if not np.any(long):
            break
        directions = chords[long] / lengths[long, None]
        normals = directions[:, ::-1] * [-1, 1]
        starts = anchors[first[long]]
        offsets = np.einsum('ij,ij->i', starts, normals)
        support = np.abs(normals @ points.T - offsets[:, None]) <= .18
        votes = support.sum(axis=1)
        best = None
        for candidate in np.argsort(-votes)[:48]:
            if votes[candidate] < 4:
                break
            indices = np.flatnonzero(support[candidate])
            stations = points[indices] @ directions[candidate]
            order = np.argsort(stations)
            gaps = np.flatnonzero(np.diff(stations[order]) > 1.3) + 1
            for group in np.split(order, gaps):
                span = float(stations[group[-1]] - stations[group[0]])
                if span < 1.6:
                    continue
                occupied_bins = np.unique(np.floor((stations[group] - stations[group[0]]) / .4)).size
                if occupied_bins >= 4 and (best is None or (occupied_bins, span) > best[:2]):
                    best = (occupied_bins, span, indices[group])
        if best is None:
            break
        inliers = points[best[2]]
        wall = fit_wall(inliers, position)
        lateral = (points - wall.start) @ wall.inward
        along = (points - wall.start) @ wall.direction
        # Several rows of returns can be the front and rear legs of the same
        # chairs. Use their room-side edge and consume them as one boundary.
        row = (abs(lateral) <= .42) & (along >= -.15) & (along <= wall.length + .15)
        row[best[2]] = True
        inner = float(np.quantile(lateral[row], .9))
        yield Wall(wall.start + max(0., inner) * wall.inward, wall.direction, wall.length, inferred=True)
        points = points[~row]


def visible_walls(scan, pose):
    wall_beams = getattr(scan, 'wall_beams', None)
    if wall_beams is None:
        ranges = np.asarray(scan.ranges, dtype=float)
        count, angle_step = len(ranges), scan.angle_step
        indices = np.flatnonzero(np.isfinite(ranges) & (ranges > max(.18, scan.range_min))
                                 & (ranges < scan.range_max - .08))
        angles = scan.angle_min + indices * angle_step
        local = ranges[indices, None] * np.column_stack((np.cos(angles), np.sin(angles)))
    else:
        indices, local, count, angle_step = wall_beams
        distances = np.linalg.norm(local, axis=1)
        usable = (distances > max(.18, scan.range_min)) & (distances < scan.range_max - .08)
        indices, local = indices[usable], local[usable]
    if indices.size < 4:
        return []
    position = np.asarray(pose[:2])
    cosine, sine = math.cos(pose[2]), math.sin(pose[2])
    points = position + local @ np.array([[cosine, sine], [-sine, cosine]])
    gaps = (np.diff(indices) * angle_step > .09) | (np.linalg.norm(np.diff(points, axis=0), axis=1) > .40)
    splits = np.flatnonzero(gaps) + 1
    pieces = list(zip(np.split(points, splits), np.split(indices, splits)))
    wraps = (count * angle_step > 2 * math.pi - .10
             and (count + indices[0] - indices[-1]) * angle_step < .09)
    if len(pieces) > 1 and wraps and np.linalg.norm(points[0] - points[-1]) < .40:
        last, last_beams = pieces.pop()
        first, first_beams = pieces[0]
        pieces[0] = np.concatenate((last, first)), np.concatenate((last_beams, first_beams + count))

    walls = []
    fragments = []
    while pieces:
        part, beams = pieces.pop()
        if len(part) < 5:
            fragments.append(part)
            continue
        chord = part[-1] - part[0]
        span = float(np.linalg.norm(chord))
        if span < .70:
            if len(part) >= 10 and np.linalg.norm(np.ptp(part, axis=0)) >= .70:
                middle = len(part) // 2
                pieces.extend(((part[:middle + 1], beams[:middle + 1]), (part[middle:], beams[middle:])))
            else:
                fragments.append(part)
            continue
        direction = chord / span
        normal = np.array([-direction[1], direction[0]])
        offsets = np.abs((part - part[0]) @ normal)
        split = int(np.argmax(offsets))
        if offsets[split] > .10:
            pieces.extend(((part[:split + 1], beams[:split + 1]), (part[split:], beams[split:])))
            continue
        # A line seen at a grazing angle can include widely spaced returns.
        # Use its full extent but require a continuous patch to seed a side.
        gaps = (np.diff(beams) != 1) | (np.linalg.norm(np.diff(part, axis=0), axis=1) > .20)
        patches = np.split(part, np.flatnonzero(gaps) + 1)
        continuous = any(np.linalg.norm(patch[-1] - patch[0]) >= .70 for patch in patches)
        wall = fit_wall(part, position, inferred=not continuous)
        walls.append(wall)
        if wall.inferred or wall.length < 1.6:
            fragments.append(part)
    if fragments:
        walls.extend(sparse_walls(np.concatenate(fragments), position))
    return walls


@dataclass(frozen=True)
class WallStep:
    target: tuple[float, float]
    next_wall: Wall | None = None
    corner: tuple[float, float] | None = None
    closing: bool = False
    direct: bool = False
    inspect_rear: bool = False
    viewpoint: bool = False


class WallSurvey:
    lookahead = 1.6
    max_opening = 5.0
    opening_tolerance = .20

    def __init__(self, standoff):
        self.standoff = standoff
        self.wall = None
        self.side_reference = None
        self.home = self.home_direction = None
        self.left_home = False
        self.turned_around_lip = False
        self.turn_sum = 0.0
        self.corners = []
        self.complete = False

    @staticmethod
    def on_same_line(reference, row, position):
        if reference.direction @ row.direction < .98:
            return False
        station = np.clip(row.station(position), 0, row.length)
        return abs((row.position(station) - reference.start) @ reference.inward) <= .30

    def aligned_row(self, wall, row, position):
        if not self.on_same_line(wall, row, position):
            return False
        gap = max(wall.station(row.start) - wall.length, -wall.station(row.position(row.length)))
        return gap <= self.max_opening + self.opening_tolerance

    def corner_between(self, wall, following, walls):
        turn = cross(wall.direction, following.direction)
        if abs(turn) < .75:
            return None
        station = cross(following.start - wall.start, following.direction) / turn
        corner = wall.position(station)
        if abs(station - wall.length) > (.90 if wall.inferred else .55):
            return None
        next_station = following.station(corner)
        if not -(.90 if following.inferred else .55) < next_station < .65:
            return None
        if turn < 0:
            # A projecting corner needs two connected solid faces.
            if wall.inferred or following.inferred:
                return None
        if wall.inferred or following.inferred:
            # A row meeting the middle of either side forms a T, not a room corner.
            if abs(wall.direction @ following.direction) > .26:
                return None
            _, end = self.visible_extent(wall, walls)
            start, _ = self.visible_extent(following, walls)
            if abs(station - end) > .90 or abs(next_station - start) > .90:
                return None
        return corner

    def step(self, scan, pose):
        position = np.asarray(pose[:2])
        walls = visible_walls(scan, pose)
        if self.wall is None:
            solids = [wall for wall in walls if not wall.inferred]
            candidates = solids.copy()
            for row in (wall for wall in walls if wall.inferred):
                if any(self.aligned_row(solid, row, position)
                       or self.corner_between(solid, row, walls) is not None
                       or self.corner_between(row, solid, walls) is not None
                       for solid in solids):
                    candidates.append(row)
            self.wall = min(candidates, key=lambda wall: wall.distance(position), default=None)
            self.side_reference = self.wall
        else:
            previous = self.wall.position(self.wall.station(position))
            matching = [wall for wall in walls if wall.direction @ self.wall.direction > .93
                        and abs((wall.position(wall.station(position)) - previous) @ self.wall.inward) < .25
                        and wall.station(position) >= -(self.max_opening + self.opening_tolerance)
                        and (not wall.inferred or (self.on_same_line(self.side_reference, wall, position)
                                                  and self.aligned_row(self.wall, wall, position)))]
            if not matching:
                if self.home is not None:
                    turn = self.next_corner(self.wall, walls, position)
                    if turn is not None and math.dist(position, turn[1].target) <= self.lookahead:
                        return turn[1]
                    return self.offset_wall_step(self.wall, walls, position)
                return None
            self.wall = min(matching, key=lambda wall: wall.distance(position))
            if not self.wall.inferred:
                self.side_reference = self.wall
        wall = self.wall
        if wall is None:
            return None

        along = wall.station(position)
        if self.home is None:
            point = wall.position(np.clip(along, 0, wall.length)) + self.standoff * wall.inward
            return WallStep(tuple(map(float, point)), direct=wall.inferred)

        start, limit = self.visible_extent(wall, walls)
        if math.dist(position, self.home) > self.lookahead:
            self.left_home = True
        home_along = wall.station(self.home)
        home_offset = (self.home - wall.position(home_along)) @ wall.inward
        if (self.left_home and self.corners and abs(self.turn_sum - math.tau) < .65
                and wall.direction @ self.home_direction > .93
                and abs(home_offset - self.standoff) < .25
                and -.25 <= home_along - along <= self.lookahead
                and start - .1 <= home_along <= limit + .1):
            return WallStep(self.home, closing=True, direct=wall.inferred or along < 0 or home_along > wall.length)
        corner = self.next_corner(wall, walls, position)
        if corner is not None:
            target_along, turn = corner
            if target_along - along <= self.lookahead:
                return turn
            limit = min(limit, target_along)

        advance = min(limit, along + self.lookahead)
        if advance - along < .35:
            return self.offset_wall_step(wall, walls, position)
        target = wall.position(advance) + self.standoff * wall.inward
        direct = wall.inferred or along < 0 or advance > wall.length
        return WallStep(tuple(map(float, target)), direct=direct)

    def offset_wall_step(self, wall, walls, position):
        """Rejoin an offset solid wall when its connecting face is missing."""
        _, end = self.visible_extent(wall, walls)
        if abs(wall.station(position) - end) > self.standoff + .05:
            return None
        if wall.inferred and (self.side_reference.inferred or
                              not self.aligned_row(self.side_reference, wall, position)):
            return None
        endpoint = wall.position(end)
        candidates = []
        for following in walls:
            if following.inferred or following.length < self.lookahead or wall.direction @ following.direction < .98:
                continue
            gap = following.start - endpoint
            depth = -float(gap @ wall.inward)
            if not (.25 <= abs(depth) <= self.lookahead and abs(gap @ wall.direction) <= self.standoff):
                continue
            # Aim forward of the old endpoint. The mission verifies the straight
            # corridor on every tick and commits the new side only on arrival.
            station = min(following.length, following.station(position) + self.lookahead)
            if station < .35:
                continue
            target = following.position(station) + self.standoff * following.inward
            clearance = self.standoff - (position - following.start) @ following.inward
            beyond_lip = end + self.standoff - wall.station(position)
            if depth > self.standoff and beyond_lip > .25:
                # Clear the old endpoint before crossing toward a deeper face.
                target = wall.position(end + self.standoff) + self.standoff * wall.inward
                step = WallStep(tuple(map(float, target)), direct=True, viewpoint=True)
            elif depth < 0 and clearance > .25:
                # Move away from the nose before advancing alongside it.
                target = position + clearance * following.inward
                step = WallStep(tuple(map(float, target)), direct=True, viewpoint=True)
            else:
                step = WallStep(tuple(map(float, target)), following, direct=True, inspect_rear=depth > 0)
            candidates.append((float(np.linalg.norm(gap)), step))
        return min(candidates, key=lambda item: item[0])[1] if candidates else None

    def visible_extent(self, wall, walls):
        """Include visible sections on the same line across a recess or occlusion."""
        start, end = 0., wall.length
        for following in walls:
            if following is wall or following.direction @ wall.direction < .98:
                continue
            last = following.position(following.length)
            if max(abs((point - wall.start) @ wall.inward) for point in (following.start, last)) > .18:
                continue
            lo, hi = wall.station(following.start), wall.station(last)
            # Across an opening the lip and the far lip can be collinear.
            # Stop at the near lip if a solid rear face spans part of the gap;
            # the normal endpoint probe can then reveal the hidden side face.
            if lo - wall.length > 2 * self.standoff and any(
                    not back.inferred and back.direction @ wall.direction > .95
                    and (back.start - wall.start) @ wall.inward < -.30
                    and min(lo, wall.station(back.position(back.length)))
                        - max(wall.length, wall.station(back.start)) >= .70
                    for back in walls):
                continue
            if max(lo - wall.length, -hi) <= self.max_opening + self.opening_tolerance:
                start, end = min(start, lo), max(end, hi)
        return start, end

    def next_corner(self, wall, walls, position):
        along = wall.station(position)
        turns = []
        for following in walls:
            corner = self.corner_between(wall, following, walls)
            if corner is None:
                continue
            if self.corners and math.dist(corner, self.corners[-1]) < .25:
                continue
            bisector = wall.inward + following.inward
            target = corner + self.standoff * bisector / (1 + wall.inward @ following.inward)
            station = wall.station(target)
            direct = wall.inferred or following.inferred or cross(wall.direction, following.direction) < 0
            if station < along - .35:
                # A late view of the adjoining face can put the offset waypoint
                # behind the robot even though the physical corner is still ahead.
                if (wall.inferred or following.inferred or cross(wall.direction, following.direction) <= 0
                        or along > wall.station(corner) or math.dist(position, target) > self.standoff):
                    continue
                # Merge onto the outgoing offset line instead of turning back
                # to the missed waypoint. Stay within the measured face.
                ahead = min(self.standoff, following.length - following.station(target))
                if ahead > .25:
                    target = target + ahead * following.direction
                    direct = True
            # After rounding a lip, the opposite turn places the camera beside
            # the recessed wall, with a line of sight back toward the entry.
            inspect = self.turned_around_lip and cross(wall.direction, following.direction) > 0
            turns.append((station, WallStep(tuple(map(float, target)), following, tuple(map(float, corner)),
                                            direct=direct, inspect_rear=inspect)))
        return min(turns, key=lambda pair: pair[0], default=None)

    def recovery_step(self, pose):
        """Peek a short way past a tracked endpoint to see the adjoining face."""
        wall = self.wall
        if self.home is None or wall.inferred:
            return None
        position = np.asarray(pose[:2])
        along = wall.station(position)
        if not wall.length - self.standoff <= along < wall.length + self.standoff:
            return None
        offset = (position - wall.start) @ wall.inward
        if abs(offset - self.standoff) > .35:
            return None
        station = min(along + .45, wall.length + self.standoff)
        if station - along <= .25:
            return None
        target = wall.position(station) + self.standoff * wall.inward
        return WallStep(tuple(map(float, target)), direct=True, viewpoint=True)

    def side_view_step(self, pose):
        """Look around a hidden face from one bounded position on the room side."""
        wall = self.wall
        if self.home is None or wall is None:
            return None
        position = np.asarray(pose[:2])
        station = wall.station(position)
        if abs(station - wall.length) > self.standoff:
            return None
        offset = (position - wall.start) @ wall.inward
        if not .25 <= offset < self.standoff + .35:
            return None
        target = wall.position(station) + (self.standoff + .65) * wall.inward
        return WallStep(tuple(map(float, target)), direct=True, viewpoint=True)

    def room_side_views(self, pose):
        """Offer nearby viewpoints beyond the current wall-following line."""
        wall = self.side_reference
        if wall is None:
            return
        position = np.asarray(pose[:2])
        offset = float((position - wall.start) @ wall.inward)
        extra = self.standoff + .65 - offset
        if not .30 < extra <= 1.15:
            return
        beside = position + extra * wall.inward
        for forward in (.45, 0., -.35):
            yield tuple(map(float, beside + forward * wall.direction))

    def reached(self, step):
        if self.home is None:
            self.home = step.target
            self.home_direction = self.wall.direction
        elif step.closing:
            self.complete = True
        elif step.next_wall is not None:
            turn = cross(self.wall.direction, step.next_wall.direction)
            self.turned_around_lip = step.corner is not None and turn < 0
            self.turn_sum += math.atan2(turn,
                                        self.wall.direction @ step.next_wall.direction)
            if step.corner is not None:
                self.corners.append(step.corner)
            self.wall = self.side_reference = step.next_wall

    def bounds(self):
        xs, ys = zip(*self.corners)
        return [min(xs), max(xs), min(ys), max(ys)]
