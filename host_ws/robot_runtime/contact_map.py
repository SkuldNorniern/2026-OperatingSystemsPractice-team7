"""Map-frame marks for obstacles detected by the Create 3 bumper."""
import math


CONTACT_MAP_TOPIC = '/team7/v1/navigation_map'
BUMPER_ZONES = {
    'bump_front_center': 0.,
    'bump_front_left': math.pi / 6,
    'bump_front_right': -math.pi / 6,
    'bump_left': math.pi / 3,
    'bump_right': -math.pi / 3,
}


class BumperMarks:
    def __init__(self):
        self.points = {}

    def add(self, pose, zone):
        x, y, yaw = pose
        heading = yaw + BUMPER_ZONES[zone]
        center = None
        for offset in (-.24, 0., .24):
            angle = heading + offset
            # Stamp just beyond the bumper so the mark leaves room to turn
            # away from contact with the normal footprint checks active.
            point = x + .25 * math.cos(angle), y + .25 * math.sin(angle)
            point = self.points.setdefault(tuple(round(value / .05) for value in point), point)
            if offset == 0.:
                center = point
        return center

    def stamp(self, data, origin, resolution):
        height, width = data.shape
        for x, y in self.points.values():
            col = math.floor((x - origin[0]) / resolution)
            row = math.floor((y - origin[1]) / resolution)
            if 0 <= col < width and 0 <= row < height:
                data[row, col] = 100
