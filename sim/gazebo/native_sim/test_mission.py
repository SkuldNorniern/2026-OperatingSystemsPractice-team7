import math,threading,time,unittest
from types import SimpleNamespace
import cv2,numpy as np
from mission import Grid,Mission,overlaps_qr,wrap
from rust_detector import RustDetector
from contour_survey import ContourSurvey
from gz.msgs10.laserscan_pb2 import LaserScan

class MissionTests(unittest.TestCase):
    def stub(self):
        m=Mission.__new__(Mission);m.cfg={'room_width':19.85,'room_height':11.05,'wall_standoff':.8,'scan_every_m':5.,'marker_sizes':{'8':.25,'19':.2,'29':.28},'marker_standoff':.8}
        m.interior_exploration=False
        m.wall_survey=None
        m.pose=(-5.,0.,0.);m.markers={};m.visited=set();m.resume=None;m.confirm_observations=3;m.route=[];m.goal=None;m.expected_targets=3;m.command=lambda *a:None;m.events=[];m.event=lambda e,**kw:m.events.append((e,kw));m.grid=Grid();m.path=[];m.marker_lock=threading.RLock()
        return m
    def rectangle_scan(self, pose, *, half_width=10, half_height=5.5, reach=12):
        scan = LaserScan(range_min=.1, range_max=reach, angle_min=-math.pi, angle_step=2*math.pi/360)
        x, y, yaw = pose
        for index in range(360):
            angle = yaw + scan.angle_min + index * scan.angle_step
            dx, dy = math.cos(angle), math.sin(angle)
            wall_x = half_width if dx > 0 else -half_width
            wall_y = half_height if dy > 0 else -half_height
            scan.ranges.append(min(scan.range_max, (wall_x-x)/dx if dx else math.inf,
                                   (wall_y-y)/dy if dy else math.inf))
        return scan
    def test_nearest_wall_and_four_distinct_corners(self):
        m=self.stub()
        self.assertTrue(m.initialize(self.rectangle_scan(m.pose),m.pose));self.assertLess(m.goal[0],-9)
        self.assertEqual(len(set(m.route[:4])),4);self.assertEqual(m.route[-1],m.goal)
    def test_near_visible_wall_is_used_to_estimate_room(self):
        mission = self.stub()
        mission.pose = (-9.4, 0.0, 0.0)
        self.assertTrue(mission.initialize(self.rectangle_scan(mission.pose), mission.pose))
        self.assertAlmostEqual(mission.bounds[0], -10.0)
        self.assertAlmostEqual(mission.goal[0], -9.2)
    def test_wall_survey_requires_a_mapped_wall(self):
        survey = ContourSurvey(.8)
        self.assertIsNone(survey.step(Grid(), (0., 0., 0.)))
    def test_scan_trigger_and_full_turn_across_yaw_wrap(self):
        m=self.stub();m.distance=5.01;m.begin_spin('PATROL')
        self.assertEqual(m.state,'SCAN_360');self.assertEqual(m.distance,0)
        last=3.;total=0.
        for i in range(1,101):
            current=wrap(3.+i*2*math.pi/100);total+=wrap(current-last);last=current
        self.assertAlmostEqual(total,2*math.pi)
    def test_nearest_unvisited_marker_and_front_standoff(self):
        m=self.stub();m.pose=(0,0,0)
        for mid,x in [('8',4),('19',2),('29',6)]:m.markers[mid]={'id':int(mid),'x':x,'y':0,'normal_x':-1,'normal_y':0,'observations':3}
        m.next_marker();self.assertEqual(m.target['id'],19);self.assertAlmostEqual(m.goal[0],1.2)
        m.visited.add('19');m.next_marker();self.assertEqual(m.target['id'],8)
    def test_astar_routes_around_obstacle(self):
        g=Grid();x,y=g.cell(1,0);g.log[y-5:y+6,x-2:x+3]=4
        path=g.plan((0,0),(2,0),(-4,4,-4,4));self.assertTrue(path)
        self.assertGreater(max(abs(y) for x,y in path),.6)
    def test_reachable_goal_leaves_an_unobserved_chassis_cell_into_known_space(self):
        grid = Grid()
        x, y = grid.cell(3.0, 3.0)
        grid.log[y-4:y+5, x-4:x+13] = -4
        grid.log[y, x] = 0
        start = grid.xy((x, y))
        goal = tuple(grid.xy((x+10, y)))
        self.assertEqual(grid.cell_status(start), 'unknown')
        self.assertEqual(grid.reachable_goal(start, goal), goal)
        self.assertEqual(grid.cell_status(start), 'unknown')
        grid.log[y, x] = 4
        self.assertIsNone(grid.reachable_goal(start, goal))
    def test_each_marker_is_visited_once_confirmed_and_the_patrol_resumes(self):
        m = self.stub(); m.state = 'PATROL'; m.pose = (0, 0, 0)
        m.goal, m.route = (5., 5.), [(5., -5.)]
        stops = []; m.command = lambda *a: stops.append(a)
        m.markers['19'] = {'id': 19, 'x': 2, 'y': 0, 'normal_x': -1, 'normal_y': 0, 'observations': 2}
        self.assertFalse(m.begin_marker_visits())  # Two sightings may still be noise.
        self.assertEqual(stops, [])
        m.markers['19']['observations'] = 3
        self.assertTrue(m.begin_marker_visits())
        self.assertEqual(stops, [()])
        self.assertEqual((m.state, m.target['id']), ('VISIT_MARKER', 19))
        self.assertFalse(m.begin_marker_visits())
        m.visited.add('19'); m.next_marker()
        self.assertEqual((m.state, m.goal, m.route), ('PATROL', (5., 5.), [(5., -5.)]))
        self.assertIn('marker_visits_resume', [name for name, _ in m.events])

    def test_wall_survey_resumes_without_counting_the_visit_as_boundary(self):
        m = self.stub(); m.state = 'SCAN_360'; m.after_spin = 'WALL_SURVEY'; m.pose = (0, 0, 0)
        m.wall_survey = ContourSurvey(.8)
        m.wall_survey.last_sample = np.array([-3., 0.])
        m.goal, m.wall_step, m.wall_face, m.wall_turns = (1., 0.), None, None, []
        m.markers['8'] = {'id': 8, 'x': 2, 'y': 0, 'normal_x': -1, 'normal_y': 0, 'observations': 3}
        self.assertTrue(m.begin_marker_visits())
        self.assertEqual(m.state, 'VISIT_MARKER')
        m.visited.add('8'); m.next_marker()
        self.assertEqual((m.state, m.goal), ('WALL_SURVEY', None))
        self.assertIsNone(m.wall_survey.last_sample)

    def test_exploration_pauses_for_a_visit_and_the_last_visit_finishes(self):
        mission = self.stub()
        mission.interior_exploration = True
        mission.pose = (0., 0., 0.)
        mission.finish_perimeter()
        self.assertEqual(mission.state, 'EXPLORE_INTERIOR')
        drained = iter([False, True])
        stopped = []
        mission.transport = SimpleNamespace(pause_exploration=lambda: next(drained),
                                            stop_exploration=lambda: stopped.append(True) or True)
        mission.markers['19'] = {'id': 19, 'x': 2, 'y': 0, 'normal_x': -1, 'normal_y': 0, 'observations': 3}
        self.assertTrue(mission.begin_marker_visits())   # Waiting for the explorer goal to cancel.
        self.assertEqual(mission.state, 'EXPLORE_INTERIOR')
        self.assertTrue(mission.begin_marker_visits())
        self.assertEqual((mission.state, mission.target['id']), ('VISIT_MARKER', 19))
        mission.visited.add('19'); mission.next_marker()
        self.assertEqual(mission.state, 'EXPLORE_INTERIOR')  # start_exploration() re-enables it next tick.
        self.assertFalse(stopped)
        mission.visited.update({'8', '29'})
        mission.state = 'FACE_MARKER'; mission.resume = ('EXPLORE_INTERIOR', None, [])
        mission.next_marker()
        self.assertEqual((mission.state, mission.status), ('DONE', 'completed'))
        self.assertEqual(stopped, [True])

    def test_hybrid_maps_a_full_lap_without_stopping_before_rust_explorer(self):
        mission = self.stub()
        mission.interior_exploration = mission.nav2 = True
        mission.external_map = False
        mission.state = 'WAIT_SENSORS'
        mission.pose = (0., -1., 0.)
        mission.goal = mission.wall_step = mission.wall_face = None
        mission.wall_turns = []
        mission.next_wall_plan = mission.wall_goal_since = 0.0
        mission.wall_wait_since = mission.wall_rescan_position = None
        mission.wall_survey = ContourSurvey(.8)
        mission.lock = threading.Lock()
        mission.image = mission.first_sim_time = mission.last_pose = None
        mission.odom_seen = mission.scan_seen = time.monotonic()
        mission.odom_t = mission.last_map = mission.last_save = -100.
        mission.last_map_scan = None
        mission.distance = mission.total_distance = mission.total_rotation = 0.0
        mission.save = lambda: None
        mission.wait_print = 0.
        mission.cfg['scan_every_m'] = 100.
        visited, extended, starts, turns = [], [], [], []

        def navigate(goal, _pose):
            visited.append(goal)
            x, y, _ = mission.pose
            # Drive most of the way, so the next contour point is handed over while moving.
            heading = math.atan2(goal[1] - y, goal[0] - x)
            if math.dist((x, y), goal) > .7:
                mission.pose = (goal[0] - .6 * math.cos(heading), goal[1] - .6 * math.sin(heading), heading)
                return False
            mission.pose = (*goal, heading)
            return True

        def extend(current, goal, _pose):
            extended.append(goal)
            return True

        def turn(angle, _purpose):
            turns.append(angle)
            mission.pose = (*mission.pose[:2], mission.pose[2] + angle)
            return True

        mission.transport = SimpleNamespace(navigate=navigate, turn=turn, extend_wall_goal=extend,
                                            start_exploration=lambda: starts.append(True))
        for tick in range(600):
            mission.scan = self.rectangle_scan(mission.pose, half_width=4, half_height=3, reach=12)
            mission.odom_t = tick * .2
            mission.next_wall_plan = 0.0
            mission.tick()
            if mission.state == 'EXPLORE_INTERIOR':
                break
        self.assertEqual(mission.state, 'EXPLORE_INTERIOR')
        self.assertFalse(starts)
        self.assertTrue(extended, 'contour goals were never handed over while driving')
        np.testing.assert_allclose(mission.bounds, [-4, 4, -3, 3], atol=.15)
        names = [name for name, _ in mission.events]
        self.assertIn('wall_lap_closed', names)
        # Once following starts there is always a next contour point.
        self.assertNotIn('waiting_for_wall_path', names[names.index('wall_follow_started'):])
        mission.tick()
        self.assertEqual(starts, [True])
    def test_look_back_stops_and_turns_half_a_turn_toward_the_wall(self):
        mission = self.stub()
        mission.wall_survey = ContourSurvey(.8)
        mission.wall_survey.look_back = 'protrusion'
        mission.goal, mission.wall_step, mission.wall_face, mission.wall_turns = (1., 0.), None, None, []
        mission.next_wall_plan = 5.
        stops, turns = [], []
        mission.command = lambda *a: stops.append(a)
        pending = [False, True, True]
        mission.transport = SimpleNamespace(turn=lambda angle, purpose: turns.append((angle, purpose)) or pending.pop(0))
        mission.follow_wall((0., 0., 0.), 1.)
        self.assertEqual(stops, [()])
        self.assertIsNone(mission.goal)
        for now in (1.1, 1.2, 1.3):
            mission.follow_wall((0., 0., 0.), now)
        self.assertEqual([angle for angle, _ in turns], [-math.pi / 2] * 3)  # The first call was still turning.
        self.assertEqual({purpose for _, purpose in turns}, {'wall_view'})
        self.assertIsNone(mission.wall_survey.look_back)
        self.assertEqual(mission.wall_survey.look_backs, 1)
        self.assertEqual(mission.next_wall_plan, 0.)
        self.assertIn('wall_look_back_done', [name for name, _ in mission.events])

    def test_every_camera_frame_reaches_the_detector_outside_the_control_tick(self):
        m = self.stub()
        m.lock = threading.Lock(); m.image = None; m.image_ready = threading.Event(); m.detecting = True
        frames = []
        m.detect = lambda pair: frames.append(pair[0])
        worker = threading.Thread(target=m.detection_loop, daemon=True)
        worker.start()
        try:
            for frame in range(15):  # 15 Hz camera
                m.image_cb(frame)
                time.sleep(1 / 15)
            time.sleep(.1)
        finally:
            m.detecting = False
            worker.join(timeout=1)
        self.assertEqual(frames, list(range(15)))

    def test_qr_is_not_an_aruco_and_only_overlapping_candidates_are_removed(self):
        qr = cv2.QRCodeEncoder_create().encode('TurtleBot V1 QR test')
        qr = cv2.resize(qr, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)
        frame = cv2.copyMakeBorder(qr, 24, 24, 24, 24, cv2.BORDER_CONSTANT, value=255)
        found, decoded, points, _ = cv2.QRCodeDetector().detectAndDecodeMulti(frame)
        self.assertTrue(found)
        polygons = [cv2.convexHull(p) for value, p in zip(decoded, points) if value]
        self.assertTrue(overlaps_qr(points[0], polygons))
        self.assertFalse(overlaps_qr(points[0] + frame.shape[1], polygons))
        detector = RustDetector()
        try:
            self.assertIsNone(detector.detectMarkers(frame)[1])
        finally:
            detector.close()
    def test_real_5x5_dictionary_recognizes_all_three(self):
        d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50);det=cv2.aruco.ArucoDetector(d)
        for mid in [8,19,29]:
            image=cv2.copyMakeBorder(cv2.aruco.generateImageMarker(d,mid,210),30,30,30,30,cv2.BORDER_CONSTANT,value=255)
            _,ids,_=det.detectMarkers(image);self.assertIn(mid,ids.flatten())

if __name__=='__main__':unittest.main()
