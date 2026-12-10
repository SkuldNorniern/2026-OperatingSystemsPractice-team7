"""ROS message-shaped fixtures exercise adapter conversion without ROS installed."""
import math,sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import cv2,numpy as np
from interior_nav import EXPLORER_ACTION
from nav2_motion import Nav2GoalError, RustBaseMotion
from ros_transport import ROSAdapter
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'sim/gazebo/native_sim'))
from mission import Grid, Mission
from wall_survey import WallSurvey

class InputTests(unittest.TestCase):
    def adapter(self):
        a=ROSAdapter(NS(execute=False,map_frame='map',base_frame='base_link',optical_frame=''))
        a.age=lambda header:0.;a.lookup=lambda *args:np.eye(4)
        return a
    def header(self,frame):return NS(frame_id=frame,stamp=NS(sec=1,nanosec=0))
    def test_scan_applies_laser_offset(self):
        a=self.adapter();T=np.eye(4);T[0,3]=.2;a.lookup=lambda *args:T
        scan=NS(header=self.header('laser'),angle_min=-.15,angle_increment=.01,range_min=.1,range_max=12,ranges=[1.]*31)
        a.scan_cb(scan)
        self.assertIn('scan',a.gate.fresh);self.assertIsNotNone(a.latest_scan)
        self.assertGreater(a.gate.front,1.19);self.assertLess(a.gate.front,1.21)
    def test_stale_scan_does_not_become_ready(self):
        a=self.adapter();a.age=lambda header:5.
        a.scan_cb(NS(header=self.header('laser')))
        self.assertNotIn('scan',a.gate.fresh);self.assertEqual(a.gate.front,0)

    def test_wall_survey_uses_native_beam_continuity_after_transform(self):
        adapter = self.adapter()
        tf = np.eye(4)
        tf[0, 3] = .12
        adapter.lookup = lambda *args: tf
        angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        ranges = np.full(len(angles), np.inf)
        toward_wall = np.cos(angles) > .3
        ranges[toward_wall] = (2. - .12) / np.cos(angles[toward_wall])
        scan = NS(header=self.header('laser'), angle_min=-math.pi, angle_increment=math.tau/360,
                  range_min=.1, range_max=8., ranges=ranges)
        adapter.scan_cb(scan)
        survey = WallSurvey(.8)
        step = survey.step(adapter.latest_scan, (0., 0., 0.))
        self.assertIsNotNone(step)
        self.assertFalse(survey.wall.inferred)
        np.testing.assert_allclose(step.target, (1.2, 0.), atol=.01)
    def test_ros_grid_is_imported_in_map_coordinates(self):
        a=self.adapter();a.mission=NS(grid=None)
        info=NS(width=12,height=8,resolution=.05,origin=NS(position=NS(x=-2.,y=-1.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))
        data=[0]*96;data[3]=100;data[4]=-1
        a.map_cb(NS(header=self.header('map'),info=info,data=data))
        self.assertEqual(a.mission.grid.origin,(-2.,-1.));self.assertEqual(a.mission.grid.res,.05)
        self.assertEqual(a.mission.grid.log[0,3],4);self.assertEqual(a.mission.grid.log[0,4],0)
        self.assertEqual(a.mission.grid.extent(), [-2., -1., -1.4, -.6])
        self.assertEqual(a.mission.grid.cell_status((-1.9, -.5)), 'outside_map')
        self.assertIn('map',a.gate.fresh)
    def test_wrong_map_frame_is_rejected(self):
        a=self.adapter();a.map_cb(NS(header=self.header('wrong_frame')))
        self.assertNotIn('map',a.gate.fresh)

    def test_bump_cancels_motion_and_stays_in_the_navigation_map_after_slam_refresh(self):
        adapter = self.adapter()
        adapter.motion, adapter.navigation_map_pub = Mock(), Mock()
        adapter.mission = NS(grid=None, event=Mock())
        adapter.bump_type = 1
        info = NS(width=40, height=40, resolution=.05,
                  origin=NS(position=NS(x=-1., y=-1.), orientation=NS(x=0., y=0., z=0., w=1.)))
        raw = NS(header=self.header('map'), info=info, data=[0] * 1600)
        adapter.map_cb(raw)
        hazard = NS(detections=[NS(header=self.header('bump_front_center'), type=1),
                                NS(header=self.header('cliff_front_left'), type=2)])
        with patch('ros_transport.time.monotonic', return_value=10.):
            adapter.hazard_cb(hazard)
            adapter.hazard_cb(hazard)
            self.assertFalse(adapter.consume_wall_contact())
        adapter.motion.cancel.assert_called_once()
        adapter.mission.event.assert_called_once_with('bumper_obstacle', zone='bump_front_center',
                                                     robot_xy=(0., 0.), obstacle=(.25, 0.))
        adapter.map_cb(raw)
        grid = adapter.mission.grid
        self.assertEqual(grid.cell_status((.25, 0.)), 'occupied')
        self.assertEqual(grid.cell_status((0., 0.)), 'free')
        self.assertNotEqual(grid.observed_wall_goal((0., 0.), (.8, 0.)), (.8, 0.))
        self.assertEqual(grid.reachable_goal((0., 0.), (.8, 0.)), (.8, 0.))
        published = adapter.navigation_map_pub.publish.call_args.args[0]
        x, y = grid.cell(.25, 0.)
        self.assertEqual(published.data[y * info.width + x], 100)
        self.assertFalse(any(raw.data))
        with patch('ros_transport.time.monotonic', return_value=11.):
            self.assertTrue(adapter.consume_wall_contact())
            self.assertFalse(adapter.consume_wall_contact())

    def test_readiness_reports_stale_odometry_and_nav2_even_with_working_rgb(self):
        adapter = self.adapter()
        adapter.motion = Mock()
        adapter.gate.fresh = dict(scan=10., odom=8., tf=10., map=10., camera=10.)
        adapter.errors['nav2'] = 'No velocity_guard publisher on /cmd_vel'
        with patch('ros_transport.time.monotonic', return_value=10.):
            self.assertEqual(adapter.readiness_blockers(), {
                'odom': 'Last valid update was 2.00 s ago',
                'nav2': 'No velocity_guard publisher on /cmd_vel',
            })
            adapter.gate.fresh['odom'] = 10.
            adapter.nav2_ready = True
            self.assertTrue(adapter.ready())

    def test_nav2_running_accepts_brief_odom_lag_but_expires_by_source_time(self):
        a = self.adapter()
        a.motion = Mock()
        a.nav2_ready = True
        a.mission = NS(first_sim_time=None)
        a.age = lambda header: 1.05
        msg = NS(header=self.header('odom'), pose=NS(pose=NS(position=NS(x=0., y=0.))))
        a.gate.fresh.update(scan=10., tf=10., map=10., camera=10.)
        with patch('ros_transport.time.monotonic', return_value=10.):
            a.odom_cb(msg)
            self.assertIn('odom', a.readiness_blockers())
            a.mission.first_sim_time = 9.
            a.odom_cb(msg)
            self.assertTrue(a.ready())
        with patch('ros_transport.time.monotonic', return_value=10.5):
            self.assertIn('odom', a.readiness_blockers())
        a.age = lambda header: 2.
        with patch('ros_transport.time.monotonic', return_value=10.51):
            a.odom_cb(msg)
            self.assertIn('odom', a.readiness_blockers())
        with patch('ros_transport.time.monotonic', return_value=10.52):
            a.pose_source_time = 10.4
            self.assertTrue(a.ready())
            a.gate.fresh.pop('scan')
            self.assertIn('scan', a.readiness_blockers())
            a.mission.first_sim_time = None
            self.assertIn('odom', a.readiness_blockers())
        a.motion = None
        self.assertEqual(a.odom_timeout(), .6)

    def test_scan_abort_retries_remaining_angle_then_continues_perimeter(self):
        a = self.adapter()
        a.ready = lambda: True
        a.motion = Mock()
        a.motion.turn.side_effect = Nav2GoalError('TF unavailable for footprint')
        m = Mission.__new__(Mission)
        m.event, m.command = Mock(), Mock()
        m.pose, m.distance, m.nav2, m.transport = (0., 0., 0.), 5., True, a
        a.mission = m
        m.begin_spin('WALL_SURVEY')
        for now, angle in [(1., .5), (1.1, .6), (3., .7), (5., .8)]:
            m.advance_scan(angle, now)
        self.assertEqual(a.motion.turn.call_count, 3)
        self.assertAlmostEqual(a.motion.turn.call_args.args[0], math.tau - .8)
        self.assertEqual(m.state, 'WALL_SURVEY')
        self.assertEqual(m.event.call_args.args, ('scan_skipped',))
        m.begin_spin('WALL_SURVEY')
        a.motion.turn.side_effect = [Nav2GoalError('TF unavailable'), True]
        m.advance_scan(1., 6.)
        m.advance_scan(1.5, 8.)
        self.assertEqual(m.event.call_args.args, ('scan_finished',))

    def test_rust_scan_continues_after_an_intermediate_heading(self):
        a = self.adapter()
        a.ready = lambda: True
        a.motion = Mock(spec=RustBaseMotion)
        a.motion.yaw_tolerance = RustBaseMotion.yaw_tolerance
        a.motion.turn.return_value = True
        a.latest_pose = (1., 2., 0.)
        self.assertFalse(a.turn(4., 'scan'))
        a.motion.turn.assert_called_with(4., 'scan', a.latest_pose)
        self.assertTrue(a.turn(.08, 'scan'))
        self.assertTrue(a.turn(-1., 'face_marker'))

    def test_interior_explorer_uses_v1_camera_and_nav2_gate(self):
        adapter = self.adapter()
        adapter.args.interior_explorer = '/stack/explorer'
        adapter.args.interior_params = '/stack/team7.yaml'
        adapter.args.map_topic = '/slam/map'
        adapter.args.camera_info_topic = '/robot/rgb/camera_info'
        adapter.mission = NS(bounds=(0., 14., 0., 9.))
        adapter.ready = Mock(return_value=True)
        adapter.interior = Mock()
        with patch('ros_transport.subprocess.Popen') as start:
            adapter.start_exploration()
        adapter.interior.enable.assert_called_once_with(adapter.mission.bounds)
        command = start.call_args.args[0]
        self.assertEqual(command[:4], ['/stack/explorer', '--ros-args', '--params-file', '/stack/team7.yaml'])
        self.assertIn(f'nav_action:={EXPLORER_ACTION}', command)
        self.assertIn('coverage_map_topic:=/slam/map', command)
        self.assertIn('camera_info_topic:=/robot/rgb/camera_info', command)

    def test_validated_candidate_applies_and_clears_speed_limit(self):
        adapter = self.adapter()
        messages = []
        adapter.SpeedLimit = NS
        adapter.speed_limit_pub = NS(publish=messages.append)
        adapter.update_marker_speed_limit(9.0)
        with patch('ros_transport.time.monotonic', return_value=10.0):
            adapter.request_marker_slowdown()
        for now in (10.0, 10.5, 11.0, 12.5, 13.0):
            adapter.update_marker_speed_limit(now)
        self.assertEqual([(m.percentage, m.speed_limit) for m in messages],
                         [(True, 75.0), (True, 75.0), (True, 0.0)])

    def test_marker_approach_keeps_a_lower_limit_until_the_turn(self):
        adapter = self.adapter()
        messages = []
        adapter.SpeedLimit = NS
        adapter.speed_limit_pub = NS(publish=messages.append)
        adapter.mission = NS(state='VISIT_MARKER')
        adapter.update_marker_speed_limit(10.0)
        adapter.update_marker_speed_limit(15.0)
        adapter.mission.state = 'FACE_MARKER'
        adapter.update_marker_speed_limit(15.1)
        self.assertEqual([message.speed_limit for message in messages], [60.0, 60.0, 0.0])

    def test_marker_array_matches_the_native_viewer_and_keeps_visited_color(self):
        class Marker(NS):
            DELETEALL, ADD, TEXT_VIEW_FACING, SPHERE = 3, 0, 9, 2

            def __init__(self):
                super().__init__(header=NS(), pose=NS(position=NS(), orientation=NS()), scale=NS(), color=NS())

        adapter = self.adapter()
        adapter.Marker, adapter.MarkerArray = Marker, NS
        adapter.node = Mock()
        adapter.marker_pub = Mock()
        targets = {'8': dict(id=8, x=1, y=2, observations=1),
                   '19': dict(id=19, x=3, y=4, observations=2)}
        adapter.publish_markers(targets, {'19'})
        clear, candidate, label, confirmed, _ = adapter.marker_pub.publish.call_args.args[0].markers
        self.assertEqual(clear.action, clear.DELETEALL)
        self.assertEqual((candidate.ns, label.ns, label.text), ('target_tentative', 'target_tentative_label', 'ID 8? 1v'))
        self.assertEqual((confirmed.ns, confirmed.id), ('target_confirmed', 19))
        self.assertEqual((confirmed.color.r, confirmed.color.g, confirmed.color.b), (0.25, 0.65, 1.0))

    def test_navigation_uses_known_space_until_the_map_reaches_the_corner(self):
        adapter = self.adapter()
        adapter.ready = lambda: True
        adapter.motion = Mock()
        adapter.motion.navigate.side_effect = [False, True, True]
        grid = Grid()
        grid.origin = (0.0, 0.0)
        grid.log[0:20, 0:20] = -4
        grid.log[5:15, 47:55] = -4  # A disconnected patch around the destination.
        adapter.mission = NS(grid=grid, event=Mock())
        pose = (1.0, 1.0, 0.0)
        goal = (5.0, 1.0)

        self.assertFalse(adapter.navigate(goal, pose))
        intermediate, _ = adapter.motion.navigate.call_args.args
        self.assertTrue(1.4 < intermediate[0] < 2.0)
        grid.log[5:15, 19:48] = -4
        self.assertFalse(adapter.navigate(goal, pose))
        self.assertEqual(adapter.motion.navigate.call_args.args[0], intermediate)
        self.assertTrue(adapter.navigate(goal, (*intermediate, 0.0)))
        self.assertEqual(adapter.motion.navigate.call_args.args[0], goal)

    def test_navigation_waits_for_known_space_and_retries_rejected_goals(self):
        adapter = self.adapter()
        adapter.ready = lambda: True
        adapter.motion = Mock()
        grid = Mock()
        grid.reachable_goal.side_effect = [None, (2.0, 1.0), (2.0, 1.0)]
        adapter.mission = NS(grid=grid, event=Mock())
        adapter.motion.navigate.side_effect = [Nav2GoalError('first costmap'), True]
        goal = (2.0, 1.0)
        pose = (1.0, 1.0, 0.0)
        with patch('ros_transport.time.monotonic', side_effect=[10, 11, 12, 13]):
            self.assertFalse(adapter.navigate(goal, pose))
            adapter.motion.navigate.assert_not_called()
            self.assertFalse(adapter.navigate(goal, pose))
            self.assertFalse(adapter.navigate(goal, pose))
            self.assertTrue(adapter.navigate(goal, pose))
        self.assertEqual(adapter.motion.navigate.call_count, 2)
        self.assertEqual([call.args[0] for call in adapter.mission.event.call_args_list],
                         ['waiting_for_known_map', 'nav_goal_retry'])

    def test_wall_navigation_keeps_the_verified_waypoint(self):
        adapter = self.adapter()
        adapter.ready = Mock(return_value=True)
        adapter.motion = Mock()
        adapter.motion.navigate.return_value = True
        adapter.mission = NS(grid=Mock())
        goal, pose = (1.5, .8), (0., .8, 0.)
        self.assertTrue(adapter.navigate(goal, pose, direct=True))
        adapter.mission.grid.reachable_goal.assert_not_called()
        adapter.motion.navigate.assert_called_once_with(goal, pose)

    def test_wall_extension_tracks_the_new_direct_goal_without_resending_the_old_one(self):
        adapter = self.adapter()
        adapter.motion, adapter.mission = Mock(spec=RustBaseMotion), Mock()
        adapter.ready = Mock(return_value=True)
        current, goal, pose = (1.6, 0.), (2.6, 0.), (1., 0., 0.)
        adapter.nav_destination = current
        adapter.nav_step = (.8, 0.)
        self.assertFalse(adapter.extend_wall_goal(current, goal, pose))
        adapter.motion.extend_waypoint.assert_not_called()
        adapter.nav_step = current
        self.assertTrue(adapter.extend_wall_goal(current, goal, pose))
        adapter.motion.extend_waypoint.assert_called_once_with(current, goal, pose)
        adapter.motion.navigate.return_value = False
        self.assertFalse(adapter.navigate(goal, pose, direct=True))
        adapter.motion.navigate.assert_called_once_with(goal, pose)
        adapter.mission.grid.reachable_goal.assert_not_called()

    def test_navigation_recovers_after_more_than_two_failed_goals(self):
        adapter = self.adapter()
        adapter.ready = Mock(return_value=True)
        adapter.motion = Mock()
        adapter.motion.navigate.side_effect = [Nav2GoalError('action aborted')] * 3 + [True]
        adapter.mission = NS(event=Mock())
        goal, pose = (1.5, .8), (0., .8, 0.)
        with patch('ros_transport.time.monotonic', side_effect=[10, 12, 14, 23, 24]):
            for _ in range(4):
                self.assertFalse(adapter.navigate(goal, pose, direct=True))
            self.assertEqual(adapter.motion.navigate.call_count, 3)
            self.assertEqual(adapter.mission.event.call_args.kwargs['delay_s'], 10.0)
            adapter.ready.return_value = False
            self.assertFalse(adapter.navigate(goal, pose, direct=True))
            self.assertEqual(adapter.motion.navigate.call_count, 3)
            adapter.ready.return_value = True
            self.assertTrue(adapter.navigate(goal, pose, direct=True))
        self.assertEqual(adapter.nav_failures, 0)

    def test_marker_turn_retries_an_abort_before_reporting_success(self):
        adapter = self.adapter()
        adapter.ready = Mock(return_value=True)
        adapter.motion = Mock()
        adapter.motion.turn.side_effect = [Nav2GoalError('action aborted'), True]
        adapter.mission = NS(event=Mock())
        with patch('ros_transport.time.monotonic', return_value=10.):
            self.assertFalse(adapter.turn(.5, 'face_marker'))
        with patch('ros_transport.time.monotonic', return_value=11.):
            self.assertFalse(adapter.turn(.4, 'face_marker'))
        self.assertEqual(adapter.motion.turn.call_count, 1)
        with patch('ros_transport.time.monotonic', return_value=12.):
            self.assertTrue(adapter.turn(.3, 'face_marker'))
        adapter.motion.turn.assert_called_with(.3, 'face_marker')
        adapter.mission.event.assert_called_once_with('marker_turn_retry', error='action aborted')

    def test_camera_passes_real_calibration_and_tf(self):
        a=self.adapter();frame='camera_optical'
        a.info=NS(width=64,height=48,header=self.header(frame),k=[100.,0,32,0,100,24,0,0,1],d=[0.,0.,0.,0.,0.])
        a.latest_pose=(0,0,0);received=[];a.mission=NS(image_cb=received.append)
        T=np.eye(4);T[:3,3]=[2,3,1];a.lookup=lambda *args:T
        ok,data=cv2.imencode('.jpg',np.full((48,64,3),127,np.uint8));self.assertTrue(ok)
        a.image_cb(NS(header=self.header(frame),format='jpeg',data=data.tobytes()))
        self.assertEqual(len(received),1);self.assertEqual(received[0].intrinsics[0,0],100.)
        np.testing.assert_array_equal(received[0].camera_to_map,T)
        self.assertIn('camera',a.gate.fresh)

if __name__=='__main__':unittest.main()
