"""Real TurtleBot4 ROS 2 input adapter; no Gazebo dependency."""
import math,subprocess,threading,time
from copy import copy
from types import SimpleNamespace as NS
import cv2,numpy as np
from contact_map import BUMPER_ZONES, CONTACT_MAP_TOPIC, BumperMarks
from control import CommandGate,transform_matrix
from depth_input import DepthFrames, select_depth_topic
from interior_nav import EXPLORER_ACTION, InteriorNav
from nav2_motion import Nav2GoalError, Nav2Motion, RustBaseMotion
from visualization import MARKER_TOPIC

MARKER_SLOW_PERCENT = 75.0
MARKER_APPROACH_PERCENT = 60.0
MARKER_SLOW_HOLD = 2.5
NAV2_RUNNING_ODOM_TIMEOUT = 1.5

class ROSAdapter:
    def __init__(self,args):
        self.args=args;self.mission=None;self.gate=CommandGate();self.gate.execute=args.execute
        self.info=None;self.latest_scan=None;self.latest_pose=None;self.errors={};self.closed=False
        self.depth = DepthFrames()
        self.depth_topic = None
        self.interior = self.interior_process = None
        self.lock=threading.Lock();self.last_graph_check=0.;self.conflict=False;self.motion=None;self.nav2_ready=False
        self.next_pause_notice = 0.0
        self.pose_source_time = -math.inf
        self.speed_limit_pub = None
        self.slow_until = self.last_speed_limit = 0.0
        self.marker_speed_limit = 0.0
        self.nav_destination = self.nav_step = None
        self.next_nav_check = self.next_nav_notice = 0.0
        self.nav_failures = 0
        self.next_marker_turn = 0.0
        self.bumper_marks = BumperMarks()
        self.navigation_map_pub = None
        self.slam_map = None
        self.bump_until = 0.0
        self.last_bump_stamp = {}
        self.wall_contact = False
    def start(self,mission):
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from sensor_msgs.msg import LaserScan,CameraInfo,CompressedImage,Image
        from nav_msgs.msg import Odometry,OccupancyGrid
        from geometry_msgs.msg import Twist,TwistStamped
        from visualization_msgs.msg import Marker, MarkerArray
        from tf2_ros import Buffer,TransformListener
        self.rclpy=rclpy;self.mission=mission;self.node=Node('team7_robot_mission')
        self.tf=Buffer();self.listener=TransformListener(self.tf,self.node)
        if getattr(self.args,'nav2',False):
            motion_type = RustBaseMotion if self.args.rust_navigation else Nav2Motion
            self.motion = motion_type(self.node, self.args.map_frame)
            if not self.args.rust_navigation and self.args.interior_xy_tree:
                self.motion.waypoint_tree = str(self.args.interior_xy_tree)
            if mission is not None and self.args.interior_explorer:
                self.interior = InteriorNav(self.node, self.motion, self.ready, self.args.interior_xy_tree)
        self.Twist=Twist;self.TwistStamped=TwistStamped
        self.pub=self.node.create_publisher(TwistStamped if self.args.cmd_type=='stamped' else Twist,self.args.cmd_topic,10) if self.args.execute and self.motion is None else None
        self.node.create_subscription(LaserScan,self.args.scan_topic,self.scan_cb,qos_profile_sensor_data)
        self.node.create_subscription(Odometry,self.args.odom_topic,self.odom_cb,qos_profile_sensor_data)
        self.node.create_subscription(CameraInfo,self.args.camera_info_topic,self.info_cb,qos_profile_sensor_data)
        self.node.create_subscription(CompressedImage if self.args.image_topic.endswith('/compressed') else Image,self.args.image_topic,self.image_cb,qos_profile_sensor_data)
        map_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if mission is not None and (self.args.contact_map or self.args.interior_explorer):
            from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
            self.bump_type = HazardDetection.BUMP
            self.navigation_map_pub = self.node.create_publisher(OccupancyGrid, CONTACT_MAP_TOPIC, map_qos)
            self.node.create_subscription(HazardDetectionVector, '/hazard_detection', self.hazard_cb,
                                          qos_profile_sensor_data)
        self.node.create_subscription(OccupancyGrid,self.args.map_topic,self.map_cb,map_qos)
        if mission is not None:
            if self.args.depth_topic != 'off':
                self.subscribe_depth(Image, CameraInfo, qos_profile_sensor_data)
                if self.depth_topic is None:
                    self.depth_discovery = self.node.create_timer(
                        1.0, lambda: self.subscribe_depth(Image, CameraInfo, qos_profile_sensor_data),
                    )
            self.Marker, self.MarkerArray = Marker, MarkerArray
            self.marker_pub = self.node.create_publisher(MarkerArray, MARKER_TOPIC, map_qos)
            self.publish_markers({}, set())
            if self.motion is not None and self.args.marker_slowdown:
                from nav2_msgs.msg import SpeedLimit
                self.SpeedLimit = SpeedLimit
                self.speed_limit_pub = self.node.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.node.create_timer(.05,self.timer)
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()

    def subscribe_depth(self, image_type, info_type, qos):
        topic = self.args.depth_topic
        if topic == 'auto':
            topic = select_depth_topic(self.node.get_topic_names_and_types(), self.args.image_topic)
        if topic is None:
            return
        info_topic = self.args.depth_camera_info_topic or topic.rpartition('/')[0] + '/camera_info'
        self.node.create_subscription(image_type, topic, self.depth.add, qos)
        self.node.create_subscription(info_type, info_topic, self.depth_info_cb, qos)
        self.depth_topic = topic
        if hasattr(self, 'depth_discovery'):
            self.depth_discovery.cancel()
        self.node.get_logger().info(f'Optional ArUco depth input: {topic} ({info_topic})')

    def depth_info_cb(self, message):
        self.depth.info = message

    def error(self,key,exception):self.errors[key]=str(exception)
    def publish_markers(self, markers, visited):
        stamp = self.node.get_clock().now().to_msg()
        clear = self.Marker()
        clear.header.frame_id = self.args.map_frame
        clear.header.stamp = stamp
        clear.action = self.Marker.DELETEALL
        result = [clear]
        for key, target in markers.items():
            confirmed = target.get('confirmed', target['observations'] >= 2)
            namespace = 'target_confirmed' if confirmed else 'target_tentative'
            color = (0.25, 0.65, 1.0) if key in visited else (
                (0.15, 0.95, 0.30) if confirmed else (1.0, 0.70, 0.15))
            for label in (False, True):
                marker = self.Marker()
                marker.header.frame_id = self.args.map_frame
                marker.header.stamp = stamp
                marker.ns = namespace + '_label' if label else namespace
                marker.id = target['id']
                marker.action = self.Marker.ADD
                marker.type = self.Marker.TEXT_VIEW_FACING if label else self.Marker.SPHERE
                marker.pose.position.x = target['x']
                marker.pose.position.y = target['y']
                marker.pose.position.z = 0.32 if label else 0.12
                marker.pose.orientation.w = 1.0
                marker.scale.x = marker.scale.y = marker.scale.z = 0.20
                marker.color.r, marker.color.g, marker.color.b = color
                marker.color.a = 1.0
                if label:
                    marker.text = f"ID {target['id']}"
                    if not confirmed:
                        marker.text += f"? {target['observations']}v"
                result.append(marker)
        self.marker_pub.publish(self.MarkerArray(markers=result))

    def request_marker_slowdown(self):
        if self.speed_limit_pub is not None:
            self.slow_until = time.monotonic() + MARKER_SLOW_HOLD

    def update_marker_speed_limit(self, now):
        if self.speed_limit_pub is None:
            return
        limit = 0.0
        if not self.closed:
            if self.mission is not None and (self.mission.state == 'VISIT_MARKER'
                                             or getattr(self.mission, 'marker_key', None) is not None):
                limit = MARKER_APPROACH_PERCENT
            elif now < self.slow_until:
                limit = MARKER_SLOW_PERCENT
        if limit != self.marker_speed_limit or (limit and now - self.last_speed_limit >= 1.0):
            message = self.SpeedLimit(percentage=True, speed_limit=limit)
            self.speed_limit_pub.publish(message)
            self.marker_speed_limit, self.last_speed_limit = limit, now

    def age(self,header):
        then=header.stamp.sec+header.stamp.nanosec*1e-9
        now=self.node.get_clock().now().nanoseconds*1e-9
        return now-then
    def lookup(self,target,source,stamp=None):
        from rclpy.time import Time
        at=Time.from_msg(stamp) if stamp is not None else Time()
        tf=self.tf.lookup_transform(target,source,at)
        matrix = transform_matrix(tf.transform.translation, tf.transform.rotation)
        if stamp is None:
            age = self.age(tf.header)
            if not -.2 <= age <= 2.:
                raise ValueError('TF is stale or dated in the future')
            if (target, source) == (self.args.map_frame, self.args.base_frame):
                self.pose_source_time = time.monotonic() - max(age, 0.)
        return matrix
    def info_cb(self,m):
        if m.width and m.height and len(m.k)==9 and m.k[0]>0 and np.isfinite(m.k).all() and np.isfinite(m.d).all():
            if m.distortion_model not in ('plumb_bob','rational_polynomial',''):self.error('camera_info','Unsupported distortion model');return
            self.info=m
    def nav2_running(self):
        return self.motion is not None and self.mission is not None and self.mission.first_sim_time is not None

    def odom_timeout(self):
        return NAV2_RUNNING_ODOM_TIMEOUT if self.nav2_running() else .6

    def odom_cb(self,m):
        age = self.age(m.header)
        if -.2 <= age < self.odom_timeout() and np.isfinite([m.pose.pose.position.x, m.pose.pose.position.y]).all():
            # Age a Nav2 sample from its stamp, including time spent in transit.
            received = time.monotonic()
            if self.motion is not None:
                received -= max(age, 0.)
            self.gate.fresh['odom'] = max(received, self.gate.fresh.get('odom', -math.inf))
            self.errors.pop('odom', None)
        else:
            self.error('odom', f'Invalid or out-of-date odometry (message age {age:.3f} s)')
    def map_cb(self,m):
        try:
            if m.header.frame_id!=self.args.map_frame:raise ValueError('Map frame differs from --map-frame')
            # A latched map may retain its last scan stamp while the robot is stationary.
            # Use receipt freshness for maps; dynamic sensor and TF stamps remain checked.
            w,h=m.info.width,m.info.height
            if not(0<w<=1600 and 0<h<=1600 and .01<=m.info.resolution<=1):raise ValueError('Invalid map geometry')
            q=m.info.origin.orientation
            if not np.isfinite([q.x,q.y,q.z,q.w]).all() or abs(q.x)+abs(q.y)+abs(q.z)>.001 or abs(abs(q.w)-1)>.001:raise ValueError('Rotated occupancy grid unsupported')
            if not np.isfinite([m.info.origin.position.x,m.info.origin.position.y,m.info.resolution]).all():raise ValueError('Invalid map origin')
            data=np.array(m.data,dtype=np.int16).reshape(h,w)
            if np.any((data < -1)|(data>100)):raise ValueError('Invalid occupancy value')
            self.slam_map = m, data
            self.update_navigation_map()
            self.gate.fresh['map']=time.monotonic();self.errors.pop('map',None)
        except Exception as e:self.error('map',e)

    def update_navigation_map(self):
        if self.slam_map is None:
            return
        message, raw = self.slam_map
        origin = message.info.origin.position
        xy = origin.x, origin.y
        resolution = message.info.resolution
        data = raw
        output = message
        if self.bumper_marks.points:
            data = raw.copy()
            self.bumper_marks.stamp(data, xy, resolution)
            output = copy(message)
            output.data = data.ravel().tolist()
        if self.navigation_map_pub is not None:
            self.navigation_map_pub.publish(output)
        if self.mission is not None:
            from mission import Grid
            h, w = data.shape
            grid = Grid()
            grid.n, grid.size, grid.res, grid.origin = max(w, h), (w, h), resolution, xy
            grid.clearance = .189  # Match the TurtleBot4 footprint in bringup.
            grid.log = np.zeros((grid.n, grid.n), np.float32)
            log = grid.log[:h, :w]
            log[(data >= 0) & (data < 50)] = -4
            log[data >= 65] = 4
            self.mission.grid = grid

    def hazard_cb(self, message):
        if self.closed:
            return
        for detection in message.detections:
            zone = detection.header.frame_id.lstrip('/')
            if detection.type != self.bump_type or zone not in BUMPER_ZONES:
                continue
            header = detection.header
            stamp = header.stamp.sec, header.stamp.nanosec
            if stamp <= self.last_bump_stamp.get(zone, (-1, 0)) or not -.2 <= self.age(header) < 1.:
                continue
            self.last_bump_stamp[zone] = stamp
            with self.lock:
                self.bump_until = time.monotonic() + .7
                self.wall_contact = True
            self.motion.cancel()
            if self.interior is not None:
                self.interior.pause()
            try:
                transform = self.lookup(self.args.map_frame, self.args.base_frame, header.stamp)
            except Exception:
                try:
                    transform = self.lookup(self.args.map_frame, self.args.base_frame)
                except Exception as error:
                    self.mission.event('bumper_pose_unavailable', zone=zone, error=str(error))
                    continue
            pose = (float(transform[0, 3]), float(transform[1, 3]),
                    math.atan2(transform[1, 0], transform[0, 0]))
            point = self.bumper_marks.add(pose, zone)
            self.update_navigation_map()
            self.mission.event('bumper_obstacle', zone=zone, robot_xy=pose[:2], obstacle=point)

    def consume_wall_contact(self):
        with self.lock:
            if time.monotonic() < self.bump_until:
                return False
            contact, self.wall_contact = self.wall_contact, False
            return contact
    def scan_cb(self,m):
        try:
            if not(-.2<=self.age(m.header)<.6):raise ValueError('Stale/future lidar scan')
            if len(m.ranges)<30 or not math.isfinite(m.angle_min) or not math.isfinite(m.angle_increment) or m.angle_increment<=0:raise ValueError('Invalid scan')
            T=self.lookup(self.args.base_frame,m.header.frame_id,m.header.stamp)
            ranges=np.array(m.ranges,dtype=float);a=m.angle_min+np.arange(len(ranges))*m.angle_increment
            valid=np.isfinite(ranges)&(ranges>=m.range_min)&(ranges<=m.range_max)
            if np.count_nonzero(valid)<10:raise ValueError('Insufficient valid scan returns')
            local=np.vstack((ranges[valid]*np.cos(a[valid]),ranges[valid]*np.sin(a[valid]),np.zeros(valid.sum())))
            points=T[:3,:3]@local+T[:3,3:4]
            angles=np.arctan2(points[1],points[0]);distance=np.hypot(points[0],points[1])
            n=720;bins=np.clip(((angles+math.pi)/(2*math.pi)*n).astype(int),0,n-1)
            output=np.full(n,np.inf);np.minimum.at(output,bins,distance)
            # Unknown/no-return bins stay +inf; direct motion gate only trusts actual returns.
            self.gate.clearance=float(distance.min())
            front=distance[np.abs(angles)<.55];self.gate.front=float(front.min()) if len(front) else 0.
            self.latest_scan=NS(ranges=output.tolist(),angle_min=-math.pi,angle_step=2*math.pi/n,range_min=.05,range_max=float(m.range_max),
                                wall_beams=(np.flatnonzero(valid), points[:2].T, len(ranges), m.angle_increment))
            self.gate.fresh['scan']=time.monotonic();self.errors.pop('scan',None)
        except Exception as e:self.gate.front=0.;self.gate.clearance=0.;self.error('scan',e)
    def image_cb(self,m):
        try:
            if self.info is None:raise ValueError('Waiting for camera calibration')
            if not(-.2<=self.age(m.header)<2):raise ValueError('Stale/future camera image')
            if hasattr(m,'format'):
                bgr=cv2.imdecode(np.frombuffer(bytes(m.data),np.uint8),cv2.IMREAD_COLOR)
                if bgr is None:raise ValueError('Cannot decode camera JPEG')
                rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
            else:
                if m.encoding not in ('rgb8','bgr8','mono8'):raise ValueError('Unsupported image encoding')
                raw=np.frombuffer(bytes(m.data),np.uint8).reshape(m.height,m.step)
                if m.encoding=='mono8':rgb=cv2.cvtColor(raw[:,:m.width],cv2.COLOR_GRAY2RGB)
                else:
                    rgb=raw[:,:m.width*3].reshape(m.height,m.width,3)
                    if m.encoding=='bgr8':rgb=cv2.cvtColor(rgb,cv2.COLOR_BGR2RGB)
            info=self.info
            if rgb.shape[:2]!=(info.height,info.width):raise ValueError('Camera image/calibration size mismatch')
            optical=self.args.optical_frame or info.header.frame_id
            if not optical or (m.header.frame_id and m.header.frame_id!=optical):raise ValueError('Image frame is not the calibrated optical frame')
            T=self.lookup(self.args.map_frame,optical,m.header.stamp)
            self.gate.fresh['camera']=time.monotonic();self.errors.pop('camera',None)
            if self.mission and self.latest_pose:
                rgb=np.ascontiguousarray(rgb);normalized=NS(height=rgb.shape[0],width=rgb.shape[1],step=rgb.shape[1]*3,data=rgb.tobytes(),
                    header=NS(stamp=NS(sec=m.header.stamp.sec,nsec=m.header.stamp.nanosec)),
                    intrinsics=np.array(info.k,dtype=float).reshape(3,3),distortion=np.array(info.d,dtype=float),camera_to_map=T)
                if self.depth_topic:
                    try:
                        normalized.depth = self.depth.match(
                            m.header, info, optical,
                            rectified='image_rect' in self.depth_topic.rsplit('/', 1)[-1],
                        )
                        self.errors.pop('depth', None)
                    except (TypeError, ValueError) as error:
                        self.error('depth', error)
                self.mission.image_cb(normalized)
        except Exception as e:
            self.error('camera', e)
            missed = getattr(self.mission, 'image_missed', None)
            if missed is not None:
                missed(m)
    def readiness_blockers(self):
        now = time.monotonic()
        blockers = {}
        for key, limit in (('scan', .6), ('odom', self.odom_timeout()), ('tf', .6), ('map', 15), ('camera', 2)):
            last = self.gate.fresh.get(key)
            if last is None:
                blockers[key] = self.errors.get(key, 'No valid message received')
            elif now - last >= limit:
                # The mission follows map -> base TF, including when raw odometry is delayed.
                if key == 'odom' and self.nav2_running() and now - self.pose_source_time < .6:
                    continue
                blockers[key] = self.errors.get(key, f'Last valid update was {now - last:.2f} s ago')
        if self.motion is not None and (not self.nav2_ready or self.conflict):
            blockers['nav2'] = self.errors.get('nav2', 'Waiting for Nav2 actions and velocity_guard')
        elif self.conflict:
            blockers['cmd'] = self.errors.get('cmd', 'Velocity command topic conflict')
        return blockers

    def ready(self):
        return time.monotonic() >= self.bump_until and not self.readiness_blockers()
    def timer(self):
        try:
            T=self.lookup(self.args.map_frame,self.args.base_frame)
            theta=math.atan2(T[1,0],T[0,0]);self.latest_pose=(float(T[0,3]),float(T[1,3]),theta)
            self.gate.fresh['tf']=time.monotonic();self.errors.pop('tf',None)
            if self.mission and self.latest_scan and self.ready():
                ns=self.node.get_clock().now().nanoseconds
                pose=NS(position=NS(x=self.latest_pose[0],y=self.latest_pose[1]),orientation=NS(w=math.cos(theta/2),x=0.,y=0.,z=math.sin(theta/2)))
                self.mission.odom_cb(NS(pose=pose,header=NS(stamp=NS(sec=ns//10**9,nsec=ns%10**9))))
                self.mission.scan_cb(self.latest_scan)
            if time.monotonic()-self.last_graph_check>1:
                self.last_graph_check=time.monotonic()
                if self.motion is not None:
                    guards=self.node.get_publishers_info_by_topic('/cmd_vel')
                    self.nav2_ready = self.motion.ready() and len(guards) == 1 and guards[0].node_name == 'velocity_guard'
                    self.conflict = len(guards) > 1 or any(p.node_name != 'velocity_guard' for p in guards)
                    if self.conflict:
                        publishers = ', '.join(f'{p.node_namespace.rstrip("/")}/{p.node_name}' for p in guards)
                        self.error('nav2', f'Conflicting /cmd_vel publishers: {publishers}')
                    elif not guards:
                        self.error('nav2', 'No velocity_guard publisher on /cmd_vel')
                    elif not self.nav2_ready:
                        self.error('nav2', self.motion.waiting_for)
                    else:
                        self.errors.pop('nav2',None)
                else:
                    names=self.node.get_publishers_info_by_topic(self.args.cmd_topic)
                    self.conflict=any(n.node_name!=self.node.get_name() for n in names)
                    if self.conflict:self.error('cmd','Another publisher owns command topic')
                    types=dict(self.node.get_topic_names_and_types()).get(self.args.cmd_topic,[])
                    expected='geometry_msgs/msg/TwistStamped' if self.args.cmd_type=='stamped' else 'geometry_msgs/msg/Twist'
                    if any(t!=expected for t in types):self.conflict=True;self.error('cmd','Command message type mismatch')
        except Exception as e:self.gate.fresh.pop('tf',None);self.error('tf',e)
        blockers = self.readiness_blockers() if self.motion is not None else {}
        if blockers:
            self.motion.cancel()
            if self.interior is not None:
                self.interior.pause()
            if self.mission is not None and self.mission.first_sim_time is not None:
                now = time.monotonic()
                if now >= self.next_pause_notice:
                    details = ', '.join(f'{key} ({reason})' for key, reason in blockers.items())
                    self.node.get_logger().warn(f'Navigation paused, waiting for {details}')
                    self.next_pause_notice = now + 5.0
        if not self.closed:
            self.update_marker_speed_limit(time.monotonic())
        if self.pub:
            v,w=self.gate.output() if not self.conflict else (0.,0.)
            self.emit(v,w)
    def emit(self,v,w):
        if self.args.cmd_type=='stamped':
            msg=self.TwistStamped();msg.header.stamp=self.node.get_clock().now().to_msg();msg.header.frame_id=self.args.base_frame;twist=msg.twist
        else:msg=self.Twist();twist=msg
        twist.linear.x=v;twist.angular.z=w;self.pub.publish(msg)
    def publish(self,v,w):
        if self.motion is None:
            self.gate.propose(v,w)
        else:
            self.nav_step = None
            self.motion.cancel()
            if self.interior is not None:
                self.interior.pause()

    def start_exploration(self):
        if not self.ready():
            return
        self.interior.enable(self.mission.bounds)
        if self.interior_process is None:
            self.interior_process = subprocess.Popen([
                str(self.args.interior_explorer), '--ros-args', '--params-file', str(self.args.interior_params),
                '-p', f'nav_action:={EXPLORER_ACTION}', '-p', f'map_frame:={self.args.map_frame}',
                '-p', f'base_frame:={self.args.base_frame}', '-p',
                f'coverage_map_topic:={CONTACT_MAP_TOPIC if self.navigation_map_pub else self.args.map_topic}',
                '-p', f'camera_info_topic:={self.args.camera_info_topic}',
            ], stdin=subprocess.DEVNULL)
        elif self.interior_process.poll() is not None:
            raise RuntimeError(f'rust_base explorer exited with status {self.interior_process.returncode}')

    def stop_exploration(self):
        if not self.interior.stop():
            return False
        if self.interior_process is not None and self.interior_process.poll() is None:
            self.interior_process.terminate()
        return True
    def extend_wall_goal(self, current, goal, pose):
        if not self.ready() or current != self.nav_step or current != self.nav_destination:
            return False
        if not self.motion.extend_waypoint(current, goal, pose):
            return False
        self.nav_destination = self.nav_step = goal
        self.nav_failures = 0
        return True

    def navigate(self,goal,pose,*,direct=False,retry=True):
        if not self.ready():
            return False
        if goal != self.nav_destination:
            self.nav_destination = goal
            self.nav_step = None
            self.next_nav_check = self.next_nav_notice = 0.0
            self.nav_failures = 0

        now = time.monotonic()
        if self.nav_step is None:
            if now < self.next_nav_check:
                return False
            self.next_nav_check = now + 1.0
            # The wall survey verifies the straight route before each call.
            # Keep that goal instead of replacing it with a map-wide detour.
            self.nav_step = goal if direct else self.mission.grid.reachable_goal(pose[:2], goal)
            if self.nav_step is None:
                if now >= self.next_nav_notice:
                    self.mission.event('waiting_for_known_map', goal=goal)
                    self.next_nav_notice = now + 5.0
                return False
            if self.nav_step != goal:
                self.mission.event('known_map_step', goal=goal, waypoint=self.nav_step)

        try:
            reached = self.motion.navigate(self.nav_step, pose)
        except Nav2GoalError as error:
            if not retry:
                self.nav_step = None
                raise
            self.nav_failures += 1
            delay = 2.0 if self.nav_failures <= 2 else 10.0
            self.mission.event('nav_goal_retry', goal=self.nav_step, retry=self.nav_failures,
                               delay_s=delay, error=str(error))
            self.nav_step = None
            self.next_nav_check = now + delay
            return False
        if not reached:
            return False
        complete = self.nav_step == goal
        self.nav_step = None
        self.next_nav_check = 0.0
        self.nav_failures = 0
        return complete
    def turn(self,angle,purpose):
        if not self.ready():
            return False
        if purpose == 'face_marker' and time.monotonic() < self.next_marker_turn:
            return False
        try:
            if isinstance(self.motion, RustBaseMotion):
                reached = self.motion.turn(angle, purpose, self.latest_pose)
                # A completed intermediate heading is not the end of the full sweep.
                return reached and (purpose != 'scan' or angle <= self.motion.yaw_tolerance)
            return self.motion.turn(angle, purpose)
        except Nav2GoalError as error:
            if purpose == 'scan':
                self.mission.event('scan_turn_failed', error=str(error))
                return None  # A finished, unsuccessful action. False means still pending.
            if purpose == 'face_marker':
                self.next_marker_turn = time.monotonic() + 2.0
                self.mission.event('marker_turn_retry', error=str(error))
                return False
            if purpose != 'wall_map_refresh':
                raise
            self.mission.event('wall_map_refresh_failed', error=str(error))
            return None
    def close(self):
        if self.closed:return
        self.closed=True;self.gate.execute=False
        if self.interior is not None:
            self.interior.close()
        if self.interior_process is not None and self.interior_process.poll() is None:
            self.interior_process.terminate()
            try:
                self.interior_process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.interior_process.kill()
                self.interior_process.wait()
        if self.motion is not None:self.motion.close()
        if getattr(self,'pub',None):
            for _ in range(3):self.emit(0.,0.);time.sleep(.05)
        if hasattr(self,'executor'):
            self.executor.shutdown(timeout_sec=2);self.thread.join(timeout=2)
        self.update_marker_speed_limit(time.monotonic())
        if hasattr(self,'node'):self.node.destroy_node()
