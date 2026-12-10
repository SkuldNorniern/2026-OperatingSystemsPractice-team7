"""ROS-free Gazebo perimeter mapping mission. Sensor input only; no world-pose lookup."""
import argparse,hashlib,heapq,json,math,signal,threading,time
from copy import copy
from pathlib import Path
import cv2
import numpy as np
from rust_detector import RustDetector
from contour_survey import ContourSurvey

ROOT=Path(__file__).resolve().parent
TAU=2*math.pi

def wrap(a):return (a+math.pi)%TAU-math.pi

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def stamp(m):return m.header.stamp.sec+m.header.stamp.nsec*1e-9

class Grid:
    def __init__(self):
        self.res=.1;self.origin=(-25.,-25.);self.n=600
        self.size = (self.n, self.n)
        self.clearance = None
        self.version = 0
        self.log=np.zeros((self.n,self.n),np.float32)
    def cell(self,x,y):return (math.floor((x-self.origin[0])/self.res),math.floor((y-self.origin[1])/self.res))
    def xy(self,c):return (self.origin[0]+(c[0]+.5)*self.res,self.origin[1]+(c[1]+.5)*self.res)
    def update(self,scan,pose):
        x,y,a=pose; start=self.cell(x,y)
        for i in range(0,len(scan.ranges),2):
            r=scan.ranges[i];hit=math.isfinite(r) and scan.range_min<r<scan.range_max-.03
            if math.isnan(r) or r<scan.range_min:continue
            r=min(r,scan.range_max);theta=a+scan.angle_min+i*scan.angle_step
            end=self.cell(x+r*math.cos(theta),y+r*math.sin(theta))
            count=max(abs(end[0]-start[0]),abs(end[1]-start[1]),1)
            xs=np.rint(np.linspace(start[0],end[0],count+1)).astype(int)
            ys=np.rint(np.linspace(start[1],end[1],count+1)).astype(int)
            mask=(xs>=0)&(xs<self.n)&(ys>=0)&(ys<self.n);xs,ys=xs[mask],ys[mask]
            if len(xs):
                self.log[ys[:-1],xs[:-1]]-=.2
                if hit:self.log[ys[-1],xs[-1]]+=.9
        np.clip(self.log,-4,4,out=self.log)
        self.version += 1
    def blocked(self):
        footprint = np.ones((9, 9), np.uint8)
        if self.clearance is not None:
            cells = math.ceil(self.clearance / self.res)
            offsets = np.arange(-cells, cells + 1) * self.res
            footprint = (np.hypot(offsets[:, None], offsets) <= self.clearance).astype(np.uint8)
        return cv2.dilate((self.log > 1).astype(np.uint8), footprint).astype(bool)
    def contains(self, cell):
        return 0 <= cell[0] < self.size[0] and 0 <= cell[1] < self.size[1]

    def cell_status(self, point):
        x, y = self.cell(*point)
        if not self.contains((x, y)):
            return 'outside_map'
        if self.log[y, x] > 1:
            return 'occupied'
        return 'free' if self.log[y, x] < -.4 else 'unknown'

    def extent(self):
        x, y = self.origin
        w, h = self.size
        return [x, y, x + self.res * w, y + self.res * h]

    def reachable_goal(self, start, goal, *, minimum_progress=.40):
        """Pick the destination or a closer waypoint in connected, observed free space."""
        sx, sy = self.cell(*start)
        gx, gy = self.cell(*goal)
        if not self.contains((sx, sy)):
            return None
        blocked = self.blocked()
        free = (self.log < -.4) & ~blocked
        if not free[sy, sx]:
            if blocked[sy, sx] or not any(self.contains((x, y)) and free[y, x]
                                          for x, y in ((sx-1, sy), (sx+1, sy), (sx, sy-1), (sx, sy+1))):
                return None
            # SLAM can leave the chassis cell unobserved. Connect that one cell
            # to adjacent measured free space without opening other unknown cells.
            free[sy, sx] = True
        reachable = free.astype(np.uint8)
        cv2.floodFill(reachable, None, (sx, sy), 2, flags=4)
        if self.contains((gx, gy)) and self.log[gy, gx] < -.4 and reachable[gy, gx] == 2:
            return goal

        # Leave space for the robot footprint at an intermediate waypoint.
        radius = math.ceil(.20 / self.res)
        footprint = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))
        safe = cv2.erode((reachable == 2).astype(np.uint8), footprint,
                         borderType=cv2.BORDER_CONSTANT, borderValue=0)
        rows, cols = np.nonzero(safe)
        if not len(rows):
            return None
        xs, ys = self.xy((cols, rows))
        distances = np.hypot(xs - goal[0], ys - goal[1])
        index = int(np.argmin(distances))
        if distances[index] > math.dist(start, goal) - minimum_progress:
            return None
        return float(xs[index]), float(ys[index])

    def plan(self,start,goal,bounds,known_only=False):
        a,b=self.cell(*start),self.cell(*goal);occ=self.blocked()
        if known_only:occ |= self.log>=-.4
        if not all(0<=v<self.n for v in (*a,*b)):return []
        if occ[b[1],b[0]]:return []
        todo=[(0,a)];cost={a:0};prev={}
        while todo:
            _,p=heapq.heappop(todo)
            if p==b:
                path=[p]
                while p!=a:p=prev[p];path.append(p)
                return [self.xy(c) for c in path[::-1]]
            for dx,dy in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]:
                q=(p[0]+dx,p[1]+dy)
                if not (0<=q[0]<self.n and 0<=q[1]<self.n):continue
                if occ[q[1],q[0]]:continue
                if dx and dy and (occ[p[1],q[0]] or occ[q[1],p[0]]):continue
                x,y=self.xy(q)
                if bounds and not(bounds[0]+.35<x<bounds[1]-.35 and bounds[2]+.35<y<bounds[3]-.35):continue
                c=cost[p]+math.hypot(dx,dy)
                if c<cost.get(q,1e20):
                    cost[q]=c;prev[q]=p;heapq.heappush(todo,(c+math.hypot(q[0]-b[0],q[1]-b[1]),q))
        return []
    def save(self,out):
        image=np.full_like(self.log,205,dtype=np.uint8);image[self.log<-.4]=254;image[self.log>1]=0
        cv2.imwrite(str(out/'map.pgm'),np.flipud(image))
        (out/'map.yaml').write_text(f'image: map.pgm\nresolution: {self.res}\norigin: [{self.origin[0]}, {self.origin[1]}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')

def overlaps_qr(corners, qr_polygons):
    """Disregard ArUco candidates inside a verified QR symbol."""
    quad = np.ascontiguousarray(corners.reshape(4, 2), dtype=np.float32)
    area = cv2.contourArea(quad)
    if area <= 0:
        return False
    for polygon in qr_polygons:
        overlap, _ = cv2.intersectConvexConvex(quad, polygon)
        if overlap >= 0.5 * area:
            return True
    return False


class Mission:
    def __init__(self,args,transport=None):
        self.version='v1'
        self.args=args;self.cfg=getattr(args,'config',None) or json.loads((ROOT/'config.json').read_text())
        self.frame=getattr(args,'map_frame','gazebo_world')
        self.external_map=getattr(args,'external_map',False)
        self.out=Path(getattr(args,'output_dir',ROOT/'runs'))/(time.strftime('%Y%m%d-%H%M%S')+'-'+self.version);self.out.mkdir(parents=True)
        (self.out/'run_info.json').write_text(json.dumps({'version':self.version,'world_sha256':hashlib.sha256((ROOT/'track1_native.sdf').read_bytes()).hexdigest() if not self.external_map else None,'config':self.cfg,'max_sim_seconds':getattr(args,'max_sim_seconds',600)},indent=2))
        self.events=(self.out/'events.jsonl').open('w');self.lock=threading.Lock()
        # Markers are detected on a worker thread for every camera frame; the
        # control tick reads them under this lock.
        self.marker_lock = threading.RLock()
        self.event_lock = threading.Lock()
        self.image_ready = threading.Event()
        self.detecting = True
        self.last_snapshot = -100.
        self.last_map_scan = None
        self.pose=None;self.scan=None;self.image=None;self.odom_seen=0;self.scan_seen=0
        self.odom_t=0.;self.grid=Grid();self.markers={};self.visited=set();self.running=True
        self.allowed_ids = {str(i) for i in self.cfg.get('marker_ids', []) or self.cfg['marker_sizes']}
        self.detector=RustDetector(self.cfg['dictionary'], allow_correction=bool(self.allowed_ids))
        self.qr_detector = cv2.QRCodeDetector()
        self.expected_targets = self.cfg.get('expected_targets', len(self.cfg['marker_sizes']))
        # Sightings of one ID that agree within 1 m before the robot drives to it.
        self.confirm_observations = int(self.cfg.get('marker_confirm_observations', 3))
        self.resume = None
        self.patrol_route = ()
        self.total_distance=0.;self.total_rotation=0.;self.first_sim_time=None
        if transport is None:
            from gazebo_transport import GazeboTransport
            transport=GazeboTransport()
        self.transport=transport
        self.nav2=getattr(args,'nav2',False)
        self.interior_exploration = bool(getattr(args, 'interior_explorer', None))
        self.wall_survey = (ContourSurvey(self.cfg['wall_standoff'], min_clearance=self.cfg.get('wall_min_clearance', .35))
                            if self.interior_exploration else None)
        self.wall_step = self.wall_face = None
        self.wall_turns = []
        self.next_wall_plan = self.wall_goal_since = 0.0
        self.wall_wait_since = None
        self.wall_rescan_position = None
        self.state='WAIT_SENSORS';self.bounds=None;self.route=[];self.goal=None;self.path=[]
        self.last_pose=None;self.distance=0.;self.spin_total=0.;self.last_yaw=None;self.after_spin='PATROL'
        self.last_plan=-100;self.last_map=-100;self.last_save=-100;self.last_image=-100;self.status='running'
        self.start_wall=time.monotonic();self.last_msg=time.monotonic();self.wait_print=0;self.blocked_since=None
        self.transport.start(self)
        self.event('start',output=str(self.out),detector='rust_base/tb4_aruco',version=self.version)
    def event(self,event,**data):
        row={'event':event,'sim_time':self.odom_t,'version':self.version,**data}
        with self.event_lock:
            print(json.dumps(row),flush=True)
            self.events.write(json.dumps(row)+'\n');self.events.flush()
    def odom_cb(self,m):
        with self.lock:self.pose=(m.pose.position.x,m.pose.position.y,yaw(m.pose.orientation));self.odom_t=stamp(m);self.odom_seen=time.monotonic()
    def scan_cb(self,m):
        with self.lock:self.scan=m;self.scan_seen=time.monotonic()
    def image_cb(self,m):
        with self.lock:self.image=(m,self.pose)
        self.image_ready.set()
    def command(self,v=0,w=0):
        self.transport.publish(v,w)
    def show_markers(self):
        publish = getattr(self.transport, 'publish_markers', None)
        if publish is not None:
            with self.marker_lock:
                publish(dict(self.markers), set(self.visited))

    def save(self):
        self.grid.save(self.out)
        with self.marker_lock:
            snapshot = json.dumps({'frame':self.frame,'dictionary':self.cfg['dictionary'],'markers':self.markers,'visited':sorted(self.visited)},indent=2)
        (self.out/'markers.json').write_text(snapshot)
        (self.out/'status.json').write_text(json.dumps({'state':self.state,'status':self.status,'pose':self.pose,'bounds':self.bounds,'version':self.version,'distance_m':self.total_distance,'rotation_rad':self.total_rotation,'elapsed_sim_seconds':self.odom_t-(self.first_sim_time if self.first_sim_time is not None else self.odom_t),'known_map_cells':int(np.count_nonzero(np.abs(self.grid.log)>.4))},indent=2))
    def detect(self,pair):
        if not pair or pair[1] is None:return
        m,pose=pair
        if stamp(m)<=self.last_image:return
        self.last_image=stamp(m)
        if len(m.data)<m.height*m.step:return
        rgb=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
        gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
        now = time.monotonic()
        if now - self.last_snapshot >= 1.:
            self.last_snapshot = now  # A debug snapshot; writing every frame would cost detection rate.
            cv2.imwrite(str(self.out/'camera_latest.jpg'),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
        corners,ids,_=self.detector.detectMarkers(gray)
        if ids is None:return
        # Finder-like squares alone can be false positives in a room with several
        # ArUco tags. Mask only verified QR polygons; their payload is discarded.
        has_qr, decoded, qr_corners, _ = self.qr_detector.detectAndDecodeMulti(gray)
        qr_polygons = [cv2.convexHull(p) for value, p in zip(decoded, qr_corners) if value] if has_qr else []
        with self.marker_lock:
            self.record_markers(m, pose, ids, corners, qr_polygons)

    def detection_loop(self):
        """Run the detector on every new camera frame, apart from the control tick."""
        while self.detecting:
            if not self.image_ready.wait(.2):
                continue
            self.image_ready.clear()
            with self.lock:
                pair = self.image
            try:
                self.detect(pair)
            except Exception as error:
                self.event('detection_error', error=str(error))

    def record_markers(self, m, pose, ids, corners, qr_polygons):
        updated = False
        frame_ids = set()
        f=m.width/(2*math.tan(1.2/2));K=getattr(m,'intrinsics',np.array([[f,0,m.width/2],[0,f,m.height/2],[0,0,1]],np.float64))
        D=getattr(m,'distortion',None)
        depth = getattr(m, 'depth', None)
        for mid,c in zip(ids.flatten(),corners):
            if (self.allowed_ids and str(mid) not in self.allowed_ids) or mid in frame_ids or overlaps_qr(c, qr_polygons):
                continue
            size=self.cfg['marker_sizes'].get(str(mid),self.cfg.get('default_marker_size'))
            if size is None:continue
            edges=np.linalg.norm(np.roll(c.reshape(4,2),-1,axis=0)-c.reshape(4,2),axis=1)
            if min(edges)<18 or max(edges)/min(edges)>3:continue
            s=size/2;obj=np.array([[-s,s,0],[s,s,0],[s,-s,0],[-s,-s,0]],np.float32)
            ok,rv,tv=cv2.solvePnP(obj,c.reshape(4,2),K,D,flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok or tv[2,0]<=0:continue
            projected,_=cv2.projectPoints(obj,rv,tv,K,D)
            if np.mean(np.linalg.norm(projected.reshape(4,2)-c.reshape(4,2),axis=1))>1.5:continue
            refined = depth.refine_translation(tv) if depth is not None else None
            if refined is not None:
                tv = refined
            R,_=cv2.Rodrigues(rv);n=R[:,2]
            if np.dot(n,-tv[:,0])<0:n=-n
            if hasattr(m,'camera_to_map'):
                T=m.camera_to_map;point=T[:3,:3]@tv[:,0]+T[:3,3];normal=T[:3,:3]@n
                mx,my=map(float,point[:2]);nx,ny=float(normal[0]),float(normal[1])
            else:
                # Sim camera optical (right,down,forward) -> robot (forward,left,up).
                dx,dy=float(tv[2,0])+.13,-float(tv[0,0]);ca,sa=math.cos(pose[2]),math.sin(pose[2])
                mx,my=pose[0]+ca*dx-sa*dy,pose[1]+sa*dx+ca*dy
                nx,ny=ca*n[2]+sa*n[0],sa*n[2]-ca*n[0]
            norm=math.hypot(nx,ny)
            if norm<.5:continue
            nx,ny=nx/norm,ny/norm
            if self.bounds and not(self.bounds[0]-.2<mx<self.bounds[1]+.2 and self.bounds[2]-.2<my<self.bounds[3]+.2):continue
            old=self.markers.get(str(mid));count=1
            if old:
                if math.hypot(mx-old['x'],my-old['y'])>1:continue
                count=old['observations']+1;weight=1/min(count,20)
                mx=old['x']*(1-weight)+mx*weight;my=old['y']*(1-weight)+my*weight
            self.markers[str(mid)]={'id':int(mid),'x':mx,'y':my,'normal_x':float(nx),'normal_y':float(ny),'size_m':size,'observations':count}
            depth_count = old.get('depth_observations', 0) if old else 0
            if refined is not None:
                if depth_count == 0:
                    self.event('marker_depth_used', id=int(mid), fused_z_m=float(tv[2, 0]))
                depth_count += 1
            if depth_count:
                self.markers[str(mid)]['depth_observations'] = depth_count
            frame_ids.add(mid)
            updated = True
            if not old:
                self.event('marker_detected',id=int(mid),x=mx,y=my)
            if count == self.confirm_observations:self.event('marker_confirmed',id=int(mid),x=mx,y=my)
        if updated:
            self.show_markers()
            temporary=self.out/'markers.json.tmp'
            temporary.write_text(json.dumps({'frame':self.frame,'dictionary':self.cfg['dictionary'],'markers':self.markers,'visited':sorted(self.visited)},indent=2));temporary.replace(self.out/'markers.json')
    def initialize(self,scan,p):
        # Known rectangular room size; estimate location in odometry from aligned lidar wall clusters.
        pts=[]
        for i,r in enumerate(scan.ranges):
            if math.isfinite(r) and .2<r<scan.range_max-.1:
                a=p[2]+scan.angle_min+i*scan.angle_step;pts.append((p[0]+r*math.cos(a),p[1]+r*math.sin(a)))
        if len(pts)<40:return False
        pts=np.array(pts);walls=[]
        for axis,size in [(0,self.cfg['room_width']),(1,self.cfg['room_height'])]:
            bins=np.round(pts[:,axis]/.1).astype(int);values,counts=np.unique(bins,return_counts=True)
            order=np.argsort(counts)[::-1];usable=[]
            for j in order[:15]:
                if counts[j]<5:continue
                val=values[j]*.1
                if not .20 < abs(val-p[axis]) < size:continue
                if np.ptp(pts[bins == values[j], 1-axis]) < .75:continue
                usable.append((counts[j], val if val < p[axis] else val - size))
            if not usable:return False
            _, lo = max(usable)
            walls.extend([lo, lo + size])
        self.bounds=walls;x0,x1,y0,y1=walls;s=self.cfg['wall_standoff']
        near=[(p[0]-x0,(x0+s,p[1]),3),(x1-p[0],(x1-s,p[1]),1),(p[1]-y0,(p[0],y0+s),0),(y1-p[1],(p[0],y1-s),2)]
        _,self.goal,side=min(near)
        corners=[(x0+s,y0+s),(x1-s,y0+s),(x1-s,y1-s),(x0+s,y1-s)]
        # CCW perimeter starting with the next corner along the nearest side.
        first={0:1,1:2,2:3,3:0}[side]
        self.route=[corners[(first+i)%4] for i in range(4)]+[self.goal]
        self.patrol_route = tuple(self.route)
        self.state='APPROACH_WALL';self.event('room_estimated',bounds=walls,first_goal=self.goal)
        return True
    def begin_spin(self,after):
        self.after_spin=after;self.state='SCAN_360';self.spin_total=0;self.last_yaw=self.pose[2]
        self.scan_retries = 0
        self.next_scan_attempt = 0.
        self.event('scan_begin',distance_m=self.distance);self.distance=0

    def advance_scan(self, yaw_now, now):
        self.spin_total += wrap(yaw_now - self.last_yaw)
        self.last_yaw = yaw_now
        remaining = max(0., TAU - self.spin_total)
        outcome = 'scan_finished'
        if remaining > .04:
            if not self.nav2:
                self.command(0, .55)
                return
            if now < self.next_scan_attempt:
                return
            finished = self.transport.turn(min(TAU, remaining), 'scan')
            if finished is False:
                return
            if finished is None:
                if self.scan_retries < 2:
                    self.scan_retries += 1
                    self.next_scan_attempt = now + 2.
                    self.event('scan_retry', retry=self.scan_retries, remaining_rad=remaining)
                    return
                outcome = 'scan_skipped'
        self.command()
        self.state = self.after_spin
        self.path = []
        self.event(outcome, radians=self.spin_total)
    def confirmed_unvisited(self):
        return [key for key, marker in self.markers.items()
                if marker['observations'] >= self.confirm_observations and key not in self.visited]

    def begin_marker_visits(self):
        """Go to a marker as soon as it is confirmed, then resume what was interrupted."""
        if self.state in ('WAIT_SENSORS', 'VISIT_MARKER', 'FACE_MARKER', 'DONE'):
            return False
        if not self.confirmed_unvisited():
            return False
        if self.state == 'EXPLORE_INTERIOR' and not self.transport.pause_exploration():
            return True  # Wait until the explorer's current goal is cancelled.
        state = self.after_spin if self.state == 'SCAN_360' else self.state
        self.resume = (state, self.goal, list(self.route))
        self.command()  # Cancel the current Nav2 action before the visit.
        if state == 'WALL_SURVEY':
            self.goal = self.wall_step = self.wall_face = None
            if self.wall_turns:
                self.wall_turns = []
                self.wall_survey.looked_back()
        self.event('marker_visit_interrupts', state=state)
        self.next_marker()
        return True

    def resume_after_visits(self):
        state, goal, route = self.resume
        self.resume = None
        self.state, self.route, self.path = state, route, []
        self.goal = None if state in ('WALL_SURVEY', 'EXPLORE_INTERIOR') else goal
        if state == 'WALL_SURVEY':
            self.next_wall_plan = 0.0
            self.wall_survey.detoured()
        self.event('marker_visits_resume', state=state)

    def finish_perimeter(self):
        self.event('patrol_lap_complete', confirmed=sum(m['observations'] >= self.confirm_observations for m in self.markers.values()))
        if self.interior_exploration:
            self.state = 'EXPLORE_INTERIOR'
            self.goal = None
            self.event('interior_exploration_begin', algorithm='rust_base')
        else:
            self.route = list(self.patrol_route)
            self.goal = self.route.pop(0)
            self.begin_spin('PATROL')

    def extend_wall_goal(self, pose, now):
        """Hand the next contour point to the running goal so the robot does not stop."""
        current = self.wall_step
        extend = getattr(self.transport, 'extend_wall_goal', None)
        if (extend is None or current is None or current.viewpoint or current.closing
                or self.wall_survey.home is None or now < self.next_wall_plan
                or math.dist(pose[:2], self.goal) > .8):
            return
        self.next_wall_plan = now + .25
        step = self.wall_survey.step(self.grid, pose)
        if step is None or step.viewpoint or math.dist(step.target, self.goal) < .3:
            return
        if np.subtract(step.target, pose[:2]) @ np.subtract(self.goal, pose[:2]) <= 0:
            return
        if extend(self.goal, step.target, pose):
            self.goal, self.wall_step, self.wall_goal_since = step.target, step, now
            self.event('wall_navigation_goal_extended', goal=self.goal)

    def wait_for_wall_path(self, step_found, pose, now):
        if self.wall_wait_since is None:
            self.wall_wait_since = now
        elif (now - self.wall_wait_since >= 3.0 and (self.wall_rescan_position is None
                                                    or math.dist(pose[:2], self.wall_rescan_position) >= .35)):
            # Turning in place fills in the map around clutter and behind a nose.
            self.wall_rescan_position = pose[:2]
            self.wall_wait_since = None
            self.event('wall_map_refresh', robot_xy=pose[:2])
            self.begin_spin('WALL_SURVEY')
            return
        if now - self.wait_print > 5:
            self.event('waiting_for_wall_path', wall_step_found=step_found,
                       robot_xy=pose[:2], map_extent=self.grid.extent(),
                       robot_cell=self.grid.cell_status(pose[:2]))
            self.wait_print = now

    def follow_wall(self, pose, now):
        survey = self.wall_survey
        if self.wall_turns:
            # Two quarter turns keep the direction: clockwise, through the wall side.
            if self.transport.turn(self.wall_turns[0], 'wall_view') is False:
                return
            self.wall_turns.pop(0)
            if not self.wall_turns:
                survey.looked_back()
                self.event('wall_look_back_done', robot_xy=pose[:2])
                self.next_wall_plan = 0.0
            return
        if survey.look_back is not None and self.wall_face is None:
            # A protruding corner or a recess is now behind the robot: stop and
            # turn 180 degrees toward the wall to see the face it passed.
            self.command()
            self.event('wall_look_back', reason=survey.look_back, robot_xy=pose[:2])
            self.goal = self.wall_step = None
            self.wall_turns = [-math.pi / 2, -math.pi / 2]
            return
        if self.wall_face is not None:
            error = wrap(math.atan2(self.wall_face[1] - pose[1], self.wall_face[0] - pose[0]) - pose[2])
            if abs(error) >= .1 and self.transport.turn(error, 'wall_view') is False:
                return
            survey.viewed(self.wall_face)
            self.event('wall_face_viewed', face=self.wall_face)
            self.wall_face = None
            self.next_wall_plan = 0.0
            return
        if self.goal is not None:
            self.extend_wall_goal(pose, now)
            if now - self.wall_goal_since > 45:
                # Nav2 keeps failing to reach it; plan again from here.
                self.command()
                if self.wall_step is not None and self.wall_step.viewpoint:
                    survey.viewed(self.wall_step.face)
                self.event('wall_goal_abandoned', goal=self.goal)
                self.goal = self.wall_step = None
                return
        else:
            if now < self.next_wall_plan:
                return
            self.next_wall_plan = now + .5
            step = survey.step(self.grid, pose)
            if survey.complete:
                self.bounds = survey.bounds()
                self.event('room_mapped_from_perimeter', bounds=self.bounds,
                           viewpoints=survey.viewpoints, unseen_faces_skipped=len(survey.attempted) - survey.viewpoints)
                self.finish_perimeter()
                return
            if step is None:
                self.wait_for_wall_path(False, pose, now)
                return
            self.wall_wait_since = None
            self.goal, self.wall_step, self.wall_goal_since = step.target, step, now
            if step.viewpoint:
                self.event('wall_viewpoint_goal', goal=self.goal, face=step.face)
            else:
                self.event('wall_navigation_goal', goal=self.goal, closing=step.closing)
        if math.dist(pose[:2], self.goal) > .25 and not self.transport.navigate(self.goal, pose):
            return
        step = self.wall_step
        self.goal = self.wall_step = None
        self.next_wall_plan = 0.0
        outcome = survey.reached(step, pose)
        if outcome is not None:
            self.event(outcome, robot_xy=pose[:2], turn_rad=survey.turn_sum, distance_m=survey.travelled)
        if step.viewpoint:
            self.wall_face = step.face

    def next_marker(self):
        if len(self.visited) >= self.expected_targets:
            if self.resume is not None and self.resume[0] == 'EXPLORE_INTERIOR':
                self.transport.stop_exploration()
            self.state = 'DONE'
            self.status = 'completed'
            self.event('mission_finished', visited=sorted(self.visited), detected=list(self.markers), status=self.status)
            return
        candidates = [self.markers[key] for key in self.confirmed_unvisited()]
        if not candidates:
            self.resume_after_visits()
            return
        m=min(candidates,key=lambda m:math.hypot(m['x']-self.pose[0],m['y']-self.pose[1]));self.target=m
        d = self.cfg['marker_standoff']
        front_points = [(m['x'] + (d + extra) * m['normal_x'], m['y'] + (d + extra) * m['normal_y'])
                        for extra in (0.0, 0.2, 0.4, 0.6)]
        grid = self.grid
        blocked = grid.blocked()
        self.goal = front_points[0]
        for point in front_points:
            x, y = grid.cell(*point)
            if 0 <= x < grid.n and 0 <= y < grid.n and not blocked[y, x]:
                self.goal = point
                break
        self.state='VISIT_MARKER';self.path=[];self.event('visit_begin',id=m['id'],goal=self.goal)
    def tick(self):
        now=time.monotonic()
        with self.lock:p=self.pose;scan=self.scan;fresh=min(self.odom_seen,self.scan_seen);t=self.odom_t
        if p is None or scan is None or now-fresh>2:
            self.command()
            if now-self.wait_print>5:self.event('waiting_for_sensors',odom=p is not None,lidar=scan is not None);self.wait_print=now
            if now-self.start_wall>getattr(self.args,'timeout',30) and (p is None or scan is None):
                raise RuntimeError('Timed out waiting for mission inputs; check the sensor and navigation logs')
            return
        if self.first_sim_time is None:self.first_sim_time=t
        take_contact = getattr(self.transport, 'consume_wall_contact', None)
        if (take_contact is not None and
                (self.state == 'WALL_SURVEY' or (self.state == 'SCAN_360' and self.after_spin == 'WALL_SURVEY'))
                and take_contact() is True):
            self.command()
            self.state = 'WALL_SURVEY'
            self.goal = self.wall_step = self.wall_face = None
            if self.wall_turns:
                self.wall_turns = []
                self.wall_survey.looked_back()
            self.wall_rescan_position = self.wall_wait_since = None
            self.next_wall_plan = 0.
            self.distance = 0.
            self.event('wall_replan_after_bump', robot_xy=p[:2])
        if not self.external_map and scan is not self.last_map_scan:
            self.grid.update(scan,p);self.last_map_scan=scan  # Every lidar scan, as it arrives.
        if self.wall_survey is not None and self.state in ('WALL_SURVEY', 'SCAN_360'):
            self.wall_survey.observe(self.grid, p)
        if t-self.last_save>5:self.save();self.last_save=t
        with self.marker_lock:
            visiting = self.begin_marker_visits()
        if visiting:
            return
        if self.state == 'WAIT_SENSORS' and self.wall_survey is not None:
            self.state = 'WALL_SURVEY'
        if self.state=='WAIT_SENSORS':
            if not self.initialize(scan,p):
                self.command()
                if now-self.wait_print > 5:
                    self.event('waiting_for_room', reason='Need lidar returns from walls on both room axes')
                    self.wait_print = now
                return
        if self.last_pose:
            delta=math.hypot(p[0]-self.last_pose[0],p[1]-self.last_pose[1])
            self.total_distance+=delta;self.total_rotation+=abs(wrap(p[2]-self.last_pose[2]))
            if (self.state in ('APPROACH_WALL', 'PATROL')
                    or (self.state == 'WALL_SURVEY' and self.wall_survey.home is not None)):
                self.distance += delta
        self.last_pose=p
        if self.state == 'WALL_SURVEY':
            if self.distance >= self.cfg['scan_every_m'] and self.wall_face is None and not self.wall_turns:
                self.begin_spin('WALL_SURVEY')
                self.command()
            else:
                self.follow_wall(p, now)
            return
        if self.state == 'EXPLORE_INTERIOR':
            self.transport.start_exploration()
            return
        if self.state=='SCAN_360':
            self.advance_scan(p[2], now)
            return
        if self.state=='DONE':self.command();return
        if self.state=='FACE_MARKER':
            err=wrap(math.atan2(self.target['y']-p[1], self.target['x']-p[0])-p[2])
            aligned = self.transport.turn(err, 'face_marker') if self.nav2 and abs(err)>=.06 else abs(err)<.06
            if aligned:
                self.command()
                with self.marker_lock:
                    self.visited.add(str(self.target['id']));self.event('marker_visited',id=self.target['id']);self.show_markers();self.next_marker()
            elif not self.nav2:self.command(0,float(np.clip(1.5*err,-.5,.5)))
            return
        if self.state=='PATROL' and not self.interior_exploration and self.distance>=self.cfg['scan_every_m']:
            self.begin_spin('PATROL');self.command();return
        distance=math.hypot(self.goal[0]-p[0],self.goal[1]-p[1])
        reached = self.transport.navigate(self.goal, p) if self.nav2 else distance<.18
        if reached:
            self.command();self.path=[]
            if self.state=='APPROACH_WALL':self.state='PATROL';self.goal=self.route.pop(0);self.event('wall_reached')
            elif self.state=='PATROL':
                self.event('waypoint_reached',goal=self.goal)
                if self.route:self.goal=self.route.pop(0)
                else:self.finish_perimeter()
            elif self.state=='VISIT_MARKER':self.state='FACE_MARKER'
            return
        if self.nav2:return
        if t-self.last_plan>1 or not self.path:
            self.path=self.grid.plan(p[:2],self.goal,self.bounds);self.last_plan=t
        if not self.path:
            self.command();
            if self.blocked_since is None:self.blocked_since=now
            if now-self.blocked_since>30:
                self.status='blocked';self.running=False;self.event('mission_blocked',goal=self.goal);return
            if now-self.wait_print>5:self.event('goal_blocked',goal=self.goal);self.wait_print=now
            return
        self.blocked_since=None
        while len(self.path)>1 and math.hypot(self.path[0][0]-p[0],self.path[0][1]-p[1])<.3:self.path.pop(0)
        gx,gy=self.path[0];err=wrap(math.atan2(gy-p[1],gx-p[0])-p[2])
        front=[r for i,r in enumerate(scan.ranges) if abs(wrap(scan.angle_min+i*scan.angle_step))<.3 and math.isfinite(r)]
        v=min(.28,distance)*max(0,math.cos(err)) if abs(err)<.65 else 0
        if front and min(front)<.40:v=0
        self.command(v,float(np.clip(2*err,-.6,.6)))
    def run(self):
        detection = threading.Thread(target=self.detection_loop, name='marker-detection', daemon=True)
        detection.start()
        period = 1. / float(self.cfg.get('control_hz', 20))
        next_tick = time.monotonic()
        try:
            while self.running and self.state!='DONE':
                self.tick()
                # Hold a fixed rate: a slow tick shortens the wait instead of adding to it.
                next_tick += period
                delay = next_tick - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_tick = time.monotonic()
                if getattr(self.args,'max_sim_seconds',0) and self.first_sim_time is not None and self.odom_t-self.first_sim_time>=self.args.max_sim_seconds:
                    self.status='time_limit';self.event('sim_time_limit');break
                if self.args.max_seconds and time.monotonic()-self.start_wall>self.args.max_seconds:
                    self.status='time_limit';self.event('time_limit');break
        except Exception as error:
            self.status='error'
            self.event('mission_error', state=self.state, goal=self.goal, error=str(error))
            raise
        finally:
            if not self.running and self.status=='running':self.status='interrupted'
            for _ in range(3):self.command();time.sleep(.05)
            self.save();self.events.close()
            self.detecting = False
            detection.join(timeout=2)
            self.transport.close()
            time.sleep(.2)
            self.detector.close()

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--version',choices=['v1'],default='v1');ap.add_argument('--max-sim-seconds',type=float,default=600);ap.add_argument('--max-seconds',type=float,default=0);args=ap.parse_args()
    mission=Mission(args)
    signal.signal(signal.SIGINT,lambda *_:setattr(mission,'running',False))
    signal.signal(signal.SIGTERM,lambda *_:setattr(mission,'running',False))
    mission.run()
