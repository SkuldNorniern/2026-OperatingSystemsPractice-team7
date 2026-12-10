"""Serialize movement and rotation actions for the V1 mission."""
import math
import threading
import time


RUST_NAV_ACTION = '/team7/navigate_to_pose'


class Nav2GoalError(RuntimeError):
    """A movement goal was rejected, aborted, or timed out."""


class Nav2Motion:
    waypoint_tree = ''

    def __init__(self, node, map_frame, *, navigation_action='/navigate_to_pose', use_spin=True):
        from action_msgs.msg import GoalStatus
        from nav2_msgs.action import NavigateToPose, Spin
        from rclpy.action import ActionClient

        self.node = node
        self.frame = map_frame
        self.navigation = ActionClient(node, NavigateToPose, navigation_action)
        self.spin = ActionClient(node, Spin, '/spin') if use_spin else None
        self.waiting_for = (f'Waiting for {navigation_action} and /spin action servers' if use_spin
                            else f'Waiting for {navigation_action} action server')
        self.NavigateToPose = NavigateToPose
        self.Spin = Spin
        self.succeeded = GoalStatus.STATUS_SUCCEEDED
        self.lock = threading.RLock()
        self._reset()
        self.started = 0.0

    def ready(self):
        return self.navigation.server_is_ready() and (self.spin is None or self.spin.server_is_ready())

    def navigate(self, goal, pose):
        command = self.waypoint_goal(goal, pose)
        return self._request(('navigate', *goal), self.navigation, command, 180)

    def waypoint_goal(self, goal, pose):
        yaw = math.atan2(goal[1] - pose[1], goal[0] - pose[0])
        command = self.pose_goal(goal, yaw)
        command.behavior_tree = self.waypoint_tree
        return command

    def extend_waypoint(self, current, goal, pose):
        """Preempt an accepted straight waypoint using the same Nav2 behavior tree."""
        with self.lock:
            if (self.key != ('navigate', *current) or self.cancelled or self.previous
                    or self.result is None or self.result.done() or not self.navigation.server_is_ready()):
                return False
            acceptance = self.navigation.send_goal_async(self.waypoint_goal(goal, pose))
            # Keep the original handle until Nav2 confirms it has stopped. A
            # rejected replacement or a sensor pause must cancel that goal too.
            self.previous = (self.handle, self.result)
            self.previous_cancelling = False
            self.key = ('navigate', *goal)
            self.acceptance, self.handle, self.result = acceptance, None, None
            self.started = time.monotonic()
            return True

    def pose_goal(self, goal, yaw):
        command = self.NavigateToPose.Goal()
        command.pose.header.frame_id = self.frame
        command.pose.header.stamp = self.node.get_clock().now().to_msg()
        command.pose.pose.position.x, command.pose.pose.position.y = goal
        command.pose.pose.orientation.z = math.sin(yaw / 2)
        command.pose.pose.orientation.w = math.cos(yaw / 2)
        return command

    def turn(self, angle, purpose):
        command = self.Spin.Goal()
        command.target_yaw = angle
        command.time_allowance.sec = 40
        return self._request(('spin', purpose), self.spin, command, 45)

    def _request(self, key, client, command, timeout):
        with self.lock:
            if self.key is not None:
                if self.key != key:
                    self.cancel()
                    return False
                if not self._poll():
                    if self.cancelled:
                        self.cancel()
                    elif time.monotonic() - self.started > timeout:
                        self.cancel()
                        raise Nav2GoalError(f'Nav2 action timed out: {key}')
                    return False
                if not self.cancelled:
                    response = self.result.result() if self.result else None
                    self._reset()
                    if response is None or response.status != self.succeeded:
                        detail = getattr(getattr(response, 'result', None), 'error_msg', '')
                        status = 'rejected' if response is None else response.status
                        raise Nav2GoalError(f'Nav2 action failed ({status}): {key} {detail}')
                    return True
                self._reset()
            if client.server_is_ready():
                self.acceptance = client.send_goal_async(command)
                self.key = key
                self.started = time.monotonic()
                self.node.get_logger().info(f'Nav2 request sent: {key}')
            return False

    def _poll(self):
        if self.previous and self.previous[1].done():
            self.previous = None
        if not self.acceptance.done():
            return False
        if self.handle is None:
            self.handle = self.acceptance.result()
            if self.handle is not None and self.handle.accepted:
                self.result = self.handle.get_result_async()
                self.node.get_logger().info(f'Nav2 request accepted: {self.key}')
        if self.result is not None and not self.result.done():
            return False
        self._cancel_previous()
        return self.previous is None

    def _cancel_previous(self):
        if self.previous and not self.previous_cancelling and not self.previous[1].done():
            self.previous[0].cancel_goal_async()
            self.previous_cancelling = True

    def _reset(self):
        self.key = self.acceptance = self.handle = self.result = None
        self.cancelled = self.cancelling = False
        self.previous = None
        self.previous_cancelling = False

    def cancel(self):
        with self.lock:
            if self.key is None:
                return
            self.cancelled = True
            self._cancel_previous()
            if self._poll():
                self._reset()
            elif self.result is not None and not self.result.done() and not self.cancelling:
                self.handle.cancel_goal_async()
                self.cancelling = True

    def close(self):
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            self.cancel()
            with self.lock:
                if self.key is None:
                    return
            time.sleep(.05)
        self.node.get_logger().error('Nav2 did not confirm goal cancellation; stopping the managed stack')


class RustBaseMotion(Nav2Motion):
    # Wall and marker waypoints need a position. Explicit turns set the heading.
    waypoint_tree = 'xy_only'
    # Keep the tolerance here and in the Rust navigator's per-run config in sync.
    yaw_tolerance = .10

    def __init__(self, node, map_frame):
        super().__init__(node, map_frame, navigation_action=RUST_NAV_ACTION, use_spin=False)

    def turn(self, angle, purpose, pose):
        # A quaternion encodes a heading, so a 360-degree scan needs intermediate headings.
        # Mission supplies the angular distance still to cover on every tick.
        if purpose == 'scan':
            angle = min(angle, math.pi / 2)
        goal = self.pose_goal(pose[:2], pose[2] + angle)
        return self._request(('spin', purpose), self.navigation, goal, 65)
