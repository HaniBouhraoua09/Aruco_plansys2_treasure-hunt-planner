#!/usr/bin/env python3
"""PlanSys2 action executors of the treasure hunt.

The five executors (move_to, search_marker, read_clue, pick_key, claim_treasure) are
ActionExecutorClient lifecycle nodes, run in this single process by a MultiThreadedExecutor.
They share a small Blackboard: search_marker stores there the ID of the marker found in each
location, and read_clue / pick_key / claim_treasure use it to ask the oracle.

Nothing about the hunt is hard-coded: coordinates come from locations.yaml, clues from /get_clue.
"""
import math
import os
import threading

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from plansys2_support_py.ActionExecutorClient import ActionExecutorClient
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from treasure_hunt_interfaces.srv import GetClue

from treasure_hunt_planner.aruco import ArucoDetector
from treasure_hunt_planner.knowledge_base import KnowledgeBase


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_locations(path):
    """{'start': (0.0, -2.0), 'a': (-6.0, -6.0), ...} from locations.yaml."""
    with open(path) as f:
        data = yaml.safe_load(f)
    return {str(k).lower(): (float(v['x']), float(v['y'])) for k, v in data.items()}


class Blackboard:
    """What the executors share: the marker ID found in each location, and the oracle answers."""

    def __init__(self):
        self.lock = threading.Lock()
        self.marker_at = {}   # location -> marker id
        self.clues = {}       # marker id -> GetClue response (cached: the oracle is static)


class TreasureAction(ActionExecutorClient):
    """Common part: start/step/stop hooks on top of ActionExecutorClient, and the oracle."""

    def __init__(self, action_name, blackboard, rate_hz=10.0):
        super().__init__(f'{action_name}_action', 1.0 / rate_hz,
                         parameter_overrides=[Parameter('action_name',
                                                                        value=action_name)])
        self.bb = blackboard
        self.kb = KnowledgeBase(self)
        self._starting = False
        self._running = False

    # --- lifecycle glue ---------------------------------------------------
    def on_activate(self, state):
        ret = super().on_activate(state)
        self._starting = True
        return ret

    def on_deactivate(self, state):
        if self._running:   # cancelled by the PlanSys2 executor, not finished by us
            self.get_logger().warn('action cancelled')
            self._running = False
            self.on_cancel()
        return super().on_deactivate(state)

    def do_work(self):
        if self._starting:
            self._starting = False
            self._running = True
            args = [a.lower() for a in self.current_arguments]
            self.get_logger().info(f'START ({self.action_managed} {" ".join(args)})')
            self.on_start(args)
        elif self._running:
            self.step()

    def done(self, success, message):
        """Finish the action (success or failure) and tell the PlanSys2 executor."""
        if not self._running:
            return
        self._running = False
        log = self.get_logger().info if success else self.get_logger().error
        log(f'{"DONE" if success else "FAILED"}: {message}')
        self.finish(success, 1.0 if success else 0.0, message)

    # --- hooks ------------------------------------------------------------
    def on_start(self, args):
        raise NotImplementedError

    def step(self):
        pass

    def on_cancel(self):
        pass

    # --- oracle -----------------------------------------------------------
    def ask_oracle(self, marker_id):
        """GetClue response for a marker (cached), or None if the oracle does not answer."""
        with self.bb.lock:
            if marker_id in self.bb.clues:
                return self.bb.clues[marker_id]
        res = self.kb.call(GetClue, '/get_clue', GetClue.Request(marker_id=int(marker_id)))
        if res is not None:
            with self.bb.lock:
                self.bb.clues[marker_id] = res
        return res

    def marker_at(self, location):
        with self.bb.lock:
            return self.bb.marker_at.get(location)


# =========================================================================== move_to
class MoveTo(TreasureAction):
    """(move_to ?r ?from ?to): NavigateToPose to the coordinates of ?to in locations.yaml."""

    def __init__(self, bb, locations):
        super().__init__('move_to', bb)
        self.locations = locations
        self.declare_parameter('nav_retries', 1)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_handle = None
        self.result_future = None
        self.progress = 0.0

    def on_start(self, args):
        robot, frm, to = args
        if to not in self.locations:
            return self.done(False, f'unknown location {to}')
        # The marker seen in ?from is not in view any more. In the reference domain this is
        # the effect (at start (not (marker_in_view ?r ?from))), removed because it crashes POPF.
        for fact in self.kb.predicates() or []:
            if fact[0] == 'marker_in_view' and fact[1] == robot:
                self.kb.remove_predicate(*fact)
        self.target = to
        self.retries = self.get_parameter('nav_retries').value
        fx, fy = self.locations.get(frm, self.locations[to])
        self.goal_yaw = math.atan2(self.locations[to][1] - fy, self.locations[to][0] - fx)
        self.send_goal()

    def send_goal(self):
        if not self.nav.wait_for_server(timeout_sec=5.0):
            return self.done(False, 'Nav2 navigate_to_pose not available')
        x, y = self.locations[self.target]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        # stamp left at 0 (latest TF): Nav2 runs on simulated time, these nodes on wall time
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(self.goal_yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(self.goal_yaw / 2.0)
        self.get_logger().info(f'navigating to {self.target} ({x:.1f}, {y:.1f})')
        self.goal_handle = None
        self.result_future = None
        self.send_future = self.nav.send_goal_async(goal, feedback_callback=self.on_feedback)

    def on_feedback(self, msg):
        fb = msg.feedback
        dist = fb.distance_remaining
        if dist > 0.0:
            self.start_dist = max(getattr(self, 'start_dist', 0.0), dist)
            self.progress = 1.0 - dist / self.start_dist if self.start_dist > 0 else 0.0

    def step(self):
        if self.goal_handle is None:
            if not self.send_future.done():
                return
            self.goal_handle = self.send_future.result()
            if not self.goal_handle.accepted:
                return self.done(False, 'Nav2 rejected the goal')
            self.result_future = self.goal_handle.get_result_async()
            self.start_dist = 0.0
            return
        if not self.result_future.done():
            self.send_feedback(self.progress, f'moving to {self.target}')
            return
        status = self.result_future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            return self.done(True, f'reached {self.target}')
        if self.retries > 0:
            self.retries -= 1
            self.get_logger().warn(f'navigation failed (status {status}), trying again')
            return self.send_goal()
        self.done(False, f'navigation to {self.target} failed (status {status})')

    def on_cancel(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()


# ===================================================================== search_marker
class SearchMarker(TreasureAction):
    """(search_marker ?r ?l): rotate in place until the marker of ?l is in view, then centre it.

    A marker is accepted if it is big enough in the image and, when verify_with_oracle is set,
    if the oracle says it belongs to ?l (a marker of another location seen from far away is
    ignored). Its ID is stored on the blackboard for read_clue, pick_key and claim_treasure.
    """

    def __init__(self, bb):
        super().__init__('search_marker', bb, rate_hz=20.0)
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('search_speed', 0.4)        # rad/s
        self.declare_parameter('min_turn_speed', 0.15)     # rad/s, raise it if the wheels stall
        self.declare_parameter('max_turns', 2.0)           # full turns before giving up
        self.declare_parameter('min_marker_size', 15.0)    # px
        self.declare_parameter('center_tolerance', 30.0)   # px
        self.declare_parameter('verify_with_oracle', True)
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        self.detector = ArucoDetector()
        self.bridge = CvBridge()
        self.cx = 320.0
        self.yaw = None
        self.cb = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(Twist, p('cmd_vel_topic'), 10)
        self.img_pub = self.create_publisher(Image, '/marker_image', 10)
        # a topic ending in /compressed is read as CompressedImage (much lighter over Wi-Fi)
        self.compressed = p('image_topic').endswith('/compressed')
        self.create_subscription(CompressedImage if self.compressed else Image,
                                 p('image_topic'), self.image_cb,
                                 # the ROSbot's compressed images only arrive with reliable QoS
                                 10 if self.compressed else qos_profile_sensor_data,
                                 callback_group=self.cb)
        self.create_subscription(CameraInfo, p('camera_info_topic'), self.info_cb,
                                 qos_profile_sensor_data, callback_group=self.cb)
        self.create_subscription(Odometry, p('odom_topic'), self.odom_cb,
                                 qos_profile_sensor_data, callback_group=self.cb)
        self.lock = threading.Lock()
        self.searching = False
        self.found = None          # marker accepted for the current location
        self.rejected = set()      # markers of other locations
        self.last_seen = None      # (u, stamp) of the accepted marker

    def info_cb(self, msg):
        if msg.k[0] > 0.0:
            self.cx = msg.k[2]

    def odom_cb(self, msg):
        self.yaw = yaw_of(msg.pose.pose.orientation)

    def on_start(self, args):
        self.robot, self.location = args
        self.found = None
        self.rejected = set()
        self.last_seen = None
        self.turned = 0.0
        self.prev_yaw = self.yaw
        self.searching = True

    def image_cb(self, msg):
        if not self.searching:
            return
        if self.compressed:
            img = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        else:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        markers = [m for m in self.detector.detect(img)
                   if m['size'] >= self.get_parameter('min_marker_size').value]
        markers.sort(key=lambda m: m['size'], reverse=True)  # the closest first
        for m in markers:
            if m['id'] in self.rejected:
                continue
            if self.found is None:
                if not self.belongs_here(m['id']):
                    self.rejected.add(m['id'])
                    continue
                self.found = m['id']
                self.get_logger().info(f'marker {m["id"]} found for location {self.location}')
            if m['id'] == self.found:
                with self.lock:
                    self.last_seen = (m['u'], self.get_clock().now())
                out = self.bridge.cv2_to_imgmsg(
                    ArucoDetector.draw(img, m, f'id {m["id"]} ({self.location})'), 'bgr8')
                out.header = msg.header
                self.img_pub.publish(out)
                return

    def belongs_here(self, marker_id):
        if not self.get_parameter('verify_with_oracle').value:
            return True
        res = self.ask_oracle(marker_id)
        if res is None or not res.valid:
            self.get_logger().warn(f'marker {marker_id} is not part of the hunt')
            return False
        if res.location.lower() != self.location:
            self.get_logger().info(f'marker {marker_id} belongs to {res.location}, '
                                   f'not to {self.location}: ignored')
            return False
        return True

    def step(self):
        # accumulated rotation, from the odometry
        if self.yaw is not None and self.prev_yaw is not None:
            self.turned += abs(norm_angle(self.yaw - self.prev_yaw))
        self.prev_yaw = self.yaw

        twist = Twist()
        speed = self.get_parameter('search_speed').value
        slowest = min(speed, self.get_parameter('min_turn_speed').value)
        with self.lock:
            seen = self.last_seen
        if self.found is None:
            if self.turned > self.get_parameter('max_turns').value * 2 * math.pi:
                return self.stop(False, f'no marker of {self.location} after '
                                        f'{self.turned / (2 * math.pi):.1f} turns')
            twist.angular.z = speed
            self.send_feedback(min(0.9, self.turned / (2 * math.pi)), 'searching')
        else:
            age = (self.get_clock().now() - seen[1]).nanoseconds * 1e-9 if seen else 1e9
            err = seen[0] - self.cx if seen else 0.0
            if age > 2.0:            # lost while centring: keep turning the same way
                twist.angular.z = max(slowest, speed * 0.5)
            elif abs(err) <= self.get_parameter('center_tolerance').value:
                with self.bb.lock:
                    self.bb.marker_at[self.location] = self.found
                return self.stop(True, f'marker {self.found} in view at {self.location}')
            else:                    # centre the marker in the image
                twist.angular.z = max(-speed, min(speed, -0.004 * err))
                if abs(twist.angular.z) < slowest:
                    twist.angular.z = math.copysign(slowest, twist.angular.z)
        self.cmd_pub.publish(twist)

    def stop(self, success, message):
        self.searching = False
        self.cmd_pub.publish(Twist())
        self.done(success, message)

    def on_cancel(self):
        self.searching = False
        self.cmd_pub.publish(Twist())


# ========================================================================= read_clue
class ReadClue(TreasureAction):
    """(read_clue ?r ?l): ask the oracle about the marker of ?l, add what it reveals to the KB.

        clue_locations contains X  ->  (target x)
        key_location = X           ->  (key_at x) (target x)
        treasure_location = X      ->  (treasure_at x) (target x)
        key_here / treasure_here   ->  (key_at l) / (treasure_at l)
    (clue_read l) is the PDDL effect of the action, added by the PlanSys2 executor.
    """

    def __init__(self, bb, locations):
        super().__init__('read_clue', bb)
        self.locations = locations

    def on_start(self, args):
        robot, loc = args
        mid = self.marker_at(loc)
        if mid is None:
            return self.done(False, f'no marker detected in {loc}')
        res = self.ask_oracle(mid)
        if res is None:
            return self.done(False, 'the oracle does not answer')
        if not res.valid:
            return self.done(False, res.description)
        self.get_logger().info(f'CLUE of marker {mid} ({res.location}): "{res.description}"')

        facts = self.kb.predicates() or []
        has_key = any(f[0] == 'has_key' for f in facts)
        new = []
        for c in res.clue_locations:
            new.append(('target', c))
        if res.key_location and not has_key:
            new += [('key_at', res.key_location), ('target', res.key_location)]
        if res.treasure_location:
            new += [('treasure_at', res.treasure_location), ('target', res.treasure_location)]
        if res.key_here and not has_key:
            new.append(('key_at', loc))
        if res.treasure_here:
            new.append(('treasure_at', loc))

        added = []
        for name, where in new:
            where = where.strip().lower()
            if where not in self.locations:
                self.get_logger().warn(f'location "{where}" is not in locations.yaml: '
                                       f'({name} {where}) ignored')
                continue
            if (name, where) in facts or f'({name} {where})' in added:
                continue
            if self.kb.add_predicate(name, where):
                added.append(f'({name} {where})')
        self.done(True, 'new facts: ' + (' '.join(added) if added else 'none'))


# ========================================================== pick_key / claim_treasure
class CheckWithOracle(TreasureAction):
    """pick_key / claim_treasure: check with the oracle that the key / treasure is here."""

    def __init__(self, bb, action, field, thing):
        super().__init__(action, bb)
        self.field, self.thing = field, thing

    def on_start(self, args):
        robot, loc = args
        mid = self.marker_at(loc)
        if mid is None:
            return self.done(False, f'no marker detected in {loc}')
        res = self.ask_oracle(mid)
        if res is None:
            return self.done(False, 'the oracle does not answer')
        if not (res.valid and getattr(res, self.field)):
            return self.done(False, f'the oracle says the {self.thing} is not in {loc}')
        if self.action_managed == 'claim_treasure':
            self.get_logger().info('*' * 60)
            self.get_logger().info(f'***  TREASURE FOUND in {loc}: "{res.description}"')
            self.get_logger().info('*' * 60)
        self.done(True, f'{self.thing} in {loc} (marker {mid}): "{res.description}"')


def main(args=None):
    rclpy.init(args=args)
    bb = Blackboard()

    # locations.yaml: the path can be given with --ros-args -p locations_file:=...
    tmp = rclpy.create_node('action_executors_params')
    tmp.declare_parameter('locations_file', os.path.join(
        get_package_share_directory('treasure_hunt'), 'config', 'locations.yaml'))
    locations = load_locations(tmp.get_parameter('locations_file').value)
    tmp.destroy_node()

    nodes = [
        MoveTo(bb, locations),
        SearchMarker(bb),
        ReadClue(bb, locations),
        CheckWithOracle(bb, 'pick_key', 'key_here', 'key'),
        CheckWithOracle(bb, 'claim_treasure', 'treasure_here', 'treasure'),
    ]
    executor = MultiThreadedExecutor(num_threads=8)
    for n in nodes:
        n.trigger_configure()
        executor.add_node(n)
    nodes[0].get_logger().info(f'action executors ready, locations: {sorted(locations)}')
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for n in nodes:
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
