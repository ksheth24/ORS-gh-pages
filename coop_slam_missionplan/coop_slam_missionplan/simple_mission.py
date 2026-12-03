"""simple_mission: drive one Stinger to a few points relative to where it starts.

Chain (lab code untouched):
  simple_mission --/cmd_vel--> direct_thrust_controller --/cmd_wrench-->
  throttle_controller --/stinger/thruster_*/cmd_thrust--> (remap on hardware)
  --> /thrusters/left|right/thrust --> motor-node

States:
  WAIT_ODOM -> SETTLING -> READY --(~/start service)--> RUNNING -> DONE
  any state --(~/stop, timeout, geofence, stale odom)--> ABORTED
"""
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger

from coop_slam_missionplan.mission_math import (
    legs_to_waypoints, compute_cmd, spread, mean_pose)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SimpleMission(Node):
    def __init__(self):
        super().__init__('simple_mission')
        p = self.declare_parameter
        p('odom_topic', '/stinger/odometry/filtered')
        p('cmd_vel_topic', '/cmd_vel')
        p('legs', [10.0, 0.0, 10.0, 10.0])   # (fwd, left) pairs from start pose, meters
        p('arrive_radius', 2.5)              # m; GPS is 1-3 m, don't go below ~2 on water
        p('slow_radius', 5.0)                # m
        p('k_yaw', 20.0)                     # cmd units per rad of heading error
        p('max_yaw_cmd', 30.0)               # lab units: ~ +/-10% per motor
        p('max_surge_cmd', 100.0)            # lab units: ~ 15% per motor
        p('settle_time', 10.0)               # s of pose samples before READY
        p('max_settle_spread', 1.5)          # m; pose must stay within this while settling
        p('max_pos_std', 3.0)                # m; from odom covariance
        p('odom_timeout', 1.0)               # s
        p('geofence_radius', 30.0)           # m from start pose
        p('mission_timeout', 240.0)          # s
        p('autostart', False)
        p('gps_topic', '/stinger/gps/fix')  # EKF keeps publishing without GPS (frozen x,y): require fresh fixes
        p('gps_timeout', 3.0)              # s
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g

        self.cmd_pub = self.create_publisher(Twist, g('cmd_vel_topic'), 10)
        self.path_pub = self.create_publisher(Path, '~/path', 1)
        self.state_pub = self.create_publisher(String, '~/state', 1)
        self.create_subscription(Odometry, g('odom_topic'), self.odom_cb, 10)
        self.create_subscription(NavSatFix, g('gps_topic'), self.gps_cb, 10)
        self.last_gps = None
        self.create_service(Trigger, '~/start', self.start_cb)
        self.create_service(Trigger, '~/stop', self.stop_cb)

        self.state = 'WAIT_ODOM'
        self.pose = None            # (x, y, yaw)
        self.frame = 'odom'
        self.last_odom = None
        self.samples = deque()      # (t, x, y, yaw) while settling
        self.start_pose = None
        self.wps, self.idx, self.t_start = [], 0, None
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'legs={list(g("legs"))}  odom={g("odom_topic")}  -> {g("cmd_vel_topic")}')

    # ---------- callbacks ----------
    def odom_cb(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.frame = msg.header.frame_id or 'odom'
        self.pos_std = math.sqrt(max(msg.pose.covariance[0], msg.pose.covariance[7]))
        self.last_odom = self.get_clock().now()

    def gps_cb(self, msg):
        if msg.status.status >= 0:  # STATUS_NO_FIX = -1
            self.last_gps = self.get_clock().now()

    def start_cb(self, req, res):
        if self.state != 'READY':
            res.success, res.message = False, f'not READY (state={self.state})'
            return res
        self.begin()
        res.success, res.message = True, f'started, {len(self.wps)} waypoints'
        return res

    def stop_cb(self, req, res):
        self.abort('stop service called')
        res.success, res.message = True, 'stopped'
        return res

    # ---------- logic ----------
    def begin(self):
        # Start pose = average over the settle window, not one noisy GPS sample.
        x0, y0, yaw0 = mean_pose([s[1:] for s in self.samples])
        self.start_pose = (x0, y0, yaw0)
        self.wps = legs_to_waypoints(list(self.g('legs')), x0, y0, yaw0)
        self.idx, self.t_start = 0, self.get_clock().now()
        self.publish_path()
        self.get_logger().info(
            f'START at x={x0:.1f} y={y0:.1f} yaw={math.degrees(yaw0):.0f}deg; '
            + ', '.join(f'({wx:.1f},{wy:.1f})' for wx, wy in self.wps))
        self.set_state('RUNNING')

    def abort(self, why):
        if self.state in ('RUNNING', 'READY', 'SETTLING', 'WAIT_ODOM'):
            self.get_logger().error(f'ABORT: {why}')
        self.set_state('ABORTED')
        self.send_zero()

    def tick(self):
        now = self.get_clock().now()
        stale = (self.last_odom is None or
                 (now - self.last_odom).nanoseconds * 1e-9 > self.g('odom_timeout'))
        gps_stale = (self.last_gps is None or
                     (now - self.last_gps).nanoseconds * 1e-9 > self.g('gps_timeout'))
        if self.state in ('DONE', 'ABORTED'):
            return
        if gps_stale:
            if self.state == 'RUNNING':
                return self.abort('no GPS fix (EKF position would be frozen)')
            if self.state != 'WAIT_ODOM':
                self.get_logger().warn('waiting for GPS fix', throttle_duration_sec=5.0)
            self.set_state('WAIT_ODOM')
            self.samples.clear()
            return
        if stale:
            if self.state == 'RUNNING':
                self.abort('odometry stale')
            else:
                self.set_state('WAIT_ODOM')
                self.samples.clear()
            return

        x, y, yaw = self.pose
        if self.state in ('WAIT_ODOM', 'SETTLING', 'READY'):
            self.samples.append((now.nanoseconds * 1e-9, x, y, yaw))
            while self.samples and self.samples[-1][0] - self.samples[0][0] > self.g('settle_time'):
                self.samples.popleft()
            window_full = self.samples[-1][0] - self.samples[0][0] >= 0.9 * self.g('settle_time')
            sp = spread([s[1:3] for s in self.samples])
            ok = window_full and sp < self.g('max_settle_spread') and self.pos_std < self.g('max_pos_std')
            if ok and self.state != 'READY':
                self.get_logger().info(f'READY (spread={sp:.2f} m, std={self.pos_std:.2f} m). '
                                       'Call ~/start to go.')
            self.set_state('READY' if ok else 'SETTLING')
            if ok and self.g('autostart'):
                self.begin()
            return

        # RUNNING
        x0, y0, _ = self.start_pose
        if math.hypot(x - x0, y - y0) > self.g('geofence_radius'):
            return self.abort('left geofence')
        if (now - self.t_start).nanoseconds * 1e-9 > self.g('mission_timeout'):
            return self.abort('mission timeout')

        wx, wy = self.wps[self.idx]
        surge, yaw_cmd, dist = compute_cmd(
            x, y, yaw, wx, wy, self.g('k_yaw'), self.g('max_yaw_cmd'),
            self.g('max_surge_cmd'), self.g('slow_radius'))
        if dist < self.g('arrive_radius'):
            self.get_logger().info(f'reached waypoint {self.idx + 1}/{len(self.wps)} (d={dist:.1f} m)')
            self.idx += 1
            if self.idx >= len(self.wps):
                self.set_state('DONE')
                self.send_zero()
            return
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(surge), float(yaw_cmd)
        self.cmd_pub.publish(cmd)

    # ---------- helpers ----------
    def send_zero(self):
        # The motor node holds its last command, so zero must be sent explicitly.
        for _ in range(3):
            self.cmd_pub.publish(Twist())

    def set_state(self, s):
        self.state = s
        self.state_pub.publish(String(data=s))

    def publish_path(self):
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = self.get_clock().now().to_msg()
        for wx, wy in [self.start_pose[:2]] + self.wps:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = wx, wy
            path.poses.append(ps)
        self.path_pub.publish(path)


def main(args=None):
    # Handle Ctrl+C ourselves (same as go_to_point): with rclpy's default handler
    # the context is already shut down when `finally` runs, so the zero command
    # would never be published and the motor node would hold the last thrust.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = SimpleMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_zero()
        node.get_logger().info('Stopped: zero /cmd_vel sent.')
        node.destroy_node()
        rclpy.try_shutdown()
