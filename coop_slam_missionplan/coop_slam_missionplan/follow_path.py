"""ROS 2 node: drive one boat through a zigzag covering a rectangle.

Reuses GoToPoint's controller and safety behaviour: it simply feeds the
waypoints from coverage.lawnmower() one by one, switching to the next one
when the boat is within `arrival_radius` of the current one.

Extra parameters (all in the odometry frame, metres):
  x_min, x_max, y_min, y_max   area to cover
  lane_spacing                 distance between lanes
  axis                         'x' (lanes along x) or 'y'
  start_corner                 min_min | min_max | max_min | max_max
  lookahead                    LOS lookahead along the current segment (m)
Publishes the planned path on ~/path (nav_msgs/Path) for RViz.
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.signals import SignalHandlerOptions

from coop_slam_missionplan.path_guidance import cross_track_error, los_aim_point
from coop_slam_missionplan.coverage import lawnmower, path_length
from coop_slam_missionplan.go_to_point import GoToPoint, spin_with_safe_stop


class FollowPath(GoToPoint):
    def __init__(self):
        super().__init__('follow_path')
        num = ParameterDescriptor(dynamic_typing=True)
        for name, value in [('x_min', -4.0), ('x_max', 3.0), ('y_min', -2.0),
                            ('y_max', 5.0), ('lane_spacing', 2.5)]:
            self.declare_parameter(name, value, num)
        self.declare_parameter('lookahead', 1.0, num)   # LOS lookahead (m); 0 = aim at waypoint
        self.declare_parameter('axis', 'x')
        self.declare_parameter('start_corner', 'min_min')

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.waypoints = lawnmower(float(p('x_min')), float(p('x_max')),
                                   float(p('y_min')), float(p('y_max')),
                                   float(p('lane_spacing')), p('axis'), p('start_corner'))
        self.index = 0
        self.segment_start = None   # previous waypoint (or the start pose for wp 0)
        self.start_time = None
        self.done = False

        self.path_pub = self.create_publisher(Path, '~/path', 1)
        self.create_timer(1.0, self.publish_path)

        log = self.get_logger()
        log.info(f'Zigzag: {len(self.waypoints)} waypoints, '
                 f'{path_length(self.waypoints):.1f} m of lanes, start corner {p("start_corner")}')
        for i, (x, y) in enumerate(self.waypoints):
            log.info(f'  wp {i}: ({x:.2f}, {y:.2f})')

    def current_goal(self):
        if self.start_time is None and self.pose is not None:
            self.start_time = self.get_clock().now()
            self.segment_start = (self.pose[0], self.pose[1])
        return self.waypoints[self.index]

    def current_aim(self, x, y, goal):
        lookahead = float(self.get_parameter('lookahead').value)
        if lookahead <= 0.0 or self.segment_start is None:
            return None
        return los_aim_point(x, y, self.segment_start, goal, lookahead)

    def on_reached(self, x, y, goal_x, goal_y, distance):
        log = self.get_logger()
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        if self.index < len(self.waypoints) - 1:
            nx, ny = self.waypoints[self.index + 1]
            log.info(f'Reached wp {self.index} ({goal_x:.1f}, {goal_y:.1f}) '
                     f'error {distance:.2f} m at t={elapsed:.0f}s; '
                     f'next wp {self.index + 1} ({nx:.1f}, {ny:.1f})')
            self.segment_start = (goal_x, goal_y)
            self.index += 1
            return True
        if not self.done:
            self.done = True
            log.info(f'PATH COMPLETE: {len(self.waypoints)} waypoints in {elapsed:.0f}s '
                     f'(sim time). Holding thrust at zero.')
        return False

    def status_prefix(self):
        prefix = f'[wp {self.index}/{len(self.waypoints) - 1}] '
        if self.pose is not None and self.segment_start is not None:
            xte = cross_track_error(self.pose[0], self.pose[1],
                                    self.segment_start, self.waypoints[self.index])
            prefix += f'off_line={xte:+.2f}m '
        return prefix

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = self.odom_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.waypoints:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    spin_with_safe_stop(FollowPath())


if __name__ == '__main__':
    main()
