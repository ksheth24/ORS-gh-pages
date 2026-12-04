"""ROS 2 node: drive one boat to a single (x, y) goal in its odometry frame.

Subscribes: nav_msgs/Odometry on `odom_topic`
Publishes:  std_msgs/Float64 on `port_topic` and `stbd_topic`

Safety: thrust is zero until odometry arrives, whenever odometry is older
than `odom_timeout` seconds, once the goal is reached, and on Ctrl+C.
The goal can be changed live with `ros2 param set`.
"""
import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64

from stinger_controller.go_to_point_control import Gains, compute_command, yaw_from_quaternion


class GoToPoint(Node):
    def __init__(self, node_name='go_to_point'):
        super().__init__(node_name)

        # dynamic_typing lets you pass `goal_x:=10` as well as `goal_x:=10.0`.
        num = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('odom_topic', '/ground_truth/stinger/odometry')
        self.declare_parameter('port_topic', '/stinger/thruster_port/cmd_thrust')
        self.declare_parameter('stbd_topic', '/stinger/thruster_stbd/cmd_thrust')
        self.declare_parameter('goal_x', 10.0, num)
        self.declare_parameter('goal_y', 0.0, num)
        self.declare_parameter('arrival_radius', 1.5, num)  # m
        self.declare_parameter('max_thrust', 10.0, num)     # units of the thrust topic
        self.declare_parameter('port_sign', 1.0, num)       # -1.0 if a thruster is reversed
        self.declare_parameter('stbd_sign', 1.0, num)
        self.declare_parameter('odom_timeout', 0.5, num)    # s
        self.declare_parameter('rate_hz', 10.0, num)
        defaults = Gains()
        for name in vars(defaults):
            self.declare_parameter(name, getattr(defaults, name), num)

        p = self.get_parameter
        self.port_pub = self.create_publisher(Float64, p('port_topic').value, 10)
        self.stbd_pub = self.create_publisher(Float64, p('stbd_topic').value, 10)
        self.create_subscription(Odometry, p('odom_topic').value, self.odom_callback, 10)

        self.pose = None          # (x, y, yaw, yaw_rate)
        self.odom_frame = 'odom'
        self.last_odom_time = None
        self.arrived = False
        self.create_timer(1.0 / p('rate_hz').value, self.control_step)
        self.get_logger().info(
            f"{self.get_name()} ready: odom={p('odom_topic').value} "
            f"port={p('port_topic').value} stbd={p('stbd_topic').value}")

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_from_quaternion(q.x, q.y, q.z, q.w),
            msg.twist.twist.angular.z,
        )
        self.last_odom_time = self.get_clock().now()
        self.odom_frame = msg.header.frame_id or self.odom_frame

    def gains(self):
        return Gains(**{name: float(self.get_parameter(name).value) for name in vars(Gains())})

    def publish(self, port, stbd):
        """port/stbd normalized in [-1, 1]."""
        scale = self.get_parameter('max_thrust').value
        self.port_pub.publish(Float64(data=self.get_parameter('port_sign').value * scale * port))
        self.stbd_pub.publish(Float64(data=self.get_parameter('stbd_sign').value * scale * stbd))

    def control_step(self):
        log = self.get_logger()
        if self.pose is None:
            self.publish(0.0, 0.0)
            log.warn('Waiting for odometry; thrust held at zero.', throttle_duration_sec=2.0)
            return
        age = (self.get_clock().now() - self.last_odom_time).nanoseconds / 1e9
        if age > self.get_parameter('odom_timeout').value:
            self.publish(0.0, 0.0)
            log.warn(f'Odometry is {age:.2f} s old; thrust held at zero.',
                     throttle_duration_sec=2.0)
            return

        x, y, yaw, yaw_rate = self.pose
        goal = self.current_goal()
        if goal is None:
            self.publish(0.0, 0.0)
            return
        goal_x, goal_y = goal
        cmd = compute_command(x, y, yaw, yaw_rate, goal_x, goal_y, self.gains(),
                              aim=self.current_aim(x, y, goal))

        radius = self.get_parameter('arrival_radius').value
        if self.arrived and cmd.distance > 2.0 * radius:
            self.arrived = False      # goal was moved: drive again
            log.info(f'New goal ({goal_x:.1f}, {goal_y:.1f}); driving.')
        if not self.arrived and cmd.distance < radius:
            if self.on_reached(x, y, goal_x, goal_y, cmd.distance):
                return                # subclass moved on to its next goal
            self.arrived = True
            log.info(f'ARRIVED at ({x:.2f}, {y:.2f}); goal ({goal_x:.1f}, {goal_y:.1f}), '
                     f'error {cmd.distance:.2f} m.')
        if self.arrived:
            self.publish(0.0, 0.0)
            return

        self.publish(cmd.port, cmd.stbd)
        log.info(
            f'{self.status_prefix()}pos=({x:6.2f},{y:6.2f}) yaw={math.degrees(yaw):6.1f}deg '
            f'dist={cmd.distance:5.2f}m head_err={math.degrees(cmd.heading_error):6.1f}deg '
            f'port={cmd.port:+.2f} stbd={cmd.stbd:+.2f}',
            throttle_duration_sec=1.0)

    # --- hooks for subclasses (see follow_path.py) ---
    def current_goal(self):
        return self.get_parameter('goal_x').value, self.get_parameter('goal_y').value

    def current_aim(self, x, y, goal):
        """Where to point the bow; None means straight at the goal."""
        return None

    def on_reached(self, x, y, goal_x, goal_y, distance):
        """Return True if a new goal was selected and driving should continue."""
        return False

    def status_prefix(self):
        return ''


def spin_with_safe_stop(node):
    """Spin until Ctrl+C, then publish zero thrust before shutting down."""
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.publish(0.0, 0.0)
        node.get_logger().info('Stopped: thrust set to zero.')
        node.destroy_node()
        rclpy.shutdown()


def main(args=None):
    # Handle Ctrl+C ourselves so we can still publish zero thrust before exiting.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    spin_with_safe_stop(GoToPoint())


if __name__ == '__main__':
    main()
