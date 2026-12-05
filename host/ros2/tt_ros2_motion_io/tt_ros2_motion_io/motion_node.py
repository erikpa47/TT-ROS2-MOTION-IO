"""ROS 2 differential-drive node for TT-ROS2-MOTION-IO."""

import math
import time

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from . import register_map as reg
from .spi_driver import MotionIoSpi


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class MotionIoNode(Node):
    """Translate ROS velocity commands to ASIC registers and publish feedback."""

    def __init__(self) -> None:
        super().__init__("tt_ros2_motion_io")

        self.declare_parameter("spi_bus", 0)
        self.declare_parameter("spi_device", 0)
        self.declare_parameter("spi_speed_hz", 500_000)
        self.declare_parameter("wheel_radius", 0.05)
        self.declare_parameter("wheel_separation", 0.30)
        self.declare_parameter("ticks_per_revolution", 360.0)
        self.declare_parameter("max_wheel_speed", 1.0)
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("cmd_timeout_sec", 0.5)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", False)

        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.wheel_separation = float(
            self.get_parameter("wheel_separation").value
        )
        self.ticks_per_revolution = float(
            self.get_parameter("ticks_per_revolution").value
        )
        self.max_wheel_speed = float(
            self.get_parameter("max_wheel_speed").value
        )
        self.cmd_timeout = float(self.get_parameter("cmd_timeout_sec").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)

        if self.wheel_radius <= 0 or self.wheel_separation <= 0:
            raise ValueError("wheel_radius and wheel_separation must be positive")
        if self.ticks_per_revolution <= 0 or self.max_wheel_speed <= 0:
            raise ValueError(
                "ticks_per_revolution and max_wheel_speed must be positive"
            )

        self.spi = MotionIoSpi(
            bus=int(self.get_parameter("spi_bus").value),
            device=int(self.get_parameter("spi_device").value),
            speed_hz=int(self.get_parameter("spi_speed_hz").value),
        )
        self.spi.open()
        device_id, version = self.spi.identify()
        if device_id != reg.EXPECTED_DEVICE_ID:
            self.spi.close()
            raise RuntimeError(
                "Unexpected ASIC ID 0x%02X (expected 0x%02X)"
                % (device_id, reg.EXPECTED_DEVICE_ID)
            )
        if version != reg.EXPECTED_VERSION:
            self.get_logger().warning(
                "ASIC version is 0x%02X; host driver targets 0x%02X"
                % (version, reg.EXPECTED_VERSION)
            )

        self.spi.stop()
        self.spi.enable_driver(True)

        self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.cmd_sub = self.create_subscription(Twist, "cmd_vel", self.cmd_vel_cb, 10)

        self._last_cmd_time = time.monotonic()
        self._watchdog_active = False
        self._last_left_ticks = self.spi.read_encoder_left()
        self._last_right_ticks = self.spi.read_encoder_right()
        self._last_sample_time = time.monotonic()
        self._left_position = 0.0
        self._right_position = 0.0
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0

        period = 1.0 / float(self.get_parameter("publish_rate").value)
        if period <= 0:
            raise ValueError("publish_rate must be positive")
        self.timer = self.create_timer(period, self.update_feedback)
        self.get_logger().info(
            "TT-ROS2-MOTION-IO ready: device 0x%02X, version 0x%02X"
            % (device_id, version)
        )

    def _wheel_to_pwm(self, velocity: float) -> int:
        ratio = min(abs(velocity) / self.max_wheel_speed, 1.0)
        return int(round(ratio * 255.0))

    def cmd_vel_cb(self, msg: Twist) -> None:
        half_track = self.wheel_separation / 2.0
        left = msg.linear.x - msg.angular.z * half_track
        right = msg.linear.x + msg.angular.z * half_track

        max_abs = max(abs(left), abs(right), self.max_wheel_speed)
        if max_abs > self.max_wheel_speed:
            scale = self.max_wheel_speed / max_abs
            left *= scale
            right *= scale

        direction = 0
        if left > 0:
            direction |= 0x01  # L_IN1=1, L_IN2=0
        elif left < 0:
            direction |= 0x02  # L_IN1=0, L_IN2=1
        if right > 0:
            direction |= 0x04  # R_IN1=1, R_IN2=0
        elif right < 0:
            direction |= 0x08  # R_IN1=0, R_IN2=1

        try:
            self.spi.set_motor_command(
                self._wheel_to_pwm(left),
                self._wheel_to_pwm(right),
                direction,
                enabled=True,
            )
            self._last_cmd_time = time.monotonic()
            self._watchdog_active = False
        except Exception as exc:  # Hardware errors must stop motion.
            self.get_logger().error("SPI motor command failed: %s" % exc)
            self._safe_stop()

    def _safe_stop(self) -> None:
        try:
            self.spi.stop()
        except Exception as exc:
            self.get_logger().error("SPI safe-stop failed: %s" % exc)

    def update_feedback(self) -> None:
        now = time.monotonic()
        if now - self._last_cmd_time > self.cmd_timeout and not self._watchdog_active:
            self._safe_stop()
            self._watchdog_active = True
            self.get_logger().warning("cmd_vel timeout: motor outputs disabled")

        try:
            left_ticks = self.spi.read_encoder_left()
            right_ticks = self.spi.read_encoder_right()
            status = self.spi.read_reg(reg.STATUS)
        except Exception as exc:
            self.get_logger().error("SPI feedback read failed: %s" % exc)
            self._safe_stop()
            return

        # STATUS bit 0 reports asserted E-stop.
        if status & reg.STATUS_ESTOP_ACTIVE:
            self._safe_stop()

        dt = max(now - self._last_sample_time, 1e-6)
        dl_ticks = reg.wrapped_delta(left_ticks & 0xFFFF, self._last_left_ticks & 0xFFFF)
        dr_ticks = reg.wrapped_delta(right_ticks & 0xFFFF, self._last_right_ticks & 0xFFFF)
        self._last_left_ticks = left_ticks
        self._last_right_ticks = right_ticks
        self._last_sample_time = now

        tick_to_rad = (2.0 * math.pi) / self.ticks_per_revolution
        dl = dl_ticks * tick_to_rad * self.wheel_radius
        dr = dr_ticks * tick_to_rad * self.wheel_radius
        left_velocity = (dl / dt) / self.wheel_radius
        right_velocity = (dr / dt) / self.wheel_radius
        self._left_position += dl / self.wheel_radius
        self._right_position += dr / self.wheel_radius

        linear = (dr + dl) / (2.0 * dt)
        angular = (dr - dl) / (self.wheel_separation * dt)
        d_center = (dr + dl) / 2.0
        d_yaw = (dr - dl) / self.wheel_separation
        midpoint_yaw = self._yaw + d_yaw / 2.0
        self._x += d_center * math.cos(midpoint_yaw)
        self._y += d_center * math.sin(midpoint_yaw)
        self._yaw += d_yaw

        stamp = self.get_clock().now().to_msg()
        joint = JointState()
        joint.header.stamp = stamp
        joint.name = ["left_wheel_joint", "right_wheel_joint"]
        joint.position = [self._left_position, self._right_position]
        joint.velocity = [left_velocity, right_velocity]
        self.joint_pub.publish(joint)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation = yaw_to_quaternion(self._yaw)
        odom.twist.twist.linear.x = linear
        odom.twist.twist.angular.z = angular
        self.odom_pub.publish(odom)

    def destroy_node(self):
        self._safe_stop()
        self.spi.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = MotionIoNode()
        rclpy.spin(node)
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal("Motion I/O node failed: %s" % exc)
        else:
            print("Motion I/O node failed: %s" % exc)
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
