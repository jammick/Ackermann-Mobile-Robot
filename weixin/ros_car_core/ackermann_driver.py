#!/usr/bin/env python3
"""
R3 PLUS Ackermann Driver Node

Based on MCU firmware analysis (app_ackerman.c):
  Ackerman_Ctrl(V_x, V_y, V_z, adjust)
    V_x = linear speed in mm/s (int16, ±1800)
    V_y = steering angle in degrees (int16, ±45, 0xff=no change)
    V_z = angular velocity * 1000 (int16, ±3000, i.e. rad/s * 1000)

  When V_y == 0, MCU automatically:
    1. Converts V_z to rad/s: akm_speed_angle = -V_z / 1000.0
    2. Computes steering angle: akm_angle = atan(akm_speed_angle * AKM_LENGTH / V_x)
    3. Sets servo + applies Ackermann differential to left/right motors

  When V_y != 0, MCU directly uses V_y as steering angle (skips V_z calculation).

  Python set_car_motion(vx, vy, vz) sends: int(vx*1000), int(vy*1000), int(vz*1000)
  So for Ackermann: set_car_motion(vx_mps, steer_angle_deg, 0) or
                     set_car_motion(vx_mps, 0, omega_rads) are both valid.

Strategy:
  - When vx > 0: use V_y=0 mode → MCU auto-computes steering from omega
  - When vx == 0 and omega != 0: convert omega to steering angle,
    set minimum vx so MCU doesn't stall, use V_y=steer_deg for direct control

Publishes:
  /vel_raw      - Raw velocity from encoders (Twist)
  /odom         - Odometry: position from encoder Vx + heading from IMU yaw (Odometry)
  /imu          - IMU data: orientation + angular_vel + linear_accel (Imu)
  /battery      - Battery voltage (Float32)
  TF: odom -> base_footprint (50Hz, real-time for AMCL; EKF fusion via /odometry/filtered topic)

Subscribes:
  /cmd_vel      - Velocity command (Twist): linear.x = m/s, angular.z = rad/s

Services:
  /reset_odom   - Reset odometry to origin (Trigger)
  /set_beep     - Beep control (SetBool)
"""

import math
import time
import fcntl

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from Rosmaster_Lib import Rosmaster


class R3PlusDriver(Node):
    def __init__(self):
        super().__init__('r3plus_driver')

        # --- Parameters ---
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('serial_baud', 115200)
        self.declare_parameter('car_type', 5)
        self.declare_parameter('akm_servo_mid', 130)
        self.declare_parameter('loop_rate', 50.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('speed_limit', 1500)   # mm/s
        self.declare_parameter('steer_limit', 30)      # degrees
        self.declare_parameter('wheelbase', 0.1433)    # meters (MCU: AKM_LENGTH=143.3mm)
        self.declare_parameter('angular_vel_deadzone', 0.05)  # rad/s, below this = straight
        self.declare_parameter('stop_vx_threshold', 0.03)     # m/s, below this = stopped
        self.declare_parameter('stop_omega_threshold', 0.1)   # rad/s, below this = stopped
        self.declare_parameter('reverse_min_vx', 0.08)        # m/s, minimum reverse speed for steering

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('serial_baud').value
        self.speed_limit = self.get_parameter('speed_limit').value
        self.steer_limit = self.get_parameter('steer_limit').value
        self.wheelbase = self.get_parameter('wheelbase').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.angular_vel_deadzone = self.get_parameter('angular_vel_deadzone').value
        self.stop_vx_threshold = self.get_parameter('stop_vx_threshold').value
        self.stop_omega_threshold = self.get_parameter('stop_omega_threshold').value
        self.reverse_min_vx = self.get_parameter('reverse_min_vx').value
        akm_mid = self.get_parameter('akm_servo_mid').value

        # --- Serial connection (with exclusive lock to prevent multi-process conflict) ---
        self.get_logger().info('Connecting: ' + port + ' @ ' + str(baud))
        self.bot = Rosmaster(com=port, debug=False)
        # Acquire exclusive lock on serial port file descriptor
        try:
            fcntl.flock(self.bot.ser.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._serial_locked = True
            self.get_logger().info('Serial port ' + port + ' locked exclusively')
        except (IOError, OSError):
            self._serial_locked = False
            self.get_logger().error(
                'Serial port ' + port + ' is already in use by another process! '
                'Kill stale r3plus_driver processes and try again.')
            raise RuntimeError('Serial port ' + port + ' already in use')
        self.bot.create_receive_threading()
        time.sleep(0.2)

        # Set default steering servo center angle
        self.bot.set_akm_default_angle(akm_mid, forever=False)
        self.get_logger().info('Servo center set: ' + str(akm_mid) + ' deg')

        # --- State ---
        self._vx = 0.0       # encoder feedback: linear speed m/s
        self._vy = 0.0       # encoder feedback: steer angle deg (for Ackermann)
        self._vz = 0.0       # encoder feedback: angular velocity rad/s
        self._ax = 0.0
        self._ay = 0.0
        self._az = 0.0
        self._gx = 0.0
        self._gy = 0.0
        self._gz = 0.0
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._bat = 0.0

        # Odometry state - use IMU yaw for heading (much more reliable than wheel integration)
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_th = 0.0
        self._last_imu_yaw = None   # track IMU yaw changes
        self._last_time = self.get_clock().now()

        # Last commanded velocity (for smoother control and timeout)
        self._last_cmd_vx = 0.0
        self._last_cmd_omega = 0.0
        self._cmd_timeout = 0.3  # seconds - fast stop when no cmd_vel
        self._last_cmd_time = self.get_clock().now()

        cb_group = ReentrantCallbackGroup()

        # --- Publishers ---
        self.vel_pub = self.create_publisher(Twist, 'vel_raw', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu', 10)
        self.bat_pub = self.create_publisher(Float32, 'battery', 10)

        # --- Subscriber ---
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel', self.cmd_cb, 10, callback_group=cb_group)

        # --- TF ---
        self.tf_broadcaster = TransformBroadcaster(self)

        # --- Services ---
        self.create_service(SetBool, 'set_beep', self.beep_cb)
        self.create_service(Trigger, 'reset_odom', self.reset_odom_cb)

        # --- Timer ---
        rate = self.get_parameter('loop_rate').value
        self.timer = self.create_timer(1.0 / rate, self.loop, callback_group=cb_group)

        self.get_logger().info('R3Plus driver started (Ackermann mode, IMU-fused odometry)')

    # ==================== cmd_vel callback ====================
    def cmd_cb(self, msg: Twist):
        vx = msg.linear.x       # m/s
        omega = msg.angular.z   # rad/s

        # Clamp speed
        vx = max(min(vx, self.speed_limit / 1000.0), -self.speed_limit / 1000.0)

        # Angular velocity dead zone: if omega is tiny, treat as zero (go straight)
        if abs(omega) < self.angular_vel_deadzone:
            omega = 0.0

        # Clamp angular velocity (MCU limit: V_z = ±3000, i.e. omega = ±3.0 rad/s)
        omega = max(min(omega, 3.0), -3.0)

        # Steering limit in radians
        max_steer_rad = math.radians(self.steer_limit)

        # *** STOP condition: when Nav2 wants near-zero speed ***
        if abs(vx) < self.stop_vx_threshold and abs(omega) < self.stop_omega_threshold:
            try:
                self.bot.set_car_motion(0, 0, 0)
            except (OSError, AttributeError):
                pass
            self._last_cmd_vx = 0.0
            self._last_cmd_omega = 0.0
            self._last_cmd_time = self.get_clock().now()
            return

        # *** Ackermann physics: omega = vx * tan(steer) / wheelbase ***
        if abs(vx) > 0.01:
            max_omega = abs(vx) * math.tan(max_steer_rad) / self.wheelbase
            if abs(omega) > max_omega:
                omega = math.copysign(max_omega, omega)

        # *** MCU steering mode selection ***
        #
        # V_z mode (V_y=0): MCU computes steer = atan2(V_z, V_x).
        #   Works correctly only when V_x > 0 (forward).
        #   When V_x < 0 (reverse), atan2(V_z, negative) maps into the wrong
        #   quadrant — e.g. atan2(0, -150) ≈ ±180°, causing max left/right steer
        #   even on a straight reverse command.
        #
        # V_y mode (V_y != 0): MCU uses V_y directly as the servo angle.
        #   Must be used for ALL reverse motion to bypass the broken atan2 path.
        if vx < 0:
            cmd_vx = vx if abs(vx) >= self.reverse_min_vx else -self.reverse_min_vx
            steer_deg = math.degrees(
                math.atan2(omega * self.wheelbase, abs(cmd_vx)))
            steer_deg = max(min(steer_deg, self.steer_limit), -self.steer_limit)
            # The MCU direct-servo convention is opposite to ROS angular.z
            # while reversing. Convert only this hardware-facing branch.
            steer_command = 0.001 if abs(steer_deg) < 1e-6 else -steer_deg / 1000.0
            try:
                self.bot.set_car_motion(cmd_vx, steer_command, 0)
            except (OSError, AttributeError):
                pass
        elif abs(vx) < self.reverse_min_vx and omega != 0.0:
            steer_deg = math.degrees(
                math.atan2(omega * self.wheelbase, self.reverse_min_vx))
            steer_deg = max(min(steer_deg, self.steer_limit), -self.steer_limit)
            try:
                self.bot.set_car_motion(
                    self.reverse_min_vx, steer_deg / 1000.0, 0)
            except (OSError, AttributeError):
                pass
        else:
            # Normal forward motion: use V_z mode, MCU computes steer internally.
            try:
                self.bot.set_car_motion(vx, 0, omega)
            except (OSError, AttributeError):
                pass

        self._last_cmd_vx = vx
        self._last_cmd_omega = omega
        self._last_cmd_time = self.get_clock().now()
        self.get_logger().debug(
            'cmd_vel: vx=' + str(round(vx, 3)) + ' omega=' + str(round(omega, 3)),
            throttle_duration_sec=1.0)

    # ==================== Reset odometry service ====================
    def reset_odom_cb(self, request, response):
        """Reset odometry to origin (0, 0, 0)"""
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_th = 0.0
        self._last_imu_yaw = None
        self.get_logger().info('Odometry reset to origin')
        response.success = True
        response.message = 'Odometry reset to (0, 0, 0)'
        return response

    # ==================== Beep service ====================
    def beep_cb(self, request, response):
        duration = 100 if request.data else 0
        try:
            self.bot.set_beep(duration)
        except (OSError, AttributeError):
            pass
        response.success = True
        return response

    # ==================== Main read loop =====================
    def loop(self):
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds / 1e9
        self._last_time = now

        # Read sensors (with exception protection for serial disconnect)
        try:
            self._vx, self._vy, self._vz = self.bot.get_motion_data()
            self._ax, self._ay, self._az = self.bot.get_accelerometer_data()
            self._gx, self._gy, self._gz = self.bot.get_gyroscope_data()
            self._roll, self._pitch, self._yaw = self.bot.get_imu_attitude_data(ToAngle=False)
            self._bat = self.bot.get_battery_voltage()
        except (OSError, AttributeError) as e:
            self.get_logger().warn('Serial read error: ' + str(e), throttle_duration_sec=5.0)
            return

        # Safety: if no cmd_vel received for a while, stop the car
        cmd_age = (now - self._last_cmd_time).nanoseconds / 1e9
        if cmd_age > self._cmd_timeout and (self._last_cmd_vx != 0 or self._last_cmd_omega != 0):
            try:
                self.bot.set_car_motion(0, 0, 0)
            except (OSError, AttributeError):
                pass
            self._last_cmd_vx = 0.0
            self._last_cmd_omega = 0.0
            self.get_logger().warn('cmd_vel timeout, stopping car', throttle_duration_sec=5.0)

        self.publish_vel()
        self.publish_odom(dt)
        self.publish_imu(now)
        self.publish_battery()

    # ==================== Publishers =========================
    def publish_vel(self):
        msg = Twist()
        msg.linear.x = self._vx
        msg.angular.z = self._vz
        self.vel_pub.publish(msg)

    def publish_odom(self, dt):
        if dt <= 0 or dt > 0.5:
            return

        vx = self._vx  # m/s from encoder

        # Use IMU yaw for heading instead of wheel-based angular velocity integration.
        if self._last_imu_yaw is not None:
            yaw_delta = self._yaw - self._last_imu_yaw
            while yaw_delta > math.pi:
                yaw_delta -= 2 * math.pi
            while yaw_delta < -math.pi:
                yaw_delta += 2 * math.pi
            self._odom_th += yaw_delta
        else:
            self._odom_th = self._yaw
        self._last_imu_yaw = self._yaw

        # Position integration using encoder Vx + IMU heading
        delta_x = vx * math.cos(self._odom_th) * dt
        delta_y = vx * math.sin(self._odom_th) * dt

        self._odom_x += delta_x
        self._odom_y += delta_y

        # Angular velocity from IMU gyroscope
        omega = self._gz

        stamp = self.get_clock().now().to_msg()

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self._odom_x
        msg.pose.pose.position.y = self._odom_y
        msg.pose.pose.position.z = 0.0

        qz = math.sin(self._odom_th / 2.0)
        qw = math.cos(self._odom_th / 2.0)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        msg.twist.twist.linear.x = vx
        msg.twist.twist.angular.z = omega

        # Covariance: position from encoder (moderate), orientation from IMU (good)
        msg.pose.covariance[0] = 0.05    # x
        msg.pose.covariance[7] = 0.05    # y
        msg.pose.covariance[35] = 0.01   # yaw (IMU-based, more confident)
        msg.twist.covariance[0] = 0.02   # vx
        msg.twist.covariance[35] = 0.01  # omega (IMU gyro)

        self.odom_pub.publish(msg)

        # TF: odom -> base_footprint (50Hz, real-time for AMCL prediction)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = self._odom_x
        tf_msg.transform.translation.y = self._odom_y
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

    def publish_imu(self, now):
        msg = Imu()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.imu_frame

        # Orientation from IMU DMP
        msg.orientation.w = math.cos(self._roll/2)*math.cos(self._pitch/2)*math.cos(self._yaw/2) \
                           + math.sin(self._roll/2)*math.sin(self._pitch/2)*math.sin(self._yaw/2)
        msg.orientation.x = math.sin(self._roll/2)*math.cos(self._pitch/2)*math.cos(self._yaw/2) \
                           - math.cos(self._roll/2)*math.sin(self._pitch/2)*math.sin(self._yaw/2)
        msg.orientation.y = math.cos(self._roll/2)*math.sin(self._pitch/2)*math.cos(self._yaw/2) \
                           + math.sin(self._roll/2)*math.cos(self._pitch/2)*math.sin(self._yaw/2)
        msg.orientation.z = math.cos(self._roll/2)*math.cos(self._pitch/2)*math.sin(self._yaw/2) \
                           - math.sin(self._roll/2)*math.sin(self._pitch/2)*math.cos(self._yaw/2)

        msg.angular_velocity.x = self._gx
        msg.angular_velocity.y = self._gy
        msg.angular_velocity.z = self._gz

        msg.linear_acceleration.x = self._ax
        msg.linear_acceleration.y = self._ay
        msg.linear_acceleration.z = self._az

        # Covariance
        msg.orientation_covariance[0] = 0.001
        msg.orientation_covariance[4] = 0.001
        msg.orientation_covariance[8] = 0.001
        msg.angular_velocity_covariance[0] = 0.02
        msg.angular_velocity_covariance[4] = 0.02
        msg.angular_velocity_covariance[8] = 0.02
        msg.linear_acceleration_covariance[0] = 0.1
        msg.linear_acceleration_covariance[4] = 0.1
        msg.linear_acceleration_covariance[8] = 0.1

        self.imu_pub.publish(msg)

    def publish_battery(self):
        msg = Float32()
        msg.data = self._bat
        self.bat_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = R3PlusDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        try:
            node.bot.set_car_motion(0, 0, 0)
        except (OSError, AttributeError):
            pass
        # Release serial port lock
        if getattr(node, '_serial_locked', False):
            try:
                fcntl.flock(node.bot.ser.fileno(), fcntl.LOCK_UN)
            except (OSError, AttributeError):
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
