#!/usr/bin/env python3
"""
Remove gyro bias before the EKF (zero-velocity update).

A MEMS gyro reports a small non-zero rate even when still (bias). The EKF trusts the gyro for
heading, so an uncorrected bias of 0.0005 rad/s turned into 4 deg of heading error and 3.5 m of
position error over a 73 m mapping tour (Day 6). Whenever the wheels report that the robot is
stopped, every gyro reading is pure bias plus noise: this node averages them and subtracts that.

    /imu (raw)  +  /diff_drive_controller/odom (stopped?)  ->  /imu/corrected  ->  EKF
"""
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class BiasEstimator:
    """Running mean of gyro readings taken while stationary. Pure logic, unit-tested."""

    def __init__(self, min_samples=100, window=2000):
        self.min_samples, self.window = min_samples, window
        self.n = 0
        self.bias = [0.0, 0.0, 0.0]

    def add_stationary(self, wx, wy, wz):
        # Cumulative mean up to `window` samples, then exponential: follows slow thermal drift.
        self.n = min(self.n + 1, self.window)
        k = 1.0 / self.n
        self.bias = [b + k * (w - b) for b, w in zip(self.bias, (wx, wy, wz))]

    @property
    def ready(self):
        return self.n >= self.min_samples

    def correct(self, wx, wy, wz):
        if not self.ready:
            return wx, wy, wz
        return wx - self.bias[0], wy - self.bias[1], wz - self.bias[2]


class ImuBiasNode(Node):

    def __init__(self):
        super().__init__('imu_bias_estimator')
        self.stop_lin = self.declare_parameter('stationary_linear', 0.002).value    # m/s
        self.stop_ang = self.declare_parameter('stationary_angular', 0.002).value   # rad/s
        self.hold = self.declare_parameter('stationary_hold', 0.5).value            # s
        self.est = BiasEstimator(self.declare_parameter('min_samples', 100).value)
        self.stopped_since = None
        self.pub = self.create_publisher(Imu, '/imu/corrected', qos_profile_sensor_data)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self._odom, 10)
        self.create_subscription(Imu, '/imu', self._imu, qos_profile_sensor_data)
        self._was_ready = False

    def _odom(self, msg):
        t = msg.twist.twist
        still = abs(t.linear.x) < self.stop_lin and abs(t.angular.z) < self.stop_ang
        now = self.get_clock().now().nanoseconds * 1e-9
        if not still:
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = now

    def _stationary(self):
        if self.stopped_since is None:
            return False
        return self.get_clock().now().nanoseconds * 1e-9 - self.stopped_since >= self.hold

    def _imu(self, msg):
        w = msg.angular_velocity
        if self._stationary():
            self.est.add_stationary(w.x, w.y, w.z)
        w.x, w.y, w.z = self.est.correct(w.x, w.y, w.z)
        if self.est.ready and not self._was_ready:
            self._was_ready = True
            self.get_logger().info('gyro bias estimated: z = %.5f rad/s' % self.est.bias[2])
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImuBiasNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
