"""
Settle AMCL in place after a new initial pose.

After "2D Pose Estimate" AMCL keeps the clicked pose and its wide spread until
the robot moves 0.1 m or turns 0.1 rad (update_min_d / update_min_a), so a
standing robot stays unsure (2026-10-20: std 0.29 m / 8.2 deg). This node
asks AMCL for in-place filter updates (/request_nomotion_update: one update on
the next scan per call) until /amcl_pose is within target_position_std and
target_yaw_std_deg, or gives up after max_updates. By hand, 20 updates took
AMCL from 0.29 m / 8.2 deg to 0.10 m / 1.1 deg.
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Empty


class AmclSettle(Node):

    def __init__(self):
        super().__init__('amcl_settle')
        # Reachable in place: AMCL settled to 0.10-0.12 m and 1.1-1.9 deg
        # (2026-10-20)
        self._target_position_std = float(
            self.declare_parameter('target_position_std', 0.15).value)
        self._target_yaw_std = math.radians(float(
            self.declare_parameter('target_yaw_std_deg', 2.0).value))
        period = float(self.declare_parameter('period', 0.25).value)
        # At least this many updates, so a pose from before the new initial
        # pose cannot end the settling
        self._min_updates = int(self.declare_parameter('min_updates', 5).value)
        self._max_updates = int(self.declare_parameter('max_updates', 60).value)

        self._client = self.create_client(Empty, 'request_nomotion_update')
        # AMCL latches its pose
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            PoseWithCovarianceStamped, 'initialpose', self._on_initial_pose, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl_pose, latched)
        self.create_timer(period, self._tick)

        self._settling = False
        self._sent = 0
        self._pending = None
        self._std = None                # (position m, yaw rad) of the latest /amcl_pose
        self._fresh_pose = False        # a /amcl_pose arrived since the last request

        self.get_logger().info(
            f'Settles AMCL after each initial pose: up to {self._max_updates} in-place updates '
            f'until std <= {self._target_position_std:.2f} m, '
            f'{math.degrees(self._target_yaw_std):.1f} deg')

    def _std_text(self):
        if self._std is None:
            return 'no /amcl_pose yet'
        return f'std {self._std[0]:.2f} m, {math.degrees(self._std[1]):.1f} deg'

    def _on_initial_pose(self, _msg):
        self._settling = True
        self._sent = 0
        self._fresh_pose = False
        self.get_logger().info('New initial pose: asking AMCL for in-place updates')

    def _on_amcl_pose(self, msg):
        cov = msg.pose.covariance
        self._std = (math.sqrt(max(cov[0], cov[7])), math.sqrt(cov[35]))
        self._fresh_pose = True

    def _tick(self):
        if not self._settling:
            return
        if (self._sent >= self._min_updates and self._fresh_pose
                and self._std[0] <= self._target_position_std
                and self._std[1] <= self._target_yaw_std):
            self._settling = False
            self.get_logger().info(
                f'AMCL settled after {self._sent} in-place updates: {self._std_text()}')
            return
        if self._sent >= self._max_updates:
            self._settling = False
            self.get_logger().warn(
                f'AMCL still at {self._std_text()} after {self._sent} in-place updates: '
                'check the initial pose, or walk the robot a few metres')
            return
        if self._pending is not None and not self._pending.done():
            return
        if not self._client.service_is_ready():
            self.get_logger().warn(
                'Waiting for /request_nomotion_update (is AMCL active?)',
                throttle_duration_sec=5.0)
            return
        self._pending = self._client.call_async(Empty.Request())
        self._sent += 1
        self._fresh_pose = False


def main():
    rclpy.init()
    node = AmclSettle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
