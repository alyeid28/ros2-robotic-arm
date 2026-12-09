import math
import time
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ContinuousJacobianControl(Node):

    def __init__(self):
        super().__init__('continuous_jacobian_control_v2')

        self.joint_order = ['joint1', 'joint2', 'joint3', 'joint4']

        self.joint_limits = np.array([
            [-3.14, 3.14],
            [-1.57, 1.57],
            [-2.20, 2.20],
            [-2.00, 2.00]
        ])

        self.current_positions = None
        self.start_time = None
        self.duration = 3.0
        self.step_duration = 0.5
        self.finished = False
        self.step_count = 0

        self.joint_subscriber = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.timer = self.create_timer(
            self.step_duration,
            self.control_loop
        )

        self.get_logger().info(
            'Physical-tip Jacobian controller initialized.'
        )

    def joint_state_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))

        if all(j in positions for j in self.joint_order):
            self.current_positions = np.array(
                [positions[j] for j in self.joint_order]
            )

    def calculate_jacobian(self, q):

        q1, q2, q3, q4 = q

        L2 = 0.15
        L3 = 0.09
        L4 = 0.06

        q23 = q2 + q3
        q234 = q23 + q4

        c1 = math.cos(q1)
        s1 = math.sin(q1)

        c2 = math.cos(q2)
        c23 = math.cos(q23)
        c234 = math.cos(q234)

        s2 = math.sin(q2)
        s23 = math.sin(q23)
        s234 = math.sin(q234)

        rho = (
            L2 * c2
            + L3 * c23
            + L4 * c234
        )

        A = (
            L2 * s2
            + L3 * s23
            + L4 * s234
        )

        return np.array([
            [
                -s1 * rho,
                -c1 * A,
                -c1 * (L3 * s23 + L4 * s234),
                -c1 * L4 * s234
            ],
            [
                c1 * rho,
                -s1 * A,
                -s1 * (L3 * s23 + L4 * s234),
                -s1 * L4 * s234
            ],
            [
                0.0,
                -rho,
                -(L3 * c23 + L4 * c234),
                -L4 * c234
            ]
        ])

    def publish_positions(self, positions):

        msg = JointTrajectory()
        msg.joint_names = self.joint_order

        point = JointTrajectoryPoint()
        point.positions = positions.tolist()
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 450000000

        msg.points.append(point)
        self.publisher.publish(msg)

    def control_loop(self):

        if self.current_positions is None:
            self.get_logger().info('Waiting for joint states...')
            return

        if self.start_time is None:
            self.start_time = time.monotonic()
            self.get_logger().info(
                'Starting controlled physical-tip movement.'
            )

        elapsed = time.monotonic() - self.start_time

        if elapsed >= self.duration:
            self.get_logger().info('Movement completed.')
            self.timer.cancel()
            self.finished = True
            return

        q = self.current_positions.copy()

        # Desired physical-tip Cartesian velocity (m/s)
        desired_velocity = np.array([0.01, 0.0, 0.0])

        J = self.calculate_jacobian(q)

        # Damped least-squares pseudoinverse
        damping = 0.01

        J_pinv = J.T @ np.linalg.inv(
            J @ J.T + damping**2 * np.eye(3)
        )

        joint_velocities = J_pinv @ desired_velocity

        # Limit joint velocities
        max_velocity = 0.20
        largest_velocity = np.max(np.abs(joint_velocities))

        if largest_velocity > max_velocity:
            joint_velocities *= max_velocity / largest_velocity

        # Calculate next position target
        new_positions = q + joint_velocities * self.step_duration

        # Enforce joint limits
        new_positions = np.clip(
            new_positions,
            self.joint_limits[:, 0],
            self.joint_limits[:, 1]
        )

        self.publish_positions(new_positions)

        self.step_count += 1

        self.get_logger().info(
            f'Step {self.step_count} | '
            f'Elapsed: {elapsed:.1f}s | '
            f'Current: {np.round(q, 3)} | '
            f'Target: {np.round(new_positions, 3)}'
        )


def main(args=None):

    rclpy.init(args=args)
    node = ContinuousJacobianControl()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
