import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


# Robot dimensions (meters)
L2 = 0.15
L3 = 0.09
L4 = 0.06

# Since Joint 4 remains at zero, combine L3 and L4
L_DISTAL = L3 + L4

SHOULDER_HEIGHT = 0.20

# Joint limits (radians)
JOINT_LIMITS = [
    (-3.14, 3.14),   # Joint 1
    (-1.57, 1.57),   # Joint 2
    (-2.2, 2.2),     # Joint 3
    (-2.0, 2.0)      # Joint 4
]


def inverse_kinematics(x, y, z):

    q1 = math.atan2(y, x)

    r = math.sqrt(x**2 + y**2)
    h = SHOULDER_HEIGHT - z

    D = (
        r**2 + h**2 - L2**2 - L_DISTAL**2
    ) / (2 * L2 * L_DISTAL)

    # Allow small floating-point errors
    if D < -1.0 - 1e-9 or D > 1.0 + 1e-9:
        return []

    D = max(-1.0, min(1.0, D))

    solutions = []

    for q3 in [math.acos(D), -math.acos(D)]:

        q2 = (
            math.atan2(h, r)
            - math.atan2(
                L_DISTAL * math.sin(q3),
                L2 + L_DISTAL * math.cos(q3)
            )
        )

        # Joint 4 remains at zero
        q4 = 0.0

        angles = [q1, q2, q3, q4]

        valid = all(
            lower <= angle <= upper
            for angle, (lower, upper)
            in zip(angles, JOINT_LIMITS)
        )

        if valid:
            solutions.append(angles)

    return solutions


class RobotController(Node):

    def __init__(self):
        super().__init__('ik_robot_controller')

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

    def move_robot(self, angles):

        self.get_logger().info(
            'Waiting for trajectory controller...'
        )

        if not self.action_client.wait_for_server(
            timeout_sec=10.0
        ):
            self.get_logger().error(
                'Trajectory controller not available!'
            )
            return

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        point = JointTrajectoryPoint()
        point.positions = angles
        point.time_from_start.sec = 3

        goal.trajectory.points.append(point)

        self.get_logger().info(
            'Sending trajectory to robot...'
        )

        future = self.action_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Movement goal rejected!')
            return

        self.get_logger().info('Movement goal accepted!')

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self, result_future
        )

        result = result_future.result()

        if result is None:
            self.get_logger().error('No result received!')
            return

        if result.result.error_code == 0:
            self.get_logger().info(
                'Robot reached the target successfully!'
            )
        else:
            self.get_logger().error(
                f'Trajectory failed. Error code: '
                f'{result.result.error_code}'
            )


def main():

    print('\n===== AUTOMATIC IK ROBOT CONTROL =====')

    try:
        x = float(input('Target X (meters): '))
        y = float(input('Target Y (meters): '))
        z = float(input('Target Z (meters): '))

    except ValueError:
        print('Invalid input. Please enter numeric values.')
        return

    solutions = inverse_kinematics(x, y, z)

    if not solutions:
        print('\nNo valid IK solution found.')
        print('The target may be unreachable or violate joint limits.')
        return

    print('\nValid solutions:')

    for i, angles in enumerate(solutions, 1):

        print(f'\nSolution {i}:')

        for j, angle in enumerate(angles, 1):
            print(
                f'Joint {j}: {math.degrees(angle):.2f} degrees'
            )

    if len(solutions) == 1:
        selected = 0

    else:
        try:
            selected = int(
                input('\nChoose solution (1 or 2): ')
            ) - 1

        except ValueError:
            print('Invalid selection.')
            return

        if selected < 0 or selected >= len(solutions):
            print('Invalid solution number.')
            return

    selected_angles = solutions[selected]

    print('\nSending selected solution to Gazebo...')

    rclpy.init()

    controller = RobotController()

    try:
        controller.move_robot(selected_angles)

    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
