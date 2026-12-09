import math
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.executors import MultiThreadedExecutor

from robotic_arm_interfaces.action import PickAndPlace

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from robotic_arm_control.forward_kinematics import forward_kinematics
from robotic_arm_control.inverse_kinematics import (
    inverse_kinematics,
    check_joint_limits
)


JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']

STATUS_NAMES = {
    0: 'MOVING_TO_PICK',
    1: 'GRIPPER_CLOSED',
    2: 'MOVING_TO_DROP',
    3: 'GRIPPER_OPENED'
}

ARRIVAL_TOLERANCE = 0.015
TRAJECTORY_DURATION = 3.0
MOVEMENT_TIMEOUT = 30.0
FEEDBACK_RATE = 0.1


class PickAndPlaceServer(Node):

    def __init__(self):
        super().__init__('pick_and_place_server')

        self.joint_lock = threading.Lock()
        self.current_joint_positions = {}

        self.joint_state_subscriber = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.trajectory_publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.action_server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )

        self.get_logger().info(
            'Pick and Place Action Server is ready!'
        )

    # JOINT STATES

    def joint_state_callback(self, msg):
        with self.joint_lock:
            for name, position in zip(msg.name, msg.position):
                if name in JOINT_NAMES:
                    self.current_joint_positions[name] = position

    def get_current_joints(self):
        with self.joint_lock:
            if not all(
                name in self.current_joint_positions
                for name in JOINT_NAMES
            ):
                return None

            return [
                self.current_joint_positions[name]
                for name in JOINT_NAMES
            ]

    # FORWARD KINEMATICS

    def get_current_position(self):
        joints = self.get_current_joints()

        if joints is None:
            return None

        angles_deg = [
            math.degrees(angle) for angle in joints
        ]

        x, y, z, yaw, pitch = forward_kinematics(*angles_deg)

        return x, y, z

    # DISTANCE CALCULATION

    def calculate_distance(self, target):
        current_position = self.get_current_position()

        if current_position is None:
            return None

        dx = target.x - current_position[0]
        dy = target.y - current_position[1]
        dz = target.z - current_position[2]

        distance = math.sqrt(dx**2 + dy**2 + dz**2)

        return int(round(distance * 1000))

    # INVERSE KINEMATICS

    def select_ik_solution(self, target):
        solutions = inverse_kinematics(
            target.x,
            target.y,
            target.z
        )

        valid_solutions = [
            solution
            for solution in solutions
            if check_joint_limits(solution)
        ]

        if not valid_solutions:
            return None

        current_joints = self.get_current_joints()

        if current_joints is None:
            return valid_solutions[0]

        def joint_distance(solution):
            return sum(
                (solution[f'q{i + 1}'] - current_joints[i]) ** 2
                for i in range(4)
            )

        return min(valid_solutions, key=joint_distance)

    # TRAJECTORY PUBLISHING

    def publish_trajectory(self, solution):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES

        point = JointTrajectoryPoint()

        point.positions = [
            solution['q1'],
            solution['q2'],
            solution['q3'],
            solution['q4']
        ]

        point.time_from_start = Duration(
            sec=int(TRAJECTORY_DURATION),
            nanosec=0
        )

        msg.points.append(point)
        self.trajectory_publisher.publish(msg)

        self.get_logger().info('Joint trajectory published.')

    # FEEDBACK

    def publish_feedback(self, goal_handle, status, distance):
        feedback = PickAndPlace.Feedback()

        feedback.status = status
        feedback.status_name = STATUS_NAMES[status]
        feedback.distance = distance

        goal_handle.publish_feedback(feedback)

    # WAIT FOR TARGET

    def wait_for_target(self, goal_handle, target, status):
        start_time = time.monotonic()

        while rclpy.ok():

            if goal_handle.is_cancel_requested:
                return False

            distance = self.calculate_distance(target)

            if distance is not None:
                self.publish_feedback(
                    goal_handle,
                    status,
                    distance
                )

                if distance <= ARRIVAL_TOLERANCE * 1000:
                    return True

            if time.monotonic() - start_time > MOVEMENT_TIMEOUT:
                self.get_logger().error(
                    'Movement timeout: target was not reached.'
                )
                return False

            time.sleep(FEEDBACK_RATE)

        return False

    # ACTION CALLBACKS

    def goal_callback(self, goal_request):
        self.get_logger().info(
            'Received a new Pick and Place goal.'
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancellation requested.')
        return CancelResponse.ACCEPT

    # ACTION EXECUTION

    def execute_callback(self, goal_handle):
        result = PickAndPlace.Result()

        pick_pose = goal_handle.request.pick_pose
        drop_pose = goal_handle.request.drop_pose

        if self.get_current_joints() is None:
            self.get_logger().error('No joint states received.')

            result.success = False
            goal_handle.abort()
            return result

        # STATUS 0: MOVE TO PICK

        self.get_logger().info('MOVING_TO_PICK')

        pick_solution = self.select_ik_solution(pick_pose.position)

        if pick_solution is None:
            self.get_logger().error(
                'Pick position is unreachable or outside joint limits.'
            )

            result.success = False
            goal_handle.abort()
            return result

        self.publish_trajectory(pick_solution)

        if not self.wait_for_target(
            goal_handle, pick_pose.position, 0
        ):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()

            result.success = False
            return result

        # STATUS 1: CLOSE GRIPPER

        self.get_logger().info('GRIPPER_CLOSED')

        self.publish_feedback(goal_handle, 1, 0)
        time.sleep(1.0)

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.success = False
            return result

        # STATUS 2: MOVE TO DROP

        self.get_logger().info('MOVING_TO_DROP')

        drop_solution = self.select_ik_solution(drop_pose.position)

        if drop_solution is None:
            self.get_logger().error(
                'Drop position is unreachable or outside joint limits.'
            )

            result.success = False
            goal_handle.abort()
            return result

        self.publish_trajectory(drop_solution)

        if not self.wait_for_target(
            goal_handle, drop_pose.position, 2
        ):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()

            result.success = False
            return result

        # STATUS 3: OPEN GRIPPER

        self.get_logger().info('GRIPPER_OPENED')

        self.publish_feedback(goal_handle, 3, 0)
        time.sleep(1.0)

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.success = False
            return result

        # SUCCESS

        result.success = True
        goal_handle.succeed()

        self.get_logger().info(
            'Pick and Place operation completed successfully!'
        )

        return result


def main(args=None):
    rclpy.init(args=args)

    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
