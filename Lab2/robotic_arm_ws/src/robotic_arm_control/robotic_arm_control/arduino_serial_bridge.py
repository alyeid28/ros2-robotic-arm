import rclpy
import serial
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory


class ArduinoSerialBridge(Node):

    def __init__(self):
        super().__init__('arduino_serial_bridge')

        self.serial_port = serial.Serial(
            '/dev/ttyUSB0',
            115200,
            timeout=1
        )

        # Arduino resets when the serial port opens.
        self.get_logger().info('Waiting for Arduino...')
        import time
        time.sleep(2)

        self.serial_port.reset_input_buffer()

        self.subscription = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10
        )

        self.get_logger().info('Arduino serial bridge is ready.')

    def trajectory_callback(self, msg):

        if not msg.points:
            return

        joint_names = msg.joint_names
        positions = msg.points[0].positions

        try:
            joint1_index = joint_names.index('joint1')
            joint2_index = joint_names.index('joint2')

            q1 = positions[joint1_index]
            q2 = positions[joint2_index]

            # Convert radians to degrees.
            angle1 = int(round(90 + q1 * 180.0 / 3.14159265))
            angle2 = int(round(90 + q2 * 180.0 / 3.14159265))

            # Clamp to the Arduino's safe range.
            angle1 = max(30, min(150, angle1))
            angle2 = max(30, min(150, angle2))

            command = f'{angle1},{angle2}\n'

            self.serial_port.write(command.encode())

            self.get_logger().info(
                f'Sent to Arduino: Servo1={angle1}, Servo2={angle2}'
            )

        except ValueError:
            self.get_logger().error('Joint1 or joint2 not found.')


def main(args=None):

    rclpy.init(args=args)

    node = ArduinoSerialBridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.serial_port.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
