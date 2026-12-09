import tkinter as tk
from tkinter import ttk, messagebox
import threading
import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ArmController(Node):

    def __init__(self):
        super().__init__('robot_arm_gui')

        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.current_positions = {}

        self.publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )

    def joint_callback(self, msg):
        self.current_positions = dict(zip(msg.name, msg.position))

    def send_positions(self, positions):

        msg = JointTrajectory()
        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = 3

        msg.points.append(point)
        self.publisher.publish(msg)


class RobotArmGUI:

    def __init__(self, root, ros_node):

        self.root = root
        self.ros_node = ros_node

        self.root.title('4-DOF Robotic Arm Controller')
        self.root.geometry('750x650')
        self.root.resizable(False, False)

        self.sliders = []
        self.angle_labels = []

        self.create_interface()
        self.update_status()

    def create_interface(self):

        title = tk.Label(
            self.root,
            text='ROBOTIC ARM CONTROL',
            font=('Arial', 20, 'bold')
        )
        title.pack(pady=15)

        connection_frame = ttk.LabelFrame(
            self.root,
            text='Robot Connection'
        )
        connection_frame.pack(fill='x', padx=20, pady=10)

        self.status_label = tk.Label(
            connection_frame,
            text='Waiting for robot...',
            font=('Arial', 11)
        )
        self.status_label.pack(pady=10)

        joint_frame = ttk.LabelFrame(
            self.root,
            text='Joint Position Control'
        )
        joint_frame.pack(fill='both', padx=20, pady=10)

        joint_descriptions = [
            'Joint 1 - Base Rotation',
            'Joint 2 - Shoulder',
            'Joint 3 - Elbow',
            'Joint 4 - Wrist'
        ]

        limits = [
            (-180, 180),
            (-90, 90),
            (-126, 126),
            (-115, 115)
        ]

        for i in range(4):

            row = ttk.Frame(joint_frame)
            row.pack(fill='x', padx=10, pady=8)

            label = ttk.Label(
                row,
                text=joint_descriptions[i],
                width=25
            )
            label.pack(side='left')

            slider = tk.Scale(
                row,
                from_=limits[i][0],
                to=limits[i][1],
                orient='horizontal',
                length=350,
                resolution=1
            )
            slider.set(0)
            slider.pack(side='left', padx=5)

            angle_label = ttk.Label(
                row,
                text='0°',
                width=8
            )
            angle_label.pack(side='left')

            slider.config(
                command=lambda value, index=i:
                self.update_angle_label(index, value)
            )

            self.sliders.append(slider)
            self.angle_labels.append(angle_label)

        button_frame = ttk.Frame(self.root)
        button_frame.pack(pady=15)

        ttk.Button(
            button_frame,
            text='SEND JOINT POSITIONS',
            command=self.send_command
        ).pack(side='left', padx=10)

        ttk.Button(
            button_frame,
            text='READ CURRENT POSITIONS',
            command=self.read_positions
        ).pack(side='left', padx=10)

        ttk.Button(
            button_frame,
            text='RESET TO ZERO',
            command=self.reset_positions
        ).pack(side='left', padx=10)

        info_frame = ttk.LabelFrame(
            self.root,
            text='Current Robot Positions'
        )
        info_frame.pack(fill='x', padx=20, pady=10)

        self.position_label = tk.Label(
            info_frame,
            text='Waiting for joint states...',
            font=('Courier', 11),
            justify='left'
        )
        self.position_label.pack(pady=10)

        ttk.Label(
            self.root,
            text='ROS 2 Humble | Gazebo | RViz2',
            font=('Arial', 9)
        ).pack(side='bottom', pady=10)

    def update_angle_label(self, index, value):
        self.angle_labels[index].config(
            text=f'{float(value):.0f}°'
        )

    def send_command(self):

        positions = [
            float(slider.get()) * 3.141592653589793 / 180.0
            for slider in self.sliders
        ]

        self.ros_node.send_positions(positions)

        messagebox.showinfo(
            'Command Sent',
            'Joint trajectory published successfully!'
        )

    def read_positions(self):

        positions = self.ros_node.current_positions

        if not positions:
            messagebox.showwarning(
                'No Feedback',
                'No joint states received yet.'
            )
            return

        for i, joint in enumerate(self.ros_node.joint_names):

            if joint in positions:
                degrees = positions[joint] * 180.0 / 3.141592653589793
                self.sliders[i].set(degrees)

    def reset_positions(self):

        for slider in self.sliders:
            slider.set(0)

        self.send_command()

    def update_status(self):

        positions = self.ros_node.current_positions

        if positions:

            self.status_label.config(
                text='CONNECTED - Receiving joint states',
                fg='green'
            )

            text = ''

            for joint in self.ros_node.joint_names:

                radians = positions[joint]
                degrees = radians * 180.0 / 3.141592653589793

                text += (
                    f'{joint}: {degrees:8.2f}°  '
                    f'({radians:7.3f} rad)\n'
                )

            self.position_label.config(text=text)

        else:

            self.status_label.config(
                text='WAITING FOR ROBOT...',
                fg='orange'
            )

        self.root.after(200, self.update_status)


def main():

    rclpy.init()

    ros_node = ArmController()

    ros_thread = threading.Thread(
        target=rclpy.spin,
        args=(ros_node,),
        daemon=True
    )
    ros_thread.start()

    root = tk.Tk()

    app = RobotArmGUI(root, ros_node)

    try:
        root.mainloop()

    finally:
        ros_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
