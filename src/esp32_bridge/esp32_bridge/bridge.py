#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray


class JointStatesToESP32(Node):

    def __init__(self):
        super().__init__('joint_states_to_esp32')

        # Subscribe to ROS joint states
        self.sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.callback,
            10
        )

        # Publish servo commands to ESP32
        self.pub = self.create_publisher(
            Float32MultiArray,
            '/joint_commands',
            10
        )

        # IMPORTANT: ESP32 firmware must use this exact order
        self.arm_joints = [
            'arm_base_joint',
            'shoulder_joint',
            'elbow_joint',
            'wrist_roll_joint',
            'wrist_pitch_joint',
            'right_gripper_joint'
        ]

        self.get_logger().info('ROS2 -> ESP32 joint bridge started')
        self.get_logger().info(
            'Joint order: BASE, SHOULDER, ELBOW, '
            'WRIST_ROLL, WRIST_PITCH, GRIPPER'
        )

    # ============================================================
    # Convert radians to servo degrees
    # ============================================================
    def rad_to_servo_deg(
        self,
        rad_val,
        center_deg=90.0,
        direction=1.0
    ):
        target_deg = center_deg + math.degrees(rad_val) * direction

        # Basic protection against commands outside servo range
        return max(0.0, min(180.0, target_deg))

    # ============================================================
    # Process joint states
    # ============================================================
    def callback(self, msg: JointState):

        name_to_pos = dict(zip(msg.name, msg.position))

        # Ignore messages that don't contain all six arm joints
        if any(joint not in name_to_pos for joint in self.arm_joints):
            return

        # ------------------------------------------------------------
        # 1. BASE — unchanged
        # ------------------------------------------------------------
        base_deg = self.rad_to_servo_deg(
            name_to_pos['arm_base_joint'],
            center_deg=90.0,
            direction=1.0
        )

        # ------------------------------------------------------------
        # 2. SHOULDER — reversed
        # ------------------------------------------------------------
        shoulder_deg = self.rad_to_servo_deg(
            name_to_pos['shoulder_joint'],
            center_deg=90.0,
            direction=-1.0
        )

        # ------------------------------------------------------------
        # 3. ELBOW — reversed
        # ------------------------------------------------------------
        elbow_deg = self.rad_to_servo_deg(
            name_to_pos['elbow_joint'],
            center_deg=90.0,
            direction=-1.0
        )

        # ------------------------------------------------------------
        # 4. WRIST ROLL — unchanged
        # ------------------------------------------------------------
        roll_deg = self.rad_to_servo_deg(
            name_to_pos['wrist_roll_joint'],
            center_deg=90.0,
            direction=1.0
        )

        # ------------------------------------------------------------
        # 5. WRIST PITCH — reversed
        # ------------------------------------------------------------
        pitch_deg = self.rad_to_servo_deg(
            name_to_pos['wrist_pitch_joint'],
            center_deg=90.0,
            direction=-1.0
        )

        # ------------------------------------------------------------
        # 6. GRIPPER — expanded command direction
        #
        # Assumes:
        # right_gripper_joint = 0 rad    -> servo 30 degrees
        # right_gripper_joint = -2.094 rad -> servo about 150 degrees
        #
        # This assumes 30 degrees is the closed position and
        # increasing servo angle opens the gripper.
        # ------------------------------------------------------------
        gripper_deg = self.rad_to_servo_deg(
            name_to_pos['right_gripper_joint'],
            center_deg=30.0,
            direction=-1.0
        )

        # ------------------------------------------------------------
        # Publish in the required ESP32 order
        # ------------------------------------------------------------
        out = Float32MultiArray()

        out.data = [
            float(base_deg),
            float(shoulder_deg),
            float(elbow_deg),
            float(roll_deg),
            float(pitch_deg),
            float(gripper_deg)
        ]

        self.pub.publish(out)

        # Debug output
        self.get_logger().debug(
            f'Base={base_deg:.1f}, '
            f'Shoulder={shoulder_deg:.1f}, '
            f'Elbow={elbow_deg:.1f}, '
            f'Roll={roll_deg:.1f}, '
            f'Pitch={pitch_deg:.1f}, '
            f'Gripper={gripper_deg:.1f}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = JointStatesToESP32()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()