#!/usr/bin/env python3

import time
import math

import smbus

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu


class MPU6500Node(Node):

    # MPU6500 configuration
    ADDRESS = 0x68
    WHO_AM_I = 0x75

    PWR_MGMT_1 = 0x6B
    SMPLRT_DIV = 0x19
    CONFIG = 0x1A
    GYRO_CONFIG = 0x1B
    ACCEL_CONFIG = 0x1C
    ACCEL_CONFIG2 = 0x1D

    ACCEL_XOUT_H = 0x3B

    # Sensor sensitivities
    ACCEL_SCALE = 16384.0       # +/- 2g
    GYRO_SCALE = 131.0          # +/- 250 degrees/sec
    GRAVITY = 9.80665

    def __init__(self):
        super().__init__('mpu6500_node')

        # I2C bus
        self.bus = smbus.SMBus(1)

        # Verify sensor identity
        chip_id = self.bus.read_byte_data(
            self.ADDRESS, self.WHO_AM_I
        )

        if chip_id != 0x70:
            raise RuntimeError(
                f"MPU6500 not detected. WHO_AM_I = 0x{chip_id:02X}"
            )

        self.get_logger().info(
            f"MPU6500 detected. WHO_AM_I = 0x{chip_id:02X}"
        )

        self.configure_sensor()

        # Gyroscope bias calibration
        self.gyro_bias = [0.0, 0.0, 0.0]

        self.calibrate_gyro()

        # Publisher
        self.publisher = self.create_publisher(
            Imu,
            '/imu/data',
            qos_profile_sensor_data
        )

        # 50 Hz = 0.02 seconds
        self.timer = self.create_timer(
            0.02,
            self.publish_imu
        )

        self.get_logger().info(
            "MPU6500 publishing /imu/data at 50 Hz"
        )

    def configure_sensor(self):

        # Wake sensor and select X-gyro PLL clock
        self.bus.write_byte_data(
            self.ADDRESS,
            self.PWR_MGMT_1,
            0x01
        )

        time.sleep(0.1)

        # DLPF enabled, 1 kHz internal sample rate
        self.bus.write_byte_data(
            self.ADDRESS,
            self.CONFIG,
            0x03
        )

        # 1 kHz / (1 + 19) = 50 Hz
        self.bus.write_byte_data(
            self.ADDRESS,
            self.SMPLRT_DIV,
            19
        )

        # Gyroscope +/- 250 degrees/sec
        self.bus.write_byte_data(
            self.ADDRESS,
            self.GYRO_CONFIG,
            0x00
        )

        # Accelerometer +/- 2g
        self.bus.write_byte_data(
            self.ADDRESS,
            self.ACCEL_CONFIG,
            0x00
        )

        # Accelerometer low-pass filter
        self.bus.write_byte_data(
            self.ADDRESS,
            self.ACCEL_CONFIG2,
            0x03
        )

        time.sleep(0.1)

        self.get_logger().info(
            "MPU6500 configured for 50 Hz sampling"
        )

    @staticmethod
    def to_signed(value):

        if value >= 32768:
            value -= 65536

        return value

    def read_raw(self):

        data = self.bus.read_i2c_block_data(
            self.ADDRESS,
            self.ACCEL_XOUT_H,
            14
        )

        ax = self.to_signed(
            (data[0] << 8) | data[1]
        )

        ay = self.to_signed(
            (data[2] << 8) | data[3]
        )

        az = self.to_signed(
            (data[4] << 8) | data[5]
        )

        gx = self.to_signed(
            (data[8] << 8) | data[9]
        )

        gy = self.to_signed(
            (data[10] << 8) | data[11]
        )

        gz = self.to_signed(
            (data[12] << 8) | data[13]
        )

        return ax, ay, az, gx, gy, gz

    def calibrate_gyro(self):

        samples = 200

        gyro_sum = [0.0, 0.0, 0.0]

        self.get_logger().info(
            "Starting gyro calibration. Keep robot stationary."
        )

        for _ in range(samples):

            _, _, _, gx, gy, gz = self.read_raw()

            gyro_sum[0] += gx
            gyro_sum[1] += gy
            gyro_sum[2] += gz

            time.sleep(0.02)

        self.gyro_bias = [
            value / samples for value in gyro_sum
        ]

        self.get_logger().info(
            "Gyro calibration completed"
        )

        self.get_logger().info(
            f"Gyro bias raw: "
            f"X={self.gyro_bias[0]:.2f}, "
            f"Y={self.gyro_bias[1]:.2f}, "
            f"Z={self.gyro_bias[2]:.2f}"
        )

    def publish_imu(self):

        try:

            ax, ay, az, gx, gy, gz = self.read_raw()

            # Remove gyroscope bias
            gx -= self.gyro_bias[0]
            gy -= self.gyro_bias[1]
            gz -= self.gyro_bias[2]

            # Convert acceleration to m/s^2
            ax = (ax / self.ACCEL_SCALE) * self.GRAVITY
            ay = (ay / self.ACCEL_SCALE) * self.GRAVITY
            az = (az / self.ACCEL_SCALE) * self.GRAVITY

            # Convert gyro degrees/sec to radians/sec
            gx = math.radians(gx / self.GYRO_SCALE)
            gy = math.radians(gy / self.GYRO_SCALE)
            gz = math.radians(gz / self.GYRO_SCALE)

            msg = Imu()

            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'

            # No orientation estimate is generated
            msg.orientation_covariance[0] = -1.0

            # Axis remapping for your upside-down IMU mounting
            msg.linear_acceleration.x = ay
            msg.linear_acceleration.y = ax
            msg.linear_acceleration.z = -az

            msg.angular_velocity.x = gy
            msg.angular_velocity.y = gx
            msg.angular_velocity.z = -gz

            # Initial covariance estimates
            msg.linear_acceleration_covariance[0] = 0.04
            msg.linear_acceleration_covariance[4] = 0.04
            msg.linear_acceleration_covariance[8] = 0.04

            msg.angular_velocity_covariance[0] = 0.0004
            msg.angular_velocity_covariance[4] = 0.0004
            msg.angular_velocity_covariance[8] = 0.0004

            self.publisher.publish(msg)

        except OSError as error:

            self.get_logger().error(
                f"I2C communication error: {error}"
            )

    def destroy_node(self):

        try:
            self.bus.close()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = MPU6500Node()

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as error:
        print(f"MPU6500 driver failed: {error}")

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
