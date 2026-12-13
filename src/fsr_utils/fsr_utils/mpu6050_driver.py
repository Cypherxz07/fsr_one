#! /usr/bin/python3

import math
import struct
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import smbus

PWR_MGMT_1      = 0x6B
SMPLRT_DIV      = 0x19
CONFIG          = 0x1A
GYRO_CONFIG     = 0x1B
ACCEL_CONFIG    = 0x1C
INT_ENABLE      = 0x38
ACCEL_XOUT_H    = 0x3B
DEVICE_ADDRESS  = 0x68

# Full-scale settings written to the chip. The conversion factors below MUST match these.
GYRO_FS_2000DPS = 0x18   # 16.384 LSB per deg/s
ACCEL_FS_2G     = 0x00   # 16384 LSB per g

GYRO_RAD_PER_LSB  = math.radians(1.0 / 16.384)   # raw -> rad/s
ACCEL_MS2_PER_LSB = 9.80665 / 16384.0            # raw -> m/s^2


class MPU6050_Driver(Node):

    def __init__(self):
        super().__init__("mpu6050_driver")

        self.pub_ = self.create_publisher(Imu, "/imu/out", 10)
        self.frequency_ = 0.01

        self.imu_msg_ = Imu()
        self.imu_msg_.header.frame_id = "base_footprint"
        # No orientation estimate is provided; -1 tells consumers to ignore it
        self.imu_msg_.orientation_covariance[0] = -1.0

        self.gyro_bias_ = [0.0, 0.0, 0.0]   # raw counts
        self.is_connected_ = False
        self.init_i2c()
        if self.is_connected_:
            self.calibrate_gyro()

        self.timer_ = self.create_timer(self.frequency_, self.timerCallback)

    def init_i2c(self):
        self.bus_ = smbus.SMBus(1)
        try:
            self.bus_.write_byte_data(DEVICE_ADDRESS, SMPLRT_DIV, 7)
            self.bus_.write_byte_data(DEVICE_ADDRESS, PWR_MGMT_1, 1)
            self.bus_.write_byte_data(DEVICE_ADDRESS, CONFIG, 3)   # low-pass ~44 Hz, cuts motor vibration
            self.bus_.write_byte_data(DEVICE_ADDRESS, GYRO_CONFIG, GYRO_FS_2000DPS)
            self.bus_.write_byte_data(DEVICE_ADDRESS, ACCEL_CONFIG, ACCEL_FS_2G)
            self.bus_.write_byte_data(DEVICE_ADDRESS, INT_ENABLE, 1)
            self.is_connected_ = True
        except OSError:
            self.is_connected_ = False

    def read_burst(self):
        # One 14-byte read, so high and low bytes always come from the same sample
        data = self.bus_.read_i2c_block_data(DEVICE_ADDRESS, ACCEL_XOUT_H, 14)
        ax, ay, az, _temp, gx, gy, gz = struct.unpack(">7h", bytes(data))
        return ax, ay, az, gx, gy, gz

    def calibrate_gyro(self, samples=300):
        self.get_logger().info("Calibrating gyro bias, keep the robot still...")
        sums = [0.0, 0.0, 0.0]
        n = 0
        for _ in range(samples):
            try:
                _, _, _, gx, gy, gz = self.read_burst()
            except OSError:
                continue
            sums[0] += gx
            sums[1] += gy
            sums[2] += gz
            n += 1
            time.sleep(0.005)
        if n >= samples // 2:
            self.gyro_bias_ = [s / n for s in sums]
            self.get_logger().info(
                "Gyro bias (rad/s): x=%.4f y=%.4f z=%.4f"
                % tuple(b * GYRO_RAD_PER_LSB for b in self.gyro_bias_))
        else:
            self.get_logger().warn("Gyro calibration failed, running without bias correction")

    def timerCallback(self):
        if not self.is_connected_:
            self.init_i2c()
            return

        try:
            ax, ay, az, gx, gy, gz = self.read_burst()
        except OSError:
            self.is_connected_ = False
            return

        self.imu_msg_.linear_acceleration.x = ax * ACCEL_MS2_PER_LSB
        self.imu_msg_.linear_acceleration.y = ay * ACCEL_MS2_PER_LSB
        self.imu_msg_.linear_acceleration.z = az * ACCEL_MS2_PER_LSB

        self.imu_msg_.angular_velocity.x = (gx - self.gyro_bias_[0]) * GYRO_RAD_PER_LSB
        self.imu_msg_.angular_velocity.y = (gy - self.gyro_bias_[1]) * GYRO_RAD_PER_LSB
        self.imu_msg_.angular_velocity.z = (gz - self.gyro_bias_[2]) * GYRO_RAD_PER_LSB

        self.imu_msg_.header.stamp = self.get_clock().now().to_msg()
        self.pub_.publish(self.imu_msg_)


def main(args=None):
    rclpy.init(args=args)
    mpu6050_driver = MPU6050_Driver()

    rclpy.spin(mpu6050_driver)
    mpu6050_driver.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()