
# pca9685.py

import board
import busio
from adafruit_pca9685 import PCA9685


class PCA9685Controller:

    def __init__(self, address=0x40, frequency=50):

        self.i2c = busio.I2C(
            board.SCL,
            board.SDA
        )

        self.pca = PCA9685(
            self.i2c,
            address=address
        )

        self.pca.frequency = frequency

        # 三顆伺服馬達使用的 PCA9685 Channel
        self.channels = [0, 1, 2]

        # 沿用原本角度轉 PWM 的範圍
        self.min_angle = 90
        self.max_angle = 225

        self.min_pulse = 700
        self.max_pulse = 1750

    def angle_to_pulse(self, angle):

        angle = max(
            self.min_angle,
            min(self.max_angle, angle)
        )

        pulse = (
            self.min_pulse
            + (angle - self.min_angle)
            * (self.max_pulse - self.min_pulse)
            / (self.max_angle - self.min_angle)
        )

        return int(pulse)

    def set_servo_angle(self, channel, angle):

        pulse_us = self.angle_to_pulse(angle)

        # 50 Hz = 每個 PWM 週期 20000 us
        duty = round(
            pulse_us * 65535 / 20000
        )

        self.pca.channels[channel].duty_cycle = duty

    def set_all_angles(self, angles):

        for channel, angle in zip(
            self.channels,
            angles
        ):
            self.set_servo_angle(channel, angle)

    def deinit(self):

        self.pca.deinit()
