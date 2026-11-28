"""MPU6500 reader for the ball-balancing platform.

Mounting: PCB horizontal, components up; sensor +X/+Y align with platform +X/+Y.
Small-angle convention matched to controller.kinema_inv():
theta about +X, phi about +Y.
Verify signs with physical +/- tilt tests before using the measurements for control.
"""
import math
import time
from smbus2 import SMBus


class MPU6500:
    WHO_AM_I = 0x75
    PWR_MGMT_1 = 0x6B
    SMPLRT_DIV = 0x19
    CONFIG = 0x1A
    GYRO_CONFIG = 0x1B
    ACCEL_CONFIG = 0x1C
    ACCEL_CONFIG_2 = 0x1D
    ACCEL_XOUT_H = 0x3B

    ACCEL_LSB_PER_G = 16384.0       # ±2 g
    GYRO_LSB_PER_DPS = 131.0       # ±250 deg/s

    def __init__(self, bus_number=1, address=0x68,
                 sample_rate_hz=200.0, complementary_tau=0.50):
        self.address = address
        self.bus = SMBus(bus_number)
        self.sample_rate_hz = float(sample_rate_hz)
        self.complementary_tau = float(complementary_tau)
        self.gyro_bias_dps = [0.0, 0.0, 0.0]
        self.accel_zero_theta_deg = 0.0
        self.accel_zero_phi_deg = 0.0
        self.theta_deg = 0.0
        self.phi_deg = 0.0
        self.last_update_time = None
        self.initialized = False
        self.calibrated = False

    @staticmethod
    def _signed_word(high, low):
        value = (int(high) << 8) | int(low)
        return value - 65536 if value >= 32768 else value

    def _write(self, reg, value):
        self.bus.write_byte_data(self.address, reg, value)

    def initialize(self):
        who = self.bus.read_byte_data(self.address, self.WHO_AM_I)
        if who != 0x71:
            raise RuntimeError(
                f"WHO_AM_I=0x{who:02X}; expected MPU6500 value 0x70. "
                "Check chip, wiring and I2C address."
            )
        self._write(self.PWR_MGMT_1, 0x01)  # wake, PLL clock
        time.sleep(0.10)
        self._write(self.GYRO_CONFIG, 0x00)  # ±250 deg/s
        self._write(self.ACCEL_CONFIG, 0x00)  # ±2 g
        self._write(self.CONFIG, 0x03)  # gyro DLPF
        self._write(self.ACCEL_CONFIG_2, 0x03)  # accel DLPF
        divider = max(0, min(255, round(1000.0 / self.sample_rate_hz) - 1))
        self._write(self.SMPLRT_DIV, divider)  # 1 kHz/(1+divider)
        self.initialized = True
        return who

    def read_raw(self):
        if not self.initialized:
            raise RuntimeError("Call initialize() first")
        d = self.bus.read_i2c_block_data(
            self.address, self.ACCEL_XOUT_H, 14
        )
        return {
            "ax_raw": self._signed_word(d[0], d[1]),
            "ay_raw": self._signed_word(d[2], d[3]),
            "az_raw": self._signed_word(d[4], d[5]),
            "temp_c": self._signed_word(d[6], d[7]) / 333.87 + 21.0,
            "gx_raw": self._signed_word(d[8], d[9]),
            "gy_raw": self._signed_word(d[10], d[11]),
            "gz_raw": self._signed_word(d[12], d[13]),
        }

    @staticmethod
    def _accel_angles(ax_g, ay_g, az_g):
        # Based on the stated board mounting and the controller's small-angle
        # rotation convention. Confirm sign and cross-axis mapping physically.
        theta = math.degrees(math.atan2(ay_g, az_g))
        phi = math.degrees(
            math.atan2(-ax_g, math.sqrt(ay_g * ay_g + az_g * az_g))
        )
        return theta, phi

    def calibrate(self, duration_s=3.0, sample_period_s=0.005):
        """Keep the platform level and motionless during this operation."""
        if not self.initialized:
            raise RuntimeError("Call initialize() first")
        print(f"Keep platform level and still for {duration_s:.1f}s: calibrating IMU...")
        gyro_sum = [0.0, 0.0, 0.0]
        theta_list, phi_list = [], []
        count = 0
        end_time = time.monotonic() + duration_s

        while time.monotonic() < end_time:
            r = self.read_raw()
            ax = r["ax_raw"] / self.ACCEL_LSB_PER_G
            ay = r["ay_raw"] / self.ACCEL_LSB_PER_G
            az = r["az_raw"] / self.ACCEL_LSB_PER_G
            gyro_sum[0] += r["gx_raw"] / self.GYRO_LSB_PER_DPS
            gyro_sum[1] += r["gy_raw"] / self.GYRO_LSB_PER_DPS
            gyro_sum[2] += r["gz_raw"] / self.GYRO_LSB_PER_DPS
            th, ph = self._accel_angles(ax, ay, az)
            theta_list.append(th)
            phi_list.append(ph)
            count += 1
            time.sleep(sample_period_s)

        if count < 30:
            raise RuntimeError(f"Too few calibration samples: {count}")
        self.gyro_bias_dps = [v / count for v in gyro_sum]
        self.accel_zero_theta_deg = sum(theta_list) / count
        self.accel_zero_phi_deg = sum(phi_list) / count
        self.theta_deg = self.phi_deg = 0.0
        self.last_update_time = time.monotonic()
        self.calibrated = True
        print(
            f"Calibration complete ({count} samples); gyro bias deg/s="
            f"{self.gyro_bias_dps}; accel zero theta/phi="
            f"{self.accel_zero_theta_deg:.3f}/{self.accel_zero_phi_deg:.3f} deg"
        )
        return {
            "samples": count,
            "gyro_bias_dps": self.gyro_bias_dps.copy(),
            "accel_zero_theta_deg": self.accel_zero_theta_deg,
            "accel_zero_phi_deg": self.accel_zero_phi_deg,
        }

    def update_attitude(self, raw=None, timestamp=None):
        if not self.calibrated:
            raise RuntimeError("Call calibrate() first")
        if raw is None:
            raw = self.read_raw()
        now = time.monotonic() if timestamp is None else timestamp

        ax = raw["ax_raw"] / self.ACCEL_LSB_PER_G
        ay = raw["ay_raw"] / self.ACCEL_LSB_PER_G
        az = raw["az_raw"] / self.ACCEL_LSB_PER_G
        theta_a, phi_a = self._accel_angles(ax, ay, az)
        theta_a -= self.accel_zero_theta_deg
        phi_a -= self.accel_zero_phi_deg

        dt = now - self.last_update_time if self.last_update_time is not None else 0.0
        self.last_update_time = now
        if not (0.0 < dt <= 0.1):
            dt = 0.0

        gx = raw["gx_raw"] / self.GYRO_LSB_PER_DPS
        gy = raw["gy_raw"] / self.GYRO_LSB_PER_DPS
        gz = raw["gz_raw"] / self.GYRO_LSB_PER_DPS
        theta_rate = gx - self.gyro_bias_dps[0]
        phi_rate = gy - self.gyro_bias_dps[1]

        if dt > 0:
            alpha = self.complementary_tau / (self.complementary_tau + dt)
            self.theta_deg = (
                alpha * (self.theta_deg + theta_rate * dt)
                + (1.0 - alpha) * theta_a
            )
            self.phi_deg = (
                alpha * (self.phi_deg + phi_rate * dt)
                + (1.0 - alpha) * phi_a
            )
        else:
            self.theta_deg, self.phi_deg = theta_a, phi_a

        return {
            **raw,
            "timestamp": now,
            "dt": dt,
            "ax_g": ax, "ay_g": ay, "az_g": az,
            "gx_dps": gx, "gy_dps": gy, "gz_dps": gz,
            "theta_acc_deg": theta_a,
            "phi_acc_deg": phi_a,
            "theta_deg": self.theta_deg,
            "phi_deg": self.phi_deg,
        }

    def close(self):
        if self.bus is not None:
            self.bus.close()
            self.bus = None
