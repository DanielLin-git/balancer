"""Find and measure the feasible theta/phi range of the 3-arm platform.

The scan uses CONTROLLER.kinema_inv() as the authoritative inverse kinematics.
A target is sent ONLY when all three returned servo commands are within
SERVO_MIN_DEG..SERVO_MAX_DEG. Invalid targets are skipped without any UART
write. IMU deltas are measured relative to the level-pose reading for each test.

This is a physical actuator test. Remove the ball, keep clear of the linkage,
and supervise the mechanism throughout.
"""
import csv
import math
import os
import statistics
import time
from datetime import datetime

from controller import CONTROLLER
from uart import UART
from mpu6500_reader import MPU6500


# ------------------------ User settings ------------------------
I2C_BUS = 1
MPU_ADDRESS = 0x68
IMU_RATE_HZ = 200.0
CALIBRATION_SECONDS = 3.0

ENABLE_MOTOR_OUTPUT = True

# Hard servo command limits. Out-of-range IK results are REJECTED, not clamped.
SERVO_MIN_DEG = 90.0
SERVO_MAX_DEG = 220.0

# Search each independent axis from 0 to this magnitude, in both directions.
# This is a search ceiling, not a command angle. Increase only after checking
# the mechanism's physical clearance.
MAX_SCAN_DEG = 30.0
BOUNDARY_SEARCH_STEP_DEG = 0.5

# Actually move through valid targets at this interval, plus the exact
# largest valid point found in each direction.
MEASURE_STEP_DEG = 2.0

# Extra combined-axis tests. Any combination whose IK is invalid or whose
# servo angles exceed the limits is automatically skipped.
COMBINED_TESTS_DEG = [
    (9.0, 9.0),
    (9.0, -9.0),
    (-9.0, 9.0),
    (-9.0, -9.0),
]

CENTER_SETTLE_S = 2.0
TARGET_HOLD_S = 4.0
STABLE_WINDOW_S = 0.75
RETURN_TO_LEVEL_ON_NORMAL_END = True
CSV_DIRECTORY = "."
# ---------------------------------------------------------------


def validate_angles(angles, label):
    if angles is None or len(angles) != 3:
        return None, "IK 無解或伺服角度範圍內沒有可用解"

    values = [float(a) for a in angles]
    for servo_id, angle in enumerate(values, start=1):
        if not math.isfinite(angle):
            return None, f"Servo {servo_id} 角度不是有限數值"
        if angle < SERVO_MIN_DEG or angle > SERVO_MAX_DEG:
            return None, (
                f"Servo {servo_id}={angle:.3f}° 超出 "
                f"{SERVO_MIN_DEG:.1f}°～{SERVO_MAX_DEG:.1f}°"
            )
    return values, None


def solve_target(controller, theta_deg, phi_deg, reference_angles):
    """Solve from the same level reference to keep IK branch selection stable."""
    controller.prev_motor_angles = list(reference_angles)
    raw = controller.kinema_inv(
        math.radians(theta_deg),
        math.radians(phi_deg),
        controller.pz_ini,
    )
    return validate_angles(
        raw, f"theta={theta_deg:+.2f}, phi={phi_deg:+.2f}"
    )


def send_all(controller, uart, angles):
    checked, error = validate_angles(angles, "send_all")
    if error:
        raise ValueError(f"拒絕送出馬達命令：{error}")
    # The full triplet is validated before the first UART write.
    for servo_id, angle in enumerate(checked, start=1):
        controller.send_angle_to_motor(uart, servo_id, angle)
    controller.prev_motor_angles = checked.copy()
    return checked


def find_axis_limit(controller, axis, sign, reference_angles):
    """Find the largest feasible single-axis target by fine preflight scan."""
    largest = 0.0
    largest_angles = list(reference_angles)
    count = int(round(MAX_SCAN_DEG / BOUNDARY_SEARCH_STEP_DEG))

    for index in range(1, count + 1):
        magnitude = index * BOUNDARY_SEARCH_STEP_DEG
        value = sign * magnitude
        theta_deg, phi_deg = (
            (value, 0.0) if axis == "theta" else (0.0, value)
        )
        angles, error = solve_target(
            controller, theta_deg, phi_deg, reference_angles
        )
        if error is None:
            largest = magnitude
            largest_angles = angles

    return largest, largest_angles


def build_measurement_targets(controller, reference_angles):
    print("\n開始搜尋 IK 可行範圍（這一步只計算，不會驅動馬達）")
    limits = {}
    for axis in ("theta", "phi"):
        for sign, suffix in ((1.0, "+"), (-1.0, "-")):
            maximum, angles = find_axis_limit(
                controller, axis, sign, reference_angles
            )
            limits[(axis, sign)] = maximum
            print(
                f"{axis:5s} {suffix}: 最大可行目標約 {maximum:.2f}° "
                f"| motors={[round(x, 2) for x in angles]}"
            )
            if maximum >= MAX_SCAN_DEG - 1e-9:
                print(
                    f"警告：{axis} {suffix} 搜尋到達 MAX_SCAN_DEG="
                    f"{MAX_SCAN_DEG:.1f}°，這不是已確認的機構極限。"
                )

    targets = []

    # Independent theta and phi sweeps, both signs.
    for axis in ("theta", "phi"):
        for sign, suffix in ((1.0, "plus"), (-1.0, "minus")):
            maximum = limits[(axis, sign)]
            values = []
            n = int(maximum // MEASURE_STEP_DEG)
            for i in range(1, n + 1):
                values.append(i * MEASURE_STEP_DEG)
            if maximum > 0 and (
                not values or abs(values[-1] - maximum) > 1e-6
            ):
                values.append(maximum)

            for magnitude in values:
                value = sign * magnitude
                if axis == "theta":
                    theta_deg, phi_deg = value, 0.0
                else:
                    theta_deg, phi_deg = 0.0, value
                name = f"{axis}_{suffix}_{abs(value):.1f}deg"
                angles, error = solve_target(
                    controller, theta_deg, phi_deg, reference_angles
                )
                if error is None:
                    targets.append((name, theta_deg, phi_deg, angles))
                else:
                    print(f"跳過 {name}: {error}")

    # Add larger combined-axis poses if they are feasible.
    for theta_deg, phi_deg in COMBINED_TESTS_DEG:
        name = f"combined_theta{theta_deg:+.1f}_phi{phi_deg:+.1f}"
        angles, error = solve_target(
            controller, theta_deg, phi_deg, reference_angles
        )
        if error is None:
            targets.append((name, theta_deg, phi_deg, angles))
        else:
            print(f"跳過 {name}: {error}")

    # Remove duplicate targets while preserving order.
    unique = []
    seen = set()
    for item in targets:
        key = (round(item[1], 4), round(item[2], 4))
        if key not in seen:
            seen.add(key)
            unique.append(item)

    return limits, unique


def collect_phase(imu, duration_s):
    """Collect IMU data and return samples plus robust median angle estimates."""
    start = time.monotonic()
    period = 1.0 / IMU_RATE_HZ
    next_sample = start
    rows = []
    stable_theta = []
    stable_phi = []

    while True:
        now = time.monotonic()
        elapsed = now - start
        if elapsed >= duration_s:
            break

        raw = imu.read_raw()
        sample_time = time.monotonic()
        sample = imu.update_attitude(raw, timestamp=sample_time)
        row = {
            "elapsed_s": elapsed,
            "monotonic_s": sample_time,
            "theta_imu_deg": sample.get("theta_deg", ""),
            "phi_imu_deg": sample.get("phi_deg", ""),
            "theta_acc_deg": sample.get("theta_acc_deg", ""),
            "phi_acc_deg": sample.get("phi_acc_deg", ""),
            "ax_g": sample.get("ax_g", ""),
            "ay_g": sample.get("ay_g", ""),
            "az_g": sample.get("az_g", ""),
            "gx_dps": sample.get("gx_dps", ""),
            "gy_dps": sample.get("gy_dps", ""),
            "gz_dps": sample.get("gz_dps", ""),
            "imu_dt_s": sample.get("dt", ""),
        }
        rows.append(row)

        if elapsed >= duration_s - STABLE_WINDOW_S:
            if isinstance(row["theta_imu_deg"], (int, float)):
                stable_theta.append(row["theta_imu_deg"])
            if isinstance(row["phi_imu_deg"], (int, float)):
                stable_phi.append(row["phi_imu_deg"])

        next_sample += period
        sleep_time = next_sample - time.monotonic()
        if sleep_time > 0:
            time.sleep(sleep_time)

    theta_med = statistics.median(stable_theta) if stable_theta else float("nan")
    phi_med = statistics.median(stable_phi) if stable_phi else float("nan")
    return rows, theta_med, phi_med


def write_phase(writer, rows, step_index, step_name, phase,
                theta_target, phi_target, motor_angles, baseline_theta,
                baseline_phi):
    for row in rows:
        theta_value = row["theta_imu_deg"]
        phi_value = row["phi_imu_deg"]
        writer.writerow({
            "wall_time": datetime.now().isoformat(timespec="milliseconds"),
            "monotonic_s": row["monotonic_s"],
            "step_index": step_index,
            "step_name": step_name,
            "phase": phase,
            "phase_elapsed_s": row["elapsed_s"],
            "theta_target_deg": theta_target,
            "phi_target_deg": phi_target,
            "motor1_target_deg": motor_angles[0],
            "motor2_target_deg": motor_angles[1],
            "motor3_target_deg": motor_angles[2],
            "theta_imu_deg": theta_value,
            "phi_imu_deg": phi_value,
            "theta_delta_from_level_deg": (
                theta_value - baseline_theta
                if isinstance(theta_value, (int, float)) else ""
            ),
            "phi_delta_from_level_deg": (
                phi_value - baseline_phi
                if isinstance(phi_value, (int, float)) else ""
            ),
            "theta_acc_deg": row["theta_acc_deg"],
            "phi_acc_deg": row["phi_acc_deg"],
            "ax_g": row["ax_g"],
            "ay_g": row["ay_g"],
            "az_g": row["az_g"],
            "gx_dps": row["gx_dps"],
            "gy_dps": row["gy_dps"],
            "gz_dps": row["gz_dps"],
            "imu_dt_s": row["imu_dt_s"],
        })


def main():
    controller = CONTROLLER()
    controller.prev_motor_angles = [180.0, 180.0, 180.0]

    # Solve level pose and preflight the entire sweep before opening UART.
    level_angles, error = solve_target(
        controller, 0.0, 0.0, [180.0, 180.0, 180.0]
    )
    if error:
        raise RuntimeError(f"水平姿態 IK 無法通過馬達範圍檢查：{error}")

    limits, targets = build_measurement_targets(controller, level_angles)

    print("\n預計實際執行的合法姿態：")
    for index, (name, theta_deg, phi_deg, angles) in enumerate(targets, start=1):
        print(
            f"[{index:02d}] {name:32s} "
            f"target=({theta_deg:+.1f}°, {phi_deg:+.1f}°) "
            f"motors={[round(x, 2) for x in angles]}"
        )
    print(f"\n合法測試點共 {len(targets)} 組；超出範圍的點不會送出命令。")

    uart = UART()
    imu = None
    uart_ready = False
    csv_file = None

    try:
        if ENABLE_MOTOR_OUTPUT:
            print(
                "\n安全確認：請卸除球、固定底座、確認所有連桿在整個測試範圍"
                "內不會碰撞或卡死，並準備隨時中止。"
            )
            input("確認安全後按 Enter 開始；Ctrl+C 中止...")
            uart.uart_setup()
            uart_ready = True
            send_all(controller, uart, level_angles)
            time.sleep(CENTER_SETTLE_S)
        else:
            print("ENABLE_MOTOR_OUTPUT=False：只讀取/計算，不會驅動馬達。")

        imu = MPU6500(
            bus_number=I2C_BUS,
            address=MPU_ADDRESS,
            sample_rate_hz=IMU_RATE_HZ,
            complementary_tau=0.50,
        )
        who = imu.initialize()
        print(f"MPU6500 WHO_AM_I = 0x{who:02X}")
        print("請確認平台處於你要定義的基準姿態並保持靜止，開始 IMU 校正。")
        imu.calibrate(
            duration_s=CALIBRATION_SECONDS,
            sample_period_s=1.0 / IMU_RATE_HZ,
        )

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(
            CSV_DIRECTORY, f"ik_limit_sweep_{stamp}.csv"
        )
        csv_file = open(csv_path, "w", newline="", encoding="utf-8")
        columns = [
            "wall_time", "monotonic_s", "step_index", "step_name", "phase",
            "phase_elapsed_s", "theta_target_deg", "phi_target_deg",
            "motor1_target_deg", "motor2_target_deg", "motor3_target_deg",
            "theta_imu_deg", "phi_imu_deg",
            "theta_delta_from_level_deg", "phi_delta_from_level_deg",
            "theta_acc_deg", "phi_acc_deg", "ax_g", "ay_g", "az_g",
            "gx_dps", "gy_dps", "gz_dps", "imu_dt_s",
        ]
        writer = csv.DictWriter(csv_file, fieldnames=columns)
        writer.writeheader()

        print(f"\nCSV：{os.path.abspath(csv_path)}")
        print("開始測試。每個目標都先量測 level 基準，再執行合法 IK 命令。")

        for index, (name, theta_deg, phi_deg, angles) in enumerate(
            targets, start=1
        ):
            # Re-check immediately before motion; never rely only on preflight.
            checked, error = solve_target(
                controller, theta_deg, phi_deg, level_angles
            )
            if error:
                print(f"\n[{index}/{len(targets)}] 跳過 {name}: {error}")
                continue

            if ENABLE_MOTOR_OUTPUT:
                send_all(controller, uart, level_angles)
            print(f"\n[{index}/{len(targets)}] {name}: 回基準姿態")
            level_rows, base_theta, base_phi = collect_phase(
                imu, CENTER_SETTLE_S
            )
            write_phase(
                writer, level_rows, index, name, "level_reference",
                0.0, 0.0, level_angles, base_theta, base_phi
            )

            if ENABLE_MOTOR_OUTPUT:
                send_all(controller, uart, checked)

            print(
                f"[{index}/{len(targets)}] {name}: "
                f"target=({theta_deg:+.1f}°, {phi_deg:+.1f}°), "
                f"motors={[round(x, 2) for x in checked]}, "
                f"level_IMU=({base_theta:+.2f}°, {base_phi:+.2f}°)"
            )
            target_rows, measured_theta, measured_phi = collect_phase(
                imu, TARGET_HOLD_S
            )
            write_phase(
                writer, target_rows, index, name, "target_hold",
                theta_deg, phi_deg, checked, base_theta, base_phi
            )
            csv_file.flush()

            print(
                f"    IMU relative change: "
                f"dTheta={measured_theta - base_theta:+.2f}°, "
                f"dPhi={measured_phi - base_phi:+.2f}°"
            )

        if ENABLE_MOTOR_OUTPUT and RETURN_TO_LEVEL_ON_NORMAL_END:
            print("\n正常完成，返回 IK 基準姿態。")
            send_all(controller, uart, level_angles)
            time.sleep(1.0)

        print(f"\n測試完成。CSV：{os.path.abspath(csv_path)}")
        print("IK 可行範圍（命令角度限制下）：")
        for (axis, sign), maximum in limits.items():
            print(f"  {axis} {'+' if sign > 0 else '-'}: {maximum:.2f}°")

    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止後續測試。馬達會保持最後收到的命令位置。")
    finally:
        if csv_file is not None:
            csv_file.close()
        if imu is not None:
            try:
                imu.close()
            except Exception as exc:
                print(f"MPU6500 close error: {exc}")
        if uart_ready:
            try:
                uart.close()
            except Exception as exc:
                print(f"UART close error: {exc}")
        print("程式結束。")


if __name__ == "__main__":
    main()
