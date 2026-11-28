#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IK 離線測試：不開相機、不連 UART、不送馬達命令。
以 tilt_gain 產生 theta/phi，再呼叫既有 CONTROLLER.kinema_inv()，
並檢查每支連桿的幾何長度閉合誤差。

使用方式：
    python3 ik_test.py
    python3 ik_test.py --duration 30 --step-deg 1 --gain-x 0.03 --gain-y 0.03
    python3 ik_test.py --duration 60 --max-tilt-deg 8

請將本檔放在原本 controller.py 同一個資料夾執行。
"""

import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

from controller import CONTROLLER


def parse_args():
    p = argparse.ArgumentParser(description="離線測試三支伺服的反向運動學")
    p.add_argument("--duration", type=float, default=14.459,
                   help="測試總時間（秒），預設 14.459（與上一份 timing_test.csv 相同）")
    p.add_argument("--step-deg", type=float, default=1.0,
                   help="平台角度掃描間距（度），預設 1")
    p.add_argument("--max-tilt-deg", type=float, default=8.0,
                   help="theta/phi 各自掃描的最大絕對角度（度），預設 8")
    p.add_argument("--gain-x", type=float, default=0.03,
                   help="對應 theta 的 tilt_gain_x")
    p.add_argument("--gain-y", type=float, default=0.03,
                   help="對應 phi 的 tilt_gain_y")
    p.add_argument("--output", default="ik_test.csv",
                   help="輸出 CSV 檔名")
    return p.parse_args()


def geometry_residuals(controller, theta, phi, motor_angles):
    """
    依照 controller.kinema_inv() 使用的幾何定義，
    計算每條 L1 馬達連桿端點至平台接點的距離，理論上應等於 L2。
    residual = 計算距離 - L2。
    """
    l0, l1, l2, l3 = controller.L0, controller.L1, controller.L2, controller.L3
    pz = controller.pz_ini
    alphas = [math.radians(270), math.radians(30), math.radians(150)]

    ct, st = math.cos(theta), math.sin(theta)
    cp, sp = math.cos(phi), math.sin(phi)
    R = [
        [cp, 0.0, sp],
        [st * sp, ct, -st * cp],
        [-ct * sp, st, ct * cp],
    ]
    P = [0.0, 0.0, pz]
    residuals = []

    for alpha, q_deg in zip(alphas, motor_angles):
        ca, sa = math.cos(alpha), math.sin(alpha)
        r = [l3 * ca, l3 * sa, 0.0]
        C = [P[j] + sum(R[j][k] * r[k] for k in range(3)) for j in range(3)]

        # 將平台接點轉到該馬達的徑向/切向座標
        Cr = C[0] * ca + C[1] * sa
        Ct = -C[0] * sa + C[1] * ca
        Cz = C[2]

        q = math.radians(q_deg)
        # 依照目前 IK 方程式的角度定義，馬達連桿端點為 (L0-L1*cos(q), 0, -L1*sin(q))
        motor_tip_r = l0 - l1 * math.cos(q)
        motor_tip_z = -l1 * math.sin(q)
        distance = math.sqrt((Cr - motor_tip_r) ** 2 + Ct ** 2 + (Cz - motor_tip_z) ** 2)
        residuals.append(distance - l2)

    return residuals


def build_sweep(max_deg, step_deg):
    vals = []
    n = int(round(max_deg / step_deg))
    vals.extend(i * step_deg for i in range(-n, n + 1))
    # 確保掃描端點與零點存在且不重複
    vals = sorted(set(round(v, 6) for v in vals))
    pairs = []
    # 逐一掃 theta、phi 單軸，再掃四個象限的組合，能看出軸向與耦合問題
    for t in vals:
        pairs.append((t, 0.0, "theta_only"))
    for f in vals:
        pairs.append((0.0, f, "phi_only"))
    for t, f in [(a, b) for a in vals for b in vals]:
        pairs.append((t, f, "combined"))
    return pairs


def main():
    args = parse_args()
    if args.duration <= 0 or args.step_deg <= 0 or args.max_tilt_deg <= 0:
        raise SystemExit("duration、step-deg、max-tilt-deg 必須大於 0")
    if args.gain_x <= 0 or args.gain_y <= 0:
        raise SystemExit("gain-x 與 gain-y 必須大於 0")

    controller = CONTROLLER()
    # 現有程式 motor_start() 會送 180 度；離線測試不送命令，
    # 但將 IK 的分支參考角設為相同初始值，避免選到另一個解支。
    controller.prev_motor_angles = [180.0, 180.0, 180.0]

    sweep = build_sweep(args.max_tilt_deg, args.step_deg)
    output_path = Path(args.output)
    fields = [
        "timestamp", "elapsed_s", "case",
        "theta_cmd_deg", "phi_cmd_deg",
        "tilt_gain_x", "tilt_gain_y",
        "virtual_output_y", "virtual_output_x",
        "ik_ok", "servo1_deg", "servo2_deg", "servo3_deg",
        "servo1_pwm_us", "servo2_pwm_us", "servo3_pwm_us",
        "link1_residual_mm", "link2_residual_mm", "link3_residual_mm",
        "max_abs_residual_mm",
    ]

    print("=== IK 離線測試 ===")
    print(f"測試時間：{args.duration:.3f} s")
    print(f"tilt_gain_x/y：{args.gain_x:.5f} / {args.gain_y:.5f}")
    print(f"平台角度掃描：±{args.max_tilt_deg:.2f} deg，步距 {args.step_deg:.2f} deg")
    print("不會初始化 UART，也不會送出任何馬達命令。")
    print(f"輸出：{output_path.resolve()}")
    print()

    start = time.monotonic()
    count = success = failed = 0
    max_residual_all = 0.0
    min_angles = [float("inf")] * 3
    max_angles = [float("-inf")] * 3
    last_report = start

    with output_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()

        while time.monotonic() - start < args.duration:
            # 每一輪都完整跑過 theta/phi 測試集合，並重複直到指定時間結束。
            for theta_deg, phi_deg, case in sweep:
                if time.monotonic() - start >= args.duration:
                    break

                # 將指定平台角度反推成等效控制器輸出，
                # 再用 tilt_gain 產生角度，模擬 controller.update() 的映射。
                virtual_output_y = -math.radians(theta_deg) / args.gain_x
                virtual_output_x = math.radians(phi_deg) / args.gain_y
                theta = -virtual_output_y * args.gain_x
                phi = virtual_output_x * args.gain_y

                # 確保每個測試點以同一個參考姿態選解，避免掃描順序影響分支。
                controller.prev_motor_angles = [180.0, 180.0, 180.0]
                angles = controller.kinema_inv(theta, phi, controller.pz_ini)

                row = {
                    "timestamp": datetime.now().isoformat(timespec="milliseconds"),
                    "elapsed_s": round(time.monotonic() - start, 6),
                    "case": case,
                    "theta_cmd_deg": theta_deg,
                    "phi_cmd_deg": phi_deg,
                    "tilt_gain_x": args.gain_x,
                    "tilt_gain_y": args.gain_y,
                    "virtual_output_y": virtual_output_y,
                    "virtual_output_x": virtual_output_x,
                    "ik_ok": int(angles is not None),
                }

                if angles is None:
                    failed += 1
                    for key in fields[9:]:
                        row.setdefault(key, "")
                else:
                    success += 1
                    residuals = geometry_residuals(controller, theta, phi, angles)
                    max_res = max(abs(x) for x in residuals)
                    max_residual_all = max(max_residual_all, max_res)
                    pwms = [controller.angle_to_pwm(a) for a in angles]

                    for i, a in enumerate(angles):
                        min_angles[i] = min(min_angles[i], a)
                        max_angles[i] = max(max_angles[i], a)

                    row.update({
                        "servo1_deg": angles[0], "servo2_deg": angles[1], "servo3_deg": angles[2],
                        "servo1_pwm_us": pwms[0], "servo2_pwm_us": pwms[1], "servo3_pwm_us": pwms[2],
                        "link1_residual_mm": residuals[0],
                        "link2_residual_mm": residuals[1],
                        "link3_residual_mm": residuals[2],
                        "max_abs_residual_mm": max_res,
                    })

                writer.writerow(row)
                count += 1

            f.flush()

            now = time.monotonic()
            if now - last_report >= 5.0:
                rate = success / count * 100 if count else 0.0
                print(f"已測 {now - start:6.1f}s | 點數 {count:7d} | IK 成功率 {rate:6.2f}% | "
                      f"最大幾何誤差 {max_residual_all:.6f} mm", flush=True)
                last_report = now

    elapsed = time.monotonic() - start
    print("\n=== 測試結果 ===")
    print(f"實際執行時間：{elapsed:.2f} s")
    print(f"測試點數：{count}")
    print(f"IK 成功：{success}；失敗：{failed}")
    print(f"IK 成功率：{(success / count * 100 if count else 0):.2f}%")
    print(f"最大連桿長度閉合誤差：{max_residual_all:.6f} mm")
    print("判讀：此誤差應接近 0 mm；若達數 mm，代表 IK 輸出角度未滿足目前幾何模型。")
    if success:
        for i in range(3):
            print(f"Servo {i+1} 輸出範圍：{min_angles[i]:.3f} ~ {max_angles[i]:.3f} deg")
    print(f"CSV 已儲存：{output_path.resolve()}")
    print("\n注意：這個測試驗證的是 IK 數學幾何一致性，不是實際平台姿態。")
    print("若要驗證實際平台角度，還需要量測平台 Pitch/Roll（例如 IMU 或量角器）。")


if __name__ == "__main__":
    main()
