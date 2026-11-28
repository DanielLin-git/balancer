#!/usr/bin/env python3
"""Profile the existing Raspberry Pi ball-platform control loop.

Run beside camera.py, vision.py, controller.py, uart.py and web_stream.py:
    python3 test.py
    python3 test.py --duration 60
    python3 test.py --no-web-encode
    python3 test.py --no-motor-start

Writes per-loop measurements to control_timing.csv. This is a live hardware
test: the platform may move. Secure it before running.
UART.write timing is Pi-side only; it cannot measure ESP32 queue/servo latency.
"""
import argparse
import math
import signal
import statistics
import time
import csv
from pathlib import Path

from camera import CAMERA
from vision import VISION
from controller import CONTROLLER
from uart import UART
from web_stream import WEBSTREAM


def percentile(values, pct):
    if not values:
        return float("nan")
    a = sorted(values)
    pos = (len(a) - 1) * pct / 100.0
    lo, hi = math.floor(pos), math.ceil(pos)
    return a[lo] if lo == hi else a[lo] * (hi - pos) + a[hi] * (pos - lo)


def report(label, values):
    if not values:
        print(f"{label:25s}: no samples")
        return
    print(
        f"{label:25s}: avg={statistics.mean(values):8.3f} ms  "
        f"p50={percentile(values, 50):8.3f} ms  "
        f"p95={percentile(values, 95):8.3f} ms  "
        f"max={max(values):8.3f} ms"
    )


def instrument(controller, uart, timing):
    # Wrap existing methods at runtime; original source files remain unchanged.
    old_ik = controller.kinema_inv
    def timed_ik(*args, **kwargs):
        t = time.perf_counter_ns()
        try:
            return old_ik(*args, **kwargs)
        finally:
            timing["ik_ms"].append((time.perf_counter_ns() - t) / 1e6)
    controller.kinema_inv = timed_ik

    old_angle = controller.send_angle_to_motor
    def timed_angle(*args, **kwargs):
        t = time.perf_counter_ns()
        try:
            return old_angle(*args, **kwargs)
        finally:
            timing["servo_send_ms"].append((time.perf_counter_ns() - t) / 1e6)
    controller.send_angle_to_motor = timed_angle

    old_uart = uart.send_servo_command
    def timed_uart(*args, **kwargs):
        t = time.perf_counter_ns()
        try:
            return old_uart(*args, **kwargs)
        finally:
            timing["uart_write_ms"].append((time.perf_counter_ns() - t) / 1e6)
    uart.send_servo_command = timed_uart


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--csv", default="control_timing.csv")
    ap.add_argument("--no-web-encode", action="store_true")
    ap.add_argument("--no-motor-start", action="store_true")
    ap.add_argument("--reset-on-exit", action="store_true")
    args = ap.parse_args()
    if args.duration <= 0:
        ap.error("--duration must be positive")

    camera, vision = CAMERA(), VISION()
    controller, uart = CONTROLLER(), UART()
    stream = WEBSTREAM(controller=controller, host="0.0.0.0", port=5000)
    timing = {"ik_ms": [], "servo_send_ms": [], "uart_write_ms": []}
    instrument(controller, uart, timing)

    stop = False
    def stop_handler(_sig, _frame):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)

    camera_ready = uart_ready = False
    rows = []
    print(f"Test duration: {args.duration}s | JPEG: "
          f"{'OFF' if args.no_web_encode else 'ON'} | Flask server: OFF")
    print("Secure the platform. Ctrl+C stops the test.")
    try:
        camera.camera_setup()
        camera_ready = True
        uart.uart_setup()
        uart_ready = True
        if not args.no_motor_start:
            controller.motor_start(uart)

        start = previous_start = time.perf_counter()
        index = 0
        while not stop:
            loop_ns = time.perf_counter_ns()
            loop_start = loop_ns / 1e9
            elapsed = loop_start - start
            if elapsed >= args.duration:
                break

            # Match main.py: dt between loop starts, passed to controller.update.
            period_ms = (loop_start - previous_start) * 1000 if index else 0.0
            dt = (loop_start - previous_start) if index else 0.0
            previous_start = loop_start

            t = time.perf_counter_ns()
            frame = camera.get_frame()
            capture_ms = (time.perf_counter_ns() - t) / 1e6

            vision_ms = control_ms = jpeg_ms = 0.0
            ik_before = len(timing["ik_ms"])
            uart_before = len(timing["uart_write_ms"])
            ball_found = False

            if frame is not None:
                t = time.perf_counter_ns()
                result, ball = vision.recognition(frame)
                vision_ms = (time.perf_counter_ns() - t) / 1e6
                ball_found = ball is not None

                if ball is not None and dt > 0:
                    t = time.perf_counter_ns()
                    controller.update(ball, dt, uart)
                    control_ms = (time.perf_counter_ns() - t) / 1e6

                if result is not None and not args.no_web_encode:
                    t = time.perf_counter_ns()
                    stream.update_frame(result)  # includes cv2.imencode JPEG
                    jpeg_ms = (time.perf_counter_ns() - t) / 1e6

            work_ms = (time.perf_counter_ns() - loop_ns) / 1e6
            rows.append({
                "loop": index,
                "elapsed_s": round(elapsed, 6),
                "loop_period_ms": round(period_ms, 4),
                "loop_work_ms": round(work_ms, 4),
                "camera_capture_ms": round(capture_ms, 4),
                "vision_ms": round(vision_ms, 4),
                "controller_update_ms": round(control_ms, 4),
                "ik_ms": round(sum(timing["ik_ms"][ik_before:]), 4),
                "uart_write_ms": round(sum(timing["uart_write_ms"][uart_before:]), 4),
                "jpeg_encode_update_ms": round(jpeg_ms, 4),
                "ball_detected": int(ball_found),
                "frame_none": int(frame is None),
            })
            index += 1

            if index % 30 == 0:
                recent = rows[-30:]
                print(
                    f"loops={index:5d} "
                    f"period_avg={statistics.mean(r['loop_period_ms'] for r in recent):6.2f}ms "
                    f"work_avg={statistics.mean(r['loop_work_ms'] for r in recent):6.2f}ms "
                    f"ball={sum(r['ball_detected'] for r in recent)}/30"
                )

        if rows:
            with open(args.csv, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)

        print("\\n========== TIMING SUMMARY ==========")
        print("Loops:", len(rows))
        if rows:
            report("Loop period", [r["loop_period_ms"] for r in rows[1:]])
            report("Total loop work", [r["loop_work_ms"] for r in rows])
            report("Camera capture", [r["camera_capture_ms"] for r in rows])
            report("Vision recognition", [r["vision_ms"] for r in rows])
            report("Controller.update", [r["controller_update_ms"] for r in rows])
            report("IK calculation", timing["ik_ms"])
            report("Servo angle send", timing["servo_send_ms"])
            report("UART.write", timing["uart_write_ms"])
            report("JPEG encode/update", [r["jpeg_encode_update_ms"] for r in rows])
            detected = sum(r["ball_detected"] for r in rows)
            print(f"Ball detected: {detected}/{len(rows)} ({100*detected/len(rows):.1f}%)")
            periods = [r["loop_period_ms"] for r in rows[1:]]
            for limit in (16.7, 33.3, 50.0):
                print(f"Loop periods > {limit:.1f} ms: {sum(v > limit for v in periods)}")
            print("CSV:", Path(args.csv).resolve())
    finally:
        if uart_ready and args.reset_on_exit:
            try:
                controller.motor_reset(uart)
            except Exception as exc:
                print("Motor reset failed:", exc)
        if camera_ready:
            try:
                camera.close()
            except Exception as exc:
                print("Camera close failed:", exc)
        if uart_ready:
            try:
                uart.close()
            except Exception as exc:
                print("UART close failed:", exc)
        print("Profiler stopped.")


if __name__ == "__main__":
    main()
