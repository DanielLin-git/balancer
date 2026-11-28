
import math
import threading
import time



class CONTROLLER:
    def __init__(self):
        self.L0 = 69.03
        self.L1 = 40
        self.L2 = 65
        self.L3 = 90

        self.pz_ini = 61.93


        self.target_x = 0.0
        self.target_y = 0.0

        # 繞圈追蹤模式：目標座標以平台中心為原點，單位 mm
        self.circle_enabled = False
        self.circle_radius = 10.0
        self.circle_period = 8.0
        self.circle_start_time = None

        # 所有可由網頁調整的參數
        self._params = {
            "kp": 0.07,
            "ki": 0.011,
            "kd": 0.02,
            "tilt_gain_x": 0.035,
            "tilt_gain_y": 0.035,
            "theta_limit": 0.3,
            "phi_limit": 0.3,
        }

        # 保護參數的讀寫，避免 Flask 和控制執行緒競爭
        self._params_lock = threading.Lock()

        self.integral_x = 0.0
        self.integral_y = 0.0

        self._integral_limit = 1000.0

        self._integral_lock = threading.Lock()

        # 保存最近一次成功的控制結果
        self._state_lock = threading.Lock()
        self._last_state = {
            "error_x": 0.0,
            "error_y": 0.0,
            "output_x": 0.0,
            "output_y": 0.0,
            "theta": 0.0,
            "phi": 0.0,
            "motor_angles": [180.0, 180.0, 180.0],
        }
        self.prev_motor_angles = [180.0, 180.0, 180.0]
        
        # 控制模式
        self._control_lock = threading.Lock()
        self.pid_enabled = True
        # 手動指定的馬達角度
        self.manual_motor_angles = [180.0, 180.0, 180.0]

    def get_params(self):
        """取得目前控制參數的快照。"""
        with self._params_lock:
            return dict(self._params)

    def set_params(self, updates):
        """
        僅接受白名單中的參數。
        驗證全部通過後才一次更新，避免部分更新。
        """
        bounds = {
            "kp": (0.0, 0.5),
            "ki": (0.0, 0.1),
            "kd": (0.0, 0.1),
            "tilt_gain_x": (0.0, 0.2),
            "tilt_gain_y": (0.0, 0.2),
            "theta_limit": (0.005, 0.5),
            "phi_limit": (0.005, 0.5),
        }

        if not isinstance(updates, dict) or not updates:
            raise ValueError("參數必須是非空 JSON 物件")

        validated = {}

        for key, value in updates.items():
            if key not in bounds:
                raise ValueError(f"不允許修改參數：{key}")

            if isinstance(value, bool):
                raise ValueError(f"{key} 必須是數值")

            try:
                value = float(value)
            except (TypeError, ValueError):
                raise ValueError(f"{key} 必須是數值")

            if not math.isfinite(value):
                raise ValueError(f"{key} 必須是有限數值")

            low, high = bounds[key]

            if not low <= value <= high:
                raise ValueError(
                    f"{key} 必須介於 {low} 與 {high}"
                )

            validated[key] = value

        with self._params_lock:
            self._params.update(validated)

        return self.get_params()

    def get_state(self):
        with self._state_lock:
            return dict(self._last_state)

    def get_control_mode(self):
        """取得目前控制模式與手動馬達角度。"""
        with self._control_lock:
            return {
                "pid_enabled": self.pid_enabled,
                "manual_motor_angles": self.manual_motor_angles.copy(),
                "circle_enabled": self.circle_enabled,
                "circle_radius": self.circle_radius,
                "circle_period": self.circle_period,
            }


    def set_pid_enabled(self, enabled):
        """切換 PID 控制迴圈。"""
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必須是布林值")

        with self._control_lock:
            self.pid_enabled = enabled
            if not enabled:
                # 手動模式不可保留繞圈目標
                self.circle_enabled = False
                self.circle_start_time = None

        # 切換模式時重置 Integral
        self.reset_integral()

        return self.get_control_mode()

    def set_circle_mode(self, enabled, radius=None, period=None):
        """啟用或停止圓形目標軌跡；半徑單位 mm，週期單位秒。"""
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必須是布林值")

        with self._control_lock:
            if enabled and not self.pid_enabled:
                raise RuntimeError("請先開啟 PID，才能啟用繞圈模式")

            new_radius = self.circle_radius if radius is None else radius
            new_period = self.circle_period if period is None else period

            if isinstance(new_radius, bool) or isinstance(new_period, bool):
                raise ValueError("繞圈半徑與週期必須是數值")

            try:
                new_radius = float(new_radius)
                new_period = float(new_period)
            except (TypeError, ValueError):
                raise ValueError("繞圈半徑與週期必須是數值")

            if not math.isfinite(new_radius) or not 1.0 <= new_radius <= 20.0:
                raise ValueError("繞圈半徑必須介於 1 至 20 mm")

            if not math.isfinite(new_period) or not 3.0 <= new_period <= 30.0:
                raise ValueError("繞圈週期必須介於 3 至 30 秒")

            self.circle_radius = new_radius
            self.circle_period = new_period
            self.circle_enabled = enabled
            self.circle_start_time = time.monotonic() if enabled else None

        # 模式切換時清除舊積分，避免中心模式與繞圈模式互相影響
        self.reset_integral()
        return self.get_control_mode()


    def set_manual_motor_angles(self, angles):
        """設定三顆馬達的手動角度。"""
        if not isinstance(angles, (list, tuple)) or len(angles) != 3:
            raise ValueError("必須提供三顆馬達的角度")

        validated = []

        for angle in angles:
            if isinstance(angle, bool):
                raise ValueError("馬達角度必須是數值")

            try:
                angle = float(angle)
            except (TypeError, ValueError):
                raise ValueError("馬達角度必須是數值")

            if not math.isfinite(angle):
                raise ValueError("馬達角度必須是有限數值")

            if not 90.0 <= angle <= 225.0:
                raise ValueError("馬達角度必須介於 90° 與 225°")

            validated.append(angle)

        with self._control_lock:
            if self.pid_enabled:
                raise RuntimeError("請先關閉 PID 才能設定手動角度")

            self.manual_motor_angles = validated

        return self.get_control_mode()  
    #重置 PID Integral。
    def reset_integral(self):
        with self._integral_lock:
            self.integral_x = 0.0
            self.integral_y = 0.0

    def motor_reset(self, motor_driver):
        motor_driver.set_all_angles([180.0, 180.0, 180.0])

    def motor_start(self, motor_driver):
        motor_driver.set_all_angles([180.0, 180.0, 180.0])


    def kinema_inv(self, theta, phi, pz):
        l0 = self.L0
        l1 = self.L1
        l2 = self.L2
        l3 = self.L3

        alphas = [
            math.radians(270.0),
            math.radians(30.0),
            math.radians(150.0),
        ]

        ct = math.cos(theta)
        st = math.sin(theta)
        cp = math.cos(phi)
        sp = math.sin(phi)

        # 保留目前使用的旋轉矩陣
        R = [
            [cp,       0.0,  sp],
            [st * sp,  ct,  -st * cp],
            [-ct * sp, st,   ct * cp],
        ]

        P = [0.0, 0.0, pz]
        motor_angles = []

        for i, alpha in enumerate(alphas):
            ca = math.cos(alpha)
            sa = math.sin(alpha)

            r = [
                l3 * ca,
                l3 * sa,
                0.0,
            ]

            C = [
                P[j] + sum(
                    R[j][k] * r[k] for k in range(3)
                )
                for j in range(3)
            ]

            Cr = C[0] * ca + C[1] * sa
            Ct = -C[0] * sa + C[1] * ca
            Cz = C[2]

            d = Cr - l0

            K = (
                l2**2 - d**2 - Ct**2 - Cz**2 - l1**2
            ) / (2.0 * l1)

            rho = math.hypot(d, Cz)

            if rho < 1e-9:
                return None

            ratio = K / rho

            if abs(ratio) > 1.0 + 1e-9:
                return None

            ratio = max(-1.0, min(1.0, ratio))

            gamma = math.acos(ratio)
            beta = math.atan2(Cz, d)

            candidates = []

            for sign in (1.0, -1.0):
                base = sign * gamma - beta

                for k in range(-2, 3):
                    q = base + 2.0 * math.pi * k

                    q_min = math.radians(90.0)
                    q_max = math.radians(225.0)

                    if q_min - 1e-9 <= q <= q_max + 1e-9:
                        candidates.append(
                            max(q_min, min(q_max, q))
                        )


            if not candidates:
                return None

            prev_q = math.radians(
                self.prev_motor_angles[i]
            )

            q = min(
                candidates,
                key=lambda candidate: abs(candidate - prev_q)
            )

            motor_angles.append(math.degrees(q))

        # 三顆馬達都成功求解後才更新
        self.prev_motor_angles = motor_angles.copy()

        return motor_angles

    def update(self, ball, dt, motor_driver):
        # 讀取控制模式
        with self._control_lock:
            pid_enabled = self.pid_enabled
            manual_angles = self.manual_motor_angles.copy()
            circle_enabled = self.circle_enabled
            circle_radius = self.circle_radius
            circle_period = self.circle_period
            circle_start_time = self.circle_start_time

        # PID 關閉：執行手動馬達控制
        if not pid_enabled:

            # 只有手動角度改變時才重新下達馬達命令
            if manual_angles != self.prev_motor_angles:

                motor_driver.set_all_angles(manual_angles)

                self.prev_motor_angles = manual_angles.copy()

                with self._state_lock:
                    self._last_state["motor_angles"] = manual_angles.copy()

            return None

        # PID 開啟：以下維持原本控制流程
        if ball is None:
            self.reset_integral()
            return None

        if dt <= 0:
            return None

        # 一次讀取完整參數快照
        params = self.get_params()

        ball_x = float(ball["x"])
        ball_y = float(ball["y"])
        ball_vx = float(ball["vx"])
        ball_vy = float(ball["vy"])

        # 動態更新 PID 目標：關閉繞圈時仍追蹤平台中心 (0, 0)
        if circle_enabled and circle_start_time is not None:
            elapsed = time.monotonic() - circle_start_time
            omega = 2.0 * math.pi / circle_period
            target_x = circle_radius * math.cos(omega * elapsed)
            target_y = circle_radius * math.sin(omega * elapsed)
        else:
            target_x = 0.0
            target_y = 0.0

        self.target_x = target_x
        self.target_y = target_y

        error_x = target_x - ball_x
        error_y = target_y - ball_y

        # 僅在啟用積分項時累積，避免 ki=0 時不必要地累積
        with self._integral_lock:

            if params["ki"] > 0.0:

                # 計算尚未加入本次 Integral 的控制輸出
                output_x_p = (
                    params["kp"] * error_x
                    + params["ki"] * self.integral_x
                    - params["kd"] * ball_vx
                )

                output_y_p = (
                    params["kp"] * error_y
                    + params["ki"] * self.integral_y
                    - params["kd"] * ball_vy
                )

                # 換算成尚未加入本次 Integral 的平台傾角
                theta_p = -output_y_p * params["tilt_gain_x"]
                phi_p = output_x_p * params["tilt_gain_y"]

                # 判斷 theta 方向是否允許積分
                theta_saturated = abs(theta_p) >= params["theta_limit"]

                if (
                    not theta_saturated
                    or theta_p * (-error_y) < 0.0
                ):
                    self.integral_y += error_y * dt

                # 判斷 phi 方向是否允許積分
                phi_saturated = abs(phi_p) >= params["phi_limit"]

                if (
                    not phi_saturated
                    or phi_p * error_x < 0.0
                ):
                    self.integral_x += error_x * dt

                # Integral 上下限
                self.integral_x = max(
                    -self._integral_limit,
                    min(self._integral_limit, self.integral_x)
                )

                self.integral_y = max(
                    -self._integral_limit,
                    min(self._integral_limit, self.integral_y)
                )

            else:
                self.integral_x = 0.0
                self.integral_y = 0.0

            integral_x = self.integral_x
            integral_y = self.integral_y

        output_x = (
            params["kp"] * error_x
            + params["ki"] * integral_x
            - params["kd"] * ball_vx
        )

        output_y = (
            params["kp"] * error_y
            + params["ki"] * integral_y
            - params["kd"] * ball_vy
        )

        theta_raw = -output_y * params["tilt_gain_x"]
        phi_raw = output_x * params["tilt_gain_y"]
        
        theta = max(-params["theta_limit"],min(theta_raw, params["theta_limit"]))

        phi = max(-params["phi_limit"],min(phi_raw, params["phi_limit"]))
        

        motor_angles = self.kinema_inv(theta, phi, self.pz_ini)

        if motor_angles is None:
            # IK 失敗，這次控制命令無法執行，重置 Integral
            self.reset_integral()
            return None
        
        # IK 成功後才送出命令
        motor_driver.set_all_angles(motor_angles)
        
        state = {
            "error_x": error_x,
            "error_y": error_y,
            "output_x": output_x,
            "output_y": output_y,
            "theta": theta,
            "phi": phi,
            "target_x": target_x,
            "target_y": target_y,
            "circle_enabled": circle_enabled,
            "motor_angles": list(motor_angles),
        }

        with self._state_lock:
            self._last_state = state

        return (
            error_x, error_y,
            output_x, output_y,
            theta, phi, motor_angles
        )
