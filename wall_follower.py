# wall_follower.py
import time
import config


class WallFollowerPI:
    def __init__(self):
        # Parametry regulatora odległości PI (aktualizowane z GUI)
        self.kp = config.DEFAULT_KP
        self.ki = config.DEFAULT_KI
        self.setpoint = config.DEFAULT_SETPOINT_DISTANCE

        self.integral = 0.0
        self.last_time = time.time()

        # Limity prędkości liniowych
        self.approach_speed = 0.15   # Prędkość dolotu w stanie APPROACH [m/s]
        self.follow_speed = 0.18     # Prędkość przelotowa wzdłuż ściany [m/s]
        self.max_corr_speed = 0.25   # Max prędkość korekty dystansu od ściany [m/s]
        self.max_integral = 0.5

        # Regulator P kąta obrotu Yaw (pętla zamknięta na stateEstimate.yaw)
        self.kp_yaw = 1.0            # Wzmocnienie podczas obrotu o 90° [(deg/s)/deg]
        self.kp_yaw_hold = 0.8       # Delikatne trzymanie kursu w trakcie lotu FOLLOW
        self.turn_yaw_rate = 45.0    # Maksymalna prędkość kątowa w TURN [deg/s]
        self.hold_yaw_rate = 15.0    # Maksymalna korekta kursu w FOLLOW [deg/s]
        self.yaw_tolerance = 3.0     # Pas tolerancji zakończenia obrotu [deg]
        self.yaw_hold_deadband = 2.0 # Strefa martwa trzymania kursu [deg]
        self.yaw_settle_time = 0.20  # Ile sekund kąt musi utrzymać się w tolerancji [s]
        self.turn_timeout = 4.5      # Bezpieczny limit czasu pojedynczego obrotu [s]

        # Czasy wyhamowania i ochrony przed podwójnym obrotem
        self.pre_brake_duration = 0.30   # Hamowanie pędu liniowego przed obrotem [s]
        self.post_brake_duration = 0.25  # Stabilizacja po obrocie przed FOLLOW [s]
        self.corner_cooldown = 1.50      # Ignorowanie rogu zaraz po obrocie [s]

        # Maszyna stanów (FSM)
        self.state = "APPROACH"
        self.approach_wall = None
        self.follow_direction = None
        self.is_ready = False

        # Zmienne robocze FSM i orientacji
        self.target_yaw = None
        self.state_start_time = 0.0
        self.turn_settled_since = None
        self.last_turn_end_time = 0.0

    def update_params(self, kp, ki, setpoint):
        self.kp = kp
        self.ki = ki
        self.setpoint = setpoint

    def clear_mission(self):
        """Czyści wybór ściany i kierunku – ustawia is_ready = False."""
        self.approach_wall = None
        self.follow_direction = None
        self.is_ready = False
        self.reset()

    def set_mission(self, approach_wall, follow_direction):
        """Aktywuje algorytm dopiero, gdy oba parametry zostały wybrane."""
        self.approach_wall = approach_wall
        self.follow_direction = follow_direction
        self.reset()
        self.is_ready = (
            self.approach_wall is not None and self.follow_direction is not None
        )

    def reset(self):
        """Reset pamięci całki, kąta docelowego i maszyny stanów."""
        self.integral = 0.0
        self.last_time = time.time()
        self.state = "APPROACH"
        self.target_yaw = None
        self.state_start_time = time.time()
        self.turn_settled_since = None
        self.last_turn_end_time = 0.0

    @staticmethod
    def _wrap_angle(angle_deg):
        """Normalizuje kąt do przedziału [-180, 180) stopni."""
        return (angle_deg + 180.0) % 360.0 - 180.0

    @staticmethod
    def _is_valid_dist(dist):
        """Odrzuca brak odczytu i piki out-of-range (np. 32.766 m z VL53L1X)."""
        return dist is not None and 0.01 < dist < 4.0

    def _get_sensor_distance(self, wall_type, front, back, left, right):
        if wall_type == "front": return front
        if wall_type == "back": return back
        if wall_type == "left": return left
        if wall_type == "right": return right
        return None

    def _get_turn_sign(self):
        """
        Znak obrotu zgodny z telemetrią Crazyflie:
        +1.0 -> obrót w LEWO (CCW, stateEstimate.yaw rośnie)
        -1.0 -> obrót w PRAWO (CW, stateEstimate.yaw maleje)
        """
        turn_map = {
            ("front", "left"):  +1.0,
            ("front", "right"): -1.0,
            ("back",  "left"):  -1.0,
            ("back",  "right"): +1.0,
            ("left",  "left"):  -1.0,
            ("left",  "right"): +1.0,
            ("right", "left"):  +1.0,
            ("right", "right"): -1.0,
        }
        return turn_map.get((self.approach_wall, self.follow_direction), 0.0)

    def _compute_heading_hold(self, current_yaw):
        """Delikatnie utrzymuje docelowy kąt yaw, eliminując dryf podczas lotu."""
        if self.target_yaw is None:
            return 0.0
        yaw_err = self._wrap_angle(self.target_yaw - current_yaw)
        if abs(yaw_err) <= self.yaw_hold_deadband:
            return 0.0
        cmd = self.kp_yaw_hold * yaw_err
        return max(min(cmd, self.hold_yaw_rate), -self.hold_yaw_rate)

    def compute(self, front_dist, back_dist, left_dist, right_dist, current_yaw):
        """Zwraca wektory sterujące w układzie drona: (vx, vy, yaw_rate)."""
        if not self.is_ready:
            return 0.0, 0.0, 0.0

        now = time.time()
        dt = max(now - self.last_time, 0.01)
        self.last_time = now

        # Zapamiętanie bazowej orientacji przy pierwszym kroku misji
        if self.target_yaw is None:
            self.target_yaw = current_yaw

        vx, vy, yaw_rate = 0.0, 0.0, 0.0

        current_target_sensor = self._get_sensor_distance(
            self.approach_wall, front_dist, back_dist, left_dist, right_dist
        )

        # --- MASZYNA STANÓW (FSM) ---
        if self.state == "APPROACH":
            if self.approach_wall == "front": vx = self.approach_speed
            elif self.approach_wall == "back": vx = -self.approach_speed
            elif self.approach_wall == "left": vy = self.approach_speed
            elif self.approach_wall == "right": vy = -self.approach_speed

            yaw_rate = self._compute_heading_hold(current_yaw)

            if self._is_valid_dist(current_target_sensor) and current_target_sensor <= self.setpoint:
                print(f"FSM: Osiągnięto ścianę '{self.approach_wall}' ({current_target_sensor:.2f} m).")
                self.integral = 0.0
                self.state = "FOLLOW"

        elif self.state == "FOLLOW":
            # 1. Regulator PI odległości od śledzonej ściany
            error = 0.0
            pi_correction = 0.0
            if self._is_valid_dist(current_target_sensor):
                error = self.setpoint - current_target_sensor
                self.integral += error * dt
                self.integral = max(min(self.integral, self.max_integral), -self.max_integral)

                # Wzmocniona reakcja odpychająca, gdy dron zejdzie niebezpiecznie blisko ściany
                kp_eff = self.kp * 1.6 if error > 0.10 else self.kp
                output = (kp_eff * error) + (self.ki * self.integral)
                pi_correction = max(min(output, self.max_corr_speed), -self.max_corr_speed)

            # 2. Adaptacyjna prędkość wzdłuż ściany (priorytet utrzymania bezpiecznego dystansu)
            abs_error = abs(error)
            if not self._is_valid_dist(current_target_sensor):
                along_speed = self.follow_speed * 0.5
            elif abs_error > 0.12:
                # Za duży uchyb (np. < 0.38 m przy SP=0.50 m) -> stop w bok, najpierw wróć na dystans!
                along_speed = 0.0
            elif abs_error > 0.06:
                along_speed = self.follow_speed * 0.5
            else:
                along_speed = self.follow_speed

            # Nałożenie korekty PI prostopadle do ściany
            if self.approach_wall == "front": vx = -pi_correction
            elif self.approach_wall == "back": vx = pi_correction
            elif self.approach_wall == "left": vy = -pi_correction
            elif self.approach_wall == "right": vy = pi_correction

            # Nałożenie ruchu wzdłuż ściany
            if self.approach_wall in ["front", "back"]:
                vy = along_speed if self.follow_direction == "left" else -along_speed
            elif self.approach_wall in ["left", "right"]:
                vx = along_speed if self.follow_direction == "left" else -along_speed

            # Utrzymywanie równoległości drona do ściany
            yaw_rate = self._compute_heading_hold(current_yaw)

            # 3. Detekcja rogu (z ochroną cooldown po niedawnym obrocie)
            corner_sensor = None
            if self.approach_wall in ["front", "back"]:
                corner_sensor = left_dist if self.follow_direction == "left" else right_dist
            elif self.approach_wall in ["left", "right"]:
                corner_sensor = front_dist if self.follow_direction == "left" else back_dist

            cooldown_passed = (now - self.last_turn_end_time) >= self.corner_cooldown
            if cooldown_passed and self._is_valid_dist(corner_sensor) and corner_sensor <= self.setpoint:
                print(
                    f"FSM: Róg pokoju (czujnik={corner_sensor:.2f} m). "
                    f"Hamowanie przed obrotem ({self.pre_brake_duration:.2f} s)."
                )
                self.state = "PRE_TURN_BRAKE"
                self.state_start_time = now

        elif self.state == "PRE_TURN_BRAKE":
            # Wyhamowanie pędu liniowego zanim zaczniemy obracać drona
            vx, vy = 0.0, 0.0
            yaw_rate = self._compute_heading_hold(current_yaw)

            if now - self.state_start_time >= self.pre_brake_duration:
                delta_deg = self._get_turn_sign() * 90.0
                self.target_yaw = self._wrap_angle(self.target_yaw + delta_deg)
                self.state = "TURN"
                self.state_start_time = now
                self.turn_settled_since = None
                print(
                    f"FSM: Start obrotu P o {delta_deg:+.0f}° "
                    f"(aktualny={current_yaw:.1f}°, cel={self.target_yaw:.1f}°)."
                )

        elif self.state == "TURN":
            # Zamknięta pętla regulacji P kąta obrotu
            vx, vy = 0.0, 0.0
            yaw_err = self._wrap_angle(self.target_yaw - current_yaw)
            yaw_rate = max(
                min(self.kp_yaw * yaw_err, self.turn_yaw_rate),
                -self.turn_yaw_rate
            )

            # Sprawdzenie, czy kąt ustabilizował się w pasie tolerancji
            if abs(yaw_err) <= self.yaw_tolerance:
                if self.turn_settled_since is None:
                    self.turn_settled_since = now
                settled = (now - self.turn_settled_since) >= self.yaw_settle_time
            else:
                self.turn_settled_since = None
                settled = False

            timed_out = (now - self.state_start_time) >= self.turn_timeout
            if settled or timed_out:
                reason = "cel osiągnięty" if settled else "timeout"
                print(
                    f"FSM: Obrót zakończony ({reason}, yaw={current_yaw:.1f}°, "
                    f"cel={self.target_yaw:.1f}°, uchyb={yaw_err:+.1f}°)."
                )
                self.state = "POST_TURN_BRAKE"
                self.state_start_time = now

        elif self.state == "POST_TURN_BRAKE":
            # Krótkie ustabilizowanie przed wznowieniem lotu wzdłuż nowej ściany
            vx, vy = 0.0, 0.0
            yaw_rate = self._compute_heading_hold(current_yaw)

            if now - self.state_start_time >= self.post_brake_duration:
                print("FSM: Wznawiam FOLLOW wzdłuż nowej ściany.")
                self.integral = 0.0
                self.last_turn_end_time = now
                self.state = "FOLLOW"

        return vx, vy, yaw_rate