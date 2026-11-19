# wall_follower.py
import time
import config

class WallFollowerPI:
    def __init__(self):
        # Parametry regulatora
        self.kp = config.DEFAULT_KP
        self.ki = config.DEFAULT_KI
        self.setpoint = config.DEFAULT_SETPOINT_DISTANCE
        
        self.integral = 0.0
        self.last_time = time.time()
        
        # Limity bezpieczeństwa i prędkości przelotowe
        self.max_vy = 0.25  # Max prędkość wektora bocznego (oś Y)
        self.max_vx = 0.15  # Max prędkość wektora wzdłużnego (oś X)
        self.max_integral = 0.5
        
        # FSM i kierunki lotu – początkowo brak wyboru
        self.state = "APPROACH"
        self.approach_wall = None
        self.follow_direction = None
        self.is_ready = False  # NOWE: blokada startu do czasu pełnego wyboru
        
        # Zmienne czasowe dla obrotu
        self.turn_start_time = 0.0
        self.turn_duration = 2.0     
        self.turn_yaw_rate = 45.0    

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
        
        if self.approach_wall is not None and self.follow_direction is not None:
            self.is_ready = True
        else:
            self.is_ready = False

    def reset(self):
        """Wyczyszczenie pamięci i reset maszyny stanów."""
        self.integral = 0.0
        self.last_time = time.time()
        self.state = "APPROACH"

    def _get_sensor_distance(self, wall_type, front, back, left, right):
        if wall_type == "front": return front
        if wall_type == "back": return back
        if wall_type == "left": return left
        if wall_type == "right": return right
        return None

    def compute(self, front_dist, back_dist, left_dist, right_dist):
        """Zwraca wektory: (vx, vy, yaw_rate)."""
        # NOWE: Dopóki użytkownik nie wybierze ściany i kierunku, dron stoi w zawisie
        if not self.is_ready:
            return 0.0, 0.0, 0.0

        vx, vy, yaw_rate = 0.0, 0.0, 0.0
        
        current_time = time.time()
        dt = max(current_time - self.last_time, 0.01)
        self.last_time = current_time

        current_target_sensor = self._get_sensor_distance(
            self.approach_wall, front_dist, back_dist, left_dist, right_dist
        )

        # Regulator PI
        pi_correction = 0.0
        if current_target_sensor is not None:
            error = self.setpoint - current_target_sensor
            self.integral += error * dt
            self.integral = max(min(self.integral, self.max_integral), -self.max_integral)
            output = (self.kp * error) + (self.ki * self.integral)
            pi_correction = max(min(output, self.max_vx), -self.max_vx)

        # --- MASZYNA STANÓW (FSM) ---
        if self.state == "APPROACH":
            if self.approach_wall == "front": vx = self.max_vx
            elif self.approach_wall == "back": vx = -self.max_vx
            elif self.approach_wall == "left": vy = self.max_vy
            elif self.approach_wall == "right": vy = -self.max_vy
            
            if current_target_sensor is not None and current_target_sensor <= self.setpoint:
                print(f"FSM: Osiągnięto ścianę '{self.approach_wall}' ({current_target_sensor:.2f}m).")
                self.integral = 0.0 
                self.state = "FOLLOW"
                
        elif self.state == "FOLLOW":
            if self.approach_wall == "front": vx = -pi_correction
            elif self.approach_wall == "back": vx = pi_correction
            elif self.approach_wall == "left": vy = -pi_correction
            elif self.approach_wall == "right": vy = pi_correction
            
            if self.approach_wall in ["front", "back"]:
                vy = self.max_vy if self.follow_direction == "left" else -self.max_vy
            elif self.approach_wall in ["left", "right"]:
                vx = self.max_vx if self.follow_direction == "left" else -self.max_vx
                
            corner_sensor = None
            if self.approach_wall in ["front", "back"]:
                corner_sensor = left_dist if self.follow_direction == "left" else right_dist
            elif self.approach_wall in ["left", "right"]:
                corner_sensor = front_dist if self.follow_direction == "left" else back_dist
            
            if corner_sensor is not None and corner_sensor <= self.setpoint:
                print("FSM: Róg pokoju. Rozpoczynam obrót.")
                self.state = "TURN"
                self.turn_start_time = time.time()
                
        elif self.state == "TURN":
            vx, vy = 0.0, 0.0
            yaw_rate = -self.turn_yaw_rate if self.follow_direction == "left" else self.turn_yaw_rate
            
            if time.time() - self.turn_start_time >= self.turn_duration:
                print("FSM: Obrót zakończony. Kontynuacja wzdłuż nowej ściany.")
                self.integral = 0.0
                self.state = "FOLLOW"

        return vx, vy, yaw_rate