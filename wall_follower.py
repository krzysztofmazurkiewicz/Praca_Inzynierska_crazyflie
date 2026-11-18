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
        
        # FSM i kierunki lotu przechwycone z GUI
        self.state = "APPROACH"  # Stan: APPROACH, FOLLOW, TURN
        self.approach_wall = "front"   # Dostępne: "front", "back", "left", "right"
        self.follow_direction = "left" # Dostępne: "left", "right"
        
        # Zmienne czasowe dla obrotu
        self.turn_start_time = 0.0
        self.turn_duration = 2.0     
        self.turn_yaw_rate = 45.0    

    def update_params(self, kp, ki, setpoint):
        """Aktualizuje nastawy P i I na podstawie suwaków/pól w GUI."""
        self.kp = kp
        self.ki = ki
        self.setpoint = setpoint

    def set_mission(self, approach_wall="front", follow_direction="left"):
        """Ustawia logikę początkową dla misji wybraną w oknie GUI."""
        self.approach_wall = approach_wall
        self.follow_direction = follow_direction
        self.reset()

    def reset(self):
        """Wyczyszczenie pamięci i reset maszyny stanów do pierwszego etapu."""
        self.integral = 0.0
        self.last_time = time.time()
        self.state = "APPROACH"

    def _get_sensor_distance(self, wall_type, front, back, left, right):
        """Pomocnicza funkcja do wyciągnięcia odpowiedniego czujnika z ToF."""
        if wall_type == "front": return front
        if wall_type == "back": return back
        if wall_type == "left": return left
        if wall_type == "right": return right
        return None

    def compute(self, front_dist, back_dist, left_dist, right_dist):
        """
        Zwraca wektory: (vx, vy, yaw_rate)
        Implementuje uniwersalną logikę podejścia do dowolnej ściany i śledzenia jej[cite: 5].
        """
        vx, vy, yaw_rate = 0.0, 0.0, 0.0
        
        current_time = time.time()
        dt = max(current_time - self.last_time, 0.01)
        self.last_time = current_time

        # 1. Określamy, który czujnik traktujemy teraz jako "front" (śledzony), 
        # a który jako boczny (wykrywający róg)
        
        # W trybie podejścia śledzimy ścianę 'approach_wall'
        current_target_sensor = self._get_sensor_distance(self.approach_wall, front_dist, back_dist, left_dist, right_dist)

        # Wyliczamy korektę regulatora PI[cite: 5]
        pi_correction = 0.0
        if current_target_sensor is not None:
            error = self.setpoint - current_target_sensor
            self.integral += error * dt
            # Anti-windup - chroni platformę przed generowaniem zbyt agresywnych komend[cite: 4]
            self.integral = max(min(self.integral, self.max_integral), -self.max_integral)
            output = (self.kp * error) + (self.ki * self.integral)
            # Saturacja sygnału[cite: 4]
            pi_correction = max(min(output, self.max_vx), -self.max_vx) 

        # --- MASZYNA STANÓW (FSM) ---
        
        if self.state == "APPROACH":
            # Wektory prędkości zależą od tego, do której ściany lecimy
            if self.approach_wall == "front": vx = self.max_vx
            elif self.approach_wall == "back": vx = -self.max_vx
            elif self.approach_wall == "left": vy = self.max_vy
            elif self.approach_wall == "right": vy = -self.max_vy
            
            # Przechodzimy do śledzenia, gdy znajdziemy ścianę 
            if current_target_sensor is not None and current_target_sensor <= self.setpoint:
                print(f"FSM: Osiągnięto ścianę '{self.approach_wall}' ({current_target_sensor:.2f}m).")
                self.integral = 0.0 
                self.state = "FOLLOW"
                
        elif self.state == "FOLLOW":
            # 1. Korekta PI nakładana jest zawsze na wektor poruszający się DO ŚCIANY
            if self.approach_wall == "front": vx = -pi_correction
            elif self.approach_wall == "back": vx = pi_correction
            elif self.approach_wall == "left": vy = -pi_correction
            elif self.approach_wall == "right": vy = pi_correction
            
            # 2. Narzucamy stałą prędkość WZDŁUŻ ściany w kierunku 'follow_direction'
            # Skomplikowane przypisywanie: jeśli ściana jest z przodu, "lewo/prawo" robimy osią Y.
            # Jeśli ściana jest boczna, "lewo/prawo" robimy osią X.
            if self.approach_wall in ["front", "back"]:
                if self.follow_direction == "left": vy = self.max_vy
                else: vy = -self.max_vy
            elif self.approach_wall in ["left", "right"]:
                if self.follow_direction == "left": vx = self.max_vx  # Umownie przód to lewo na mapie
                else: vx = -self.max_vx
                
            # 3. Zczytujemy czujnik sprawdzający róg na podstawie kierunku lotu
            corner_sensor = None
            if self.approach_wall in ["front", "back"]:
                 corner_sensor = left_dist if self.follow_direction == "left" else right_dist
            elif self.approach_wall in ["left", "right"]:
                 corner_sensor = front_dist if self.follow_direction == "left" else back_dist
            
            # Detekcja Narożnika
            if corner_sensor is not None and corner_sensor <= self.setpoint:
                print("FSM: Róg pokoju. Rozpoczynam obrót.")
                self.state = "TURN"
                self.turn_start_time = time.time()
                
        elif self.state == "TURN":
            # Zatrzymanie się w locie i obrót w miejscu by przenieść "śledzoną" ścianę 
            vx, vy = 0.0, 0.0
            
            # Kierunek yaw
            yaw_rate = -self.turn_yaw_rate if self.follow_direction == "left" else self.turn_yaw_rate
            
            if time.time() - self.turn_start_time >= self.turn_duration:
                print("FSM: Obrót zakończony. Kontynuacja wzdłuż nowej ściany.")
                self.integral = 0.0
                self.state = "FOLLOW"

        return vx, vy, yaw_rate