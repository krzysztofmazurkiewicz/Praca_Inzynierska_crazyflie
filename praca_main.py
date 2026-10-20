# praca_main.py
import sys
import cflib.crtp
from PyQt6.QtWidgets import QApplication
from gui_window import BaseStationGUI
from drone_manager import DroneManager
from wall_follower import WallFollowerPI
import config

class BaseStationApp:
    def __init__(self):
        self.app = QApplication(sys.argv)
        cflib.crtp.init_drivers()
        
        self.window = BaseStationGUI()
        self.window.setWindowTitle(config.WINDOW_TITLE) 
        self.window.resize(config.WINDOW_WIDTH, config.WINDOW_HEIGHT)
        
        self.drone = DroneManager(config.URI)
        self.wall_follower = WallFollowerPI()
        self.is_wall_following = False 
        
        self.wall_follower.update_params(
            self.window.spin_kp.value(),
            self.window.spin_ki.value(),
            self.window.spin_setpoint.value()
        )
        
        self.connect_signals()
        
    def connect_signals(self):
        # Akcje lotu
        self.window.command_takeoff.connect(self.takeoff)
        self.window.command_land.connect(self.land)
        self.window.command_start_wall_following.connect(self.start_wall_following)
        
        # NOWE: Zawis, Wysokość oraz Emergency Stop
        self.window.command_hover.connect(self.hover_drone)
        self.window.command_update_height.connect(self.update_hover_height)
        self.window.command_emergency_stop.connect(self.emergency_stop)
        
        # Aktualizacja Nastaw PI
        self.window.command_update_params.connect(self.update_pi_params)
        
        # Telemetria z drona
        self.drone.telemetry_signal.connect(self.handle_telemetry)
        self.drone.connection_status_signal.connect(self.handle_connection_status)

    def handle_connection_status(self, msg):
        # Odetnij długi zrzut błędu - weź tylko pierwszą linijkę do paska tytułowego okna
        short_msg = msg.split('\n')[0]
        self.window.setWindowTitle(f"{config.WINDOW_TITLE} | Status: {short_msg}")
        
        if "Połączono!" in msg:
            self.window.set_flight_status("POŁĄCZONO - Gotowy", "green")
        elif "Rozłączono" in msg or "Utracono" in msg or "Błąd" in msg:
            # Czysty, krótki status w GUI zamiast ściany tekstu
            self.window.set_flight_status("NIE POŁĄCZONO", "red")

    def takeoff(self):
        # Pobieramy pułap do startu bezpośrednio z nowego pola numerycznego
        target_h = self.window.spin_hover_height.value()
        self.drone.command_takeoff(target_h)
        self.window.set_flight_status(f"START ({target_h}m)", "blue")

    def land(self):
        self.is_wall_following = False
        self.drone.command_land()
        self.window.set_flight_status("LĄDOWANIE...", "orange")

    def start_wall_following(self):
        print("Aktywacja: Śledzenie lewej ściany")
        self.is_wall_following = True
        self.wall_follower.reset()
        self.drone.target_vx = 0.0 # Do późniejszego ustawienia ruchu do przodu
        self.window.set_flight_status("ŚLEDZENIE ŚCIANY", "purple")

    def hover_drone(self):
        # NOWE: Przerwanie śledzenia i wejście w stabilny zawis
        self.is_wall_following = False
        target_h = self.window.spin_hover_height.value()
        
        # Zerujemy prędkości posuwiste drona, ale aktualizujemy docelową wysokość
        self.drone.target_vx = 0.0
        self.drone.target_vy = 0.0
        self.drone.target_yaw_rate = 0.0
        self.drone.target_z = target_h
        
        print(f"Aktywacja: Zawis na wysokości {target_h}m")
        self.window.set_flight_status(f"W ZAWISIE ({target_h}m)", "blue")

    def update_hover_height(self, height):
        # NOWE: Zmiana wysokości wywoływana strzałkami w GUI w trakcie lotu
        if self.drone.target_z > 0.0:
            self.drone.target_z = height
            # Aktualizujemy napis statusu, jeśli aktualnie dron nie wykonuje innych misji
            if not self.is_wall_following:
                self.window.set_flight_status(f"W ZAWISIE ({height}m)", "blue")

    def emergency_stop(self):
        # NOWE: Natychmiastowe odcięcie silników drona
        self.is_wall_following = False
        self.drone.command_stop() # Metoda, która realizuje sprzętowy Kill Switch
        self.window.set_flight_status("ZATRZYMANO AWARYJNIE", "red")

    def update_pi_params(self, kp, ki, setpoint):
        self.wall_follower.update_params(kp, ki, setpoint)

    def handle_telemetry(self, t, height, front, back, left, right):
        setpoint = self.wall_follower.setpoint
        actual_dist = left
        
        if self.is_wall_following and actual_dist is not None and actual_dist > 0.0:
            vy = self.wall_follower.compute(actual_dist)
            self.drone.target_vy = vy
            
        self.window.update_telemetry(t, height, actual_dist, setpoint, front, back, left, right)

    def run(self):
        self.window.show()
        self.drone.connect_drone()
        exit_code = self.app.exec()
        self.drone.disconnect_drone()
        sys.exit(exit_code)

if __name__ == '__main__':
    station = BaseStationApp()
    station.run()