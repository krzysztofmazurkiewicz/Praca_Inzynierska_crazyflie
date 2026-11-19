# praca_main.py
import sys
import cflib.crtp
import os
import csv
from datetime import datetime
from PyQt6.QtWidgets import QApplication
from PyQt6.QtCore import Qt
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
        
        # Inicjalizacja domyślnych wartości z GUI
        self.wall_follower.update_params(
            self.window.spin_kp.value(),
            self.window.spin_ki.value(),
            self.window.spin_setpoint.value()
        )
        
        self.connect_signals()
        self.setup_keyboard_control()

        self.is_recording = False
        self.csv_file = None
        self.csv_writer = None
        self.rec_start_t = None
        
    def connect_signals(self):
        self.window.command_takeoff.connect(self.takeoff)
        self.window.command_land.connect(self.land)
        self.window.command_enter_wall_following.connect(self.enter_wall_following)
        self.window.command_update_mission.connect(self.update_mission)
        
        self.window.command_hover.connect(self.hover_drone)
        self.window.command_update_height.connect(self.update_hover_height)
        self.window.command_emergency_stop.connect(self.emergency_stop)
        self.window.command_update_params.connect(self.update_pi_params)
        
        self.drone.telemetry_signal.connect(self.handle_telemetry)
        self.drone.connection_status_signal.connect(self.handle_connection_status)

        # Aktualizacja Nastaw PI
        self.window.command_update_params.connect(self.update_pi_params)
        
        # NOWE: Zmiana konfiguracji z panelu krzyżaka
        self.window.command_update_mission.connect(self.update_mission)
        self.window.command_toggle_recording.connect(self.toggle_csv_recording)

    def toggle_csv_recording(self, active):
        if active:
            os.makedirs("logs", exist_ok=True)
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filepath = os.path.join("logs", f"yaw_open_loop_{timestamp}.csv")

            self.csv_file = open(filepath, mode="w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                "time_rel_s",
                "time_drone_s",
                "mode",
                "fsm_state",
                "yaw_deg",
                "target_yaw_rate_deg_s",
                "target_vx_ms",
                "target_vy_ms",
                "height_z_m",
                "front_m",
                "back_m",
                "left_m",
                "right_m"
            ])
            self.rec_start_t = None
            self.is_recording = True
            print(f">>> CSV: Rozpoczęto zapis do {filepath}")
        else:
            self.stop_csv_recording()

    def stop_csv_recording(self):
        if self.is_recording:
            self.is_recording = False
            if self.csv_file is not None:
                self.csv_file.flush()
                self.csv_file.close()
                self.csv_file = None
                self.csv_writer = None
            print(">>> CSV: Zapis zakończony i plik zamknięty.")

    def setup_keyboard_control(self):
        # Parametry prędkości dla trybu ręcznego
        self.manual_vx = 0.2          # m/s
        self.manual_vy = 0.2          # m/s
        self.manual_yaw_rate = 45.0   # stopnie/sekundę (deg/s)
        self.manual_z_step = 0.05     # Skok zmiany wysokości klawiszami (m)

        # Zastępujemy domyślne zdarzenia klawiatury w oknie naszymi funkcjami
        self.window.keyPressEvent = self.handle_key_press
        self.window.keyReleaseEvent = self.handle_key_release

    def handle_key_press(self, event):
        # Klawiatura działa tylko wtedy, gdy NIE śledzimy ściany (tryb Manual Override)
        if self.is_wall_following:
            return

        key = event.key()

        # Góra / Dół (Shift / Ctrl) - dopuszczamy powtarzanie przy przytrzymaniu
        if key == Qt.Key.Key_Shift:
            new_z = min(self.drone.target_z + self.manual_z_step, 1.5)
            self.drone.target_z = new_z
            self.window.spin_hover_height.setValue(new_z)
            return
        elif key == Qt.Key.Key_Control:
            new_z = max(self.drone.target_z - self.manual_z_step, 0.1)
            self.drone.target_z = new_z
            self.window.spin_hover_height.setValue(new_z)
            return

        # Ignorujemy systemowy auto-repeat dla płynnego ruchu i obrotu
        if event.isAutoRepeat():
            return

        # Przód / Tył
        if key == Qt.Key.Key_W:
            self.drone.target_vx = self.manual_vx
        elif key == Qt.Key.Key_S:
            self.drone.target_vx = -self.manual_vx

        # Lewo / Prawo
        elif key == Qt.Key.Key_A:
            self.drone.target_vy = self.manual_vy
        elif key == Qt.Key.Key_D:
            self.drone.target_vy = -self.manual_vy

        # Obrót wokół własnej osi (Yaw) - Q w lewo (+), E w prawo (-)
        elif key == Qt.Key.Key_Q:
            self.drone.target_yaw_rate = self.manual_yaw_rate
        elif key == Qt.Key.Key_E:
            self.drone.target_yaw_rate = -self.manual_yaw_rate

    def handle_key_release(self, event):
        # Ignorujemy auto-repeat, żeby przytrzymany klawisz nie "szarpał" zerowaniem prędkości
        if self.is_wall_following or event.isAutoRepeat():
            return

        key = event.key()
        if key in (Qt.Key.Key_W, Qt.Key.Key_S):
            self.drone.target_vx = 0.0
        elif key in (Qt.Key.Key_A, Qt.Key.Key_D):
            self.drone.target_vy = 0.0
        elif key in (Qt.Key.Key_Q, Qt.Key.Key_E):
            self.drone.target_yaw_rate = 0.0

    def handle_connection_status(self, msg):
        self.window.setWindowTitle(f"{config.WINDOW_TITLE} | Status: {msg}")
        short_msg = msg.split('\n')[0]
        if "Połączono!" in msg:
            self.window.set_flight_status("POŁĄCZONO - Gotowy", "green")
        elif "Rozłączono" in msg or "Utracono" in msg or "Błąd" in msg:
            self.window.set_flight_status("NIE POŁĄCZONO", "red")

    def takeoff(self):
        target_h = self.window.spin_hover_height.value()
        self.drone.command_takeoff(target_h)
        self.window.set_flight_status(f"START ({target_h}m)", "blue")

    def land(self):
        self.is_wall_following = False
        self.drone.command_land()
        self.window.set_flight_status("LĄDOWANIE...", "orange")
        self.wall_follower.clear_mission()

    def enter_wall_following(self):
        """Wejście w panel wyboru: dron zawisa w miejscu i czeka na wybranie obu opcji."""
        print("Tryb śledzenia otwarty: is_ready = False (oczekiwanie na wybór ściany i kierunku)")
        self.is_wall_following = True
        self.wall_follower.clear_mission()
        
        # Bezpieczny zawis w trakcie wybierania
        self.drone.target_vx = 0.0
        self.drone.target_vy = 0.0
        self.drone.target_yaw_rate = 0.0
        
        self.window.set_flight_status("WYBIERZ ŚCIANĘ I KIERUNEK", "orange")

    def update_mission(self, approach, follow):
        """Uruchamia lot dopiero, gdy użytkownik wybrał i ścianę, i kierunek."""
        if self.is_wall_following:
            print(f"Misja gotowa (is_ready = True): Approach='{approach}', Follow='{follow}'")
            self.wall_follower.set_mission(approach_wall=approach, follow_direction=follow)
            self.window.set_flight_status(f"ŚLEDZENIE ({approach.upper()} -> {follow.upper()})", "purple")

    def hover_drone(self):
        self.is_wall_following = False
        target_h = self.window.spin_hover_height.value()
        self.drone.target_vx = 0.0
        self.drone.target_vy = 0.0
        self.drone.target_yaw_rate = 0.0
        self.drone.target_z = target_h
        self.window.set_flight_status(f"W ZAWISIE ({target_h}m)", "blue")
        self.wall_follower.clear_mission()

    def update_hover_height(self, height):
        if self.drone.target_z > 0.0:
            self.drone.target_z = height
            if not self.is_wall_following:
                self.window.set_flight_status(f"W ZAWISIE ({height}m)", "blue")

    def emergency_stop(self):
        self.is_wall_following = False
        self.drone.command_stop() 
        self.window.set_flight_status("ZATRZYMANO AWARYJNIE", "red")
        self.wall_follower.clear_mission()

    def update_pi_params(self, kp, ki, setpoint):
        self.wall_follower.update_params(kp, ki, setpoint)

    def handle_telemetry(self, t, height, front, back, left, right, yaw):
        setpoint = self.wall_follower.setpoint
        sensor_map = {"front": front, "back": back, "left": left, "right": right}
        actual_dist = sensor_map.get(self.wall_follower.approach_wall, left)

        if self.is_wall_following and self.wall_follower.is_ready:
            vx, vy, yaw_cmd = self.wall_follower.compute(front, back, left, right)
            self.drone.target_vx = vx
            self.drone.target_vy = vy
            self.drone.target_yaw_rate = yaw_cmd

        # Zapis do CSV (jeśli nagrywanie jest włączone)
        if self.is_recording and self.csv_writer is not None:
            if self.rec_start_t is None:
                self.rec_start_t = t
            t_rel = t - self.rec_start_t
            mode = "WALL_FOLLOW" if (self.is_wall_following and self.wall_follower.is_ready) else "MANUAL"
            fsm_state = self.wall_follower.state if mode == "WALL_FOLLOW" else "IDLE"

            self.csv_writer.writerow([
                f"{t_rel:.3f}",
                f"{t:.3f}",
                mode,
                fsm_state,
                f"{yaw:.3f}",
                f"{self.drone.target_yaw_rate:.2f}",
                f"{self.drone.target_vx:.3f}",
                f"{self.drone.target_vy:.3f}",
                f"{height:.3f}",
                f"{front:.3f}",
                f"{back:.3f}",
                f"{left:.3f}",
                f"{right:.3f}",
            ])

        # LOGIKA LĄDOWANIA I OMINIĘCIA EFEKTU ZIEMI
        if self.drone.target_z == 0.0 and height < 0.05:
            if self.drone.target_vx == 0.0 and self.drone.target_vy == 0.0:
                print(f"Pułap {height:.3f} m osiągnięty. Odcięcie silników (Ground Effect).")
                self.drone.command_stop()

        self.window.update_telemetry(
            t, height, actual_dist, setpoint, front, back, left, right, yaw=yaw
        )
    def run(self):
        self.window.show()
        self.drone.connect_drone()
        exit_code = self.app.exec()
        self.stop_csv_recording()
        self.drone.disconnect_drone()
        sys.exit(exit_code)
        

if __name__ == '__main__':
    station = BaseStationApp()
    station.run()