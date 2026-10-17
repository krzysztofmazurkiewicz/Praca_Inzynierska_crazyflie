# praca_main.py
import sys
import cflib.crtp
from PyQt6.QtWidgets import QApplication
from gui_window import BaseStationGUI
from drone_manager import DroneManager
import config

class BaseStationApp:
    def __init__(self):
        self.app = QApplication(sys.argv)
        
        # 1. Inicjalizacja sterowników radiowych dla drona
        cflib.crtp.init_drivers()
        
        # 2. Tworzenie Głównego Okna
        self.window = BaseStationGUI()
        self.window.setWindowTitle(config.WINDOW_TITLE)
        self.window.resize(config.WINDOW_WIDTH, config.WINDOW_HEIGHT)
        
        # 3. Inicjalizacja prawdziwego menedżera drona
        self.drone = DroneManager(config.URI)
        
        # 4. Podłączenie sygnałów
        self.connect_signals()
        
    def connect_signals(self):
        # --- Z GUI DO DRONA ---
        self.window.command_takeoff.connect(
            lambda: self.drone.command_takeoff(config.DEFAULT_HEIGHT)
        )
        self.window.command_land.connect(self.drone.command_land)
        
        # Przycisk STOP chwilowo połączymy z zawisem (hover)
        self.window.command_stop_wall_following.connect(self.drone.command_stop)
        
        # (Logikę dla 'command_start_wall_following' wdrożymy jak napiszemy regulator)
        
        # --- Z DRONA DO GUI ---
        # Przechwytujemy telemetrię
        self.drone.telemetry_signal.connect(self.handle_telemetry)
        
        # Wyświetlanie statusu w tytule okna
        self.drone.connection_status_signal.connect(
            lambda msg: self.window.setWindowTitle(f"{config.WINDOW_TITLE} | Status: {msg}")
        )
        
    def handle_telemetry(self, t, height, front, back, left, right):
        """Przetwarza surowe dane z drona na format dla GUI"""
        # Aktualny setpoint odległości i "zastępcza" funkcja regulatora uchybu
        # Zanim napiszemy regulator, zróbmy proste wyświetlanie: 
        # Zmierzona odległość od lewej ściany kontra zadana odległość
        setpoint = config.DEFAULT_SETPOINT_DISTANCE
        actual_dist = left # Załóżmy, że śledzimy lewą ścianę
        
        # Wysyłamy do rysowania w GUI
        self.window.update_telemetry(
            t, height, actual_dist, setpoint, front, back, left, right
        )

    def run(self):
        self.window.show()
        # Automatyczne rozpoczęcie łączenia przy starcie aplikacji
        self.drone.connect_drone()
        
        # Zamknięcie łącza z dronem po zamknięciu aplikacji
        exit_code = self.app.exec()
        self.drone.disconnect_drone()
        sys.exit(exit_code)

if __name__ == '__main__':
    station = BaseStationApp()
    station.run()