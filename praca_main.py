# praca_main.py
import sys
import math
import random
from PyQt6.QtWidgets import QApplication
from PyQt6.QtCore import QTimer
from gui_window import BaseStationGUI
import config

class MockDroneSimulator:
    """Tymczasowa klasa udająca drona do testów GUI"""
    def __init__(self):
        self.t = 0.0
        self.dt = config.GUI_REFRESH_RATE_MS / 1000.0
        self.setpoint = config.DEFAULT_SETPOINT_DISTANCE
        
    def get_data(self):
        self.t += self.dt
        
        # Generowanie sztucznych danych (np. dron zbliżający się do ściany po sinusoidzie + szum)
        height = 0.3 + 0.1 * math.sin(self.t) + random.uniform(-0.01, 0.01)
        actual_dist = self.setpoint + 0.2 * math.cos(self.t * 0.5) + random.uniform(-0.02, 0.02)
        
        # Odczyty z czujników ToF (symulacja)
        front = 1.0 + random.uniform(-0.05, 0.05)
        back = 1.5
        left = actual_dist # Zakładamy śledzenie lewej ściany
        right = 2.0
        
        return self.t, height, actual_dist, self.setpoint, front, back, left, right

def main():
    app = QApplication(sys.argv)
    
    # Tworzenie Głównego Okna
    window = BaseStationGUI()
    window.setWindowTitle(config.WINDOW_TITLE)
    window.resize(config.WINDOW_WIDTH, config.WINDOW_HEIGHT)
    
    # Inicjalizacja atrapy drona
    simulator = MockDroneSimulator()
    
    # Reakcje na przyciski (na razie tylko wypisują w konsoli)
    window.command_takeoff.connect(lambda: print("Komenda: TAKEOFF"))
    window.command_land.connect(lambda: print("Komenda: LAND"))
    window.command_start_wall_following.connect(lambda: print("Komenda: START WALL FOLLOWING"))
    window.command_stop_wall_following.connect(lambda: print("Komenda: STOP/HOVER"))
    
    # Funkcja aktualizująca, wywoływana przez timer
    def update_loop():
        # Pobranie nowych danych i wysłanie do interfejsu
        t, h, dist, sp, f, b, l, r = simulator.get_data()
        window.update_telemetry(t, h, dist, sp, f, b, l, r)
        
    # Pętla odświeżania GUI
    timer = QTimer()
    timer.timeout.connect(update_loop)
    timer.start(config.GUI_REFRESH_RATE_MS)
    
    window.show()
    sys.exit(app.exec())

if __name__ == '__main__':
    main()