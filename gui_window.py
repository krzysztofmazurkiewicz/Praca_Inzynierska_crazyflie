# gui_window.py
import sys
import numpy as np
from PyQt6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, 
                             QPushButton, QLabel, QSlider, QGroupBox, QGridLayout)
from PyQt6.QtCore import Qt, pyqtSignal
import pyqtgraph as pg

class BaseStationGUI(QWidget):
    # Sygnały do wysyłania komend z GUI do logiki drona
    command_takeoff = pyqtSignal()
    command_land = pyqtSignal()
    command_start_wall_following = pyqtSignal()
    command_stop_wall_following = pyqtSignal()
    
    def __init__(self):
        super().__init__()
        self.init_ui()

    def init_ui(self):
        # Główny układ poziomy (Lewa strona: wykresy, Prawa: Radar + Sterowanie)
        main_layout = QHBoxLayout()
        
        # --- LEWA STRONA (Wykresy Telemetryczne) ---
        left_layout = QVBoxLayout()
        
        # Wykres 1: Uchyb i odległość (Wall Following)
        self.plot_distance = pg.PlotWidget(title="Odległość od ściany [m]")
        self.plot_distance.showGrid(x=True, y=True)
        self.plot_distance.addLegend()
        self.curve_actual_dist = self.plot_distance.plot(pen='y', name="Rzeczywista (PV)")
        self.curve_setpoint_dist = self.plot_distance.plot(pen='r', name="Zadana (SP)")
        
        # Wykres 2: Wysokość Z
        self.plot_height = pg.PlotWidget(title="Wysokość (Z) [m]")
        self.plot_height.showGrid(x=True, y=True)
        self.curve_height = self.plot_height.plot(pen='c')
        
        left_layout.addWidget(self.plot_distance)
        left_layout.addWidget(self.plot_height)
        
        # --- PRAWA STRONA (Radar i Sterowanie) ---
        right_layout = QVBoxLayout()
        
        # Radar 2D (Wizualizacja Multi-ranger deck)
        self.radar_plot = pg.PlotWidget(title="Radar 2D (ToF)")
        self.radar_plot.setAspectLocked(True) # Zachowaj proporcje kwadratu
        self.radar_plot.setXRange(-2, 2)
        self.radar_plot.setYRange(-2, 2)
        self.radar_plot.hideAxis('bottom')
        self.radar_plot.hideAxis('left')
        
        # Centralny punkt (Dron) i punkty z sensorów (Przód, Tył, Lewo, Prawo)
        self.scatter_drone = pg.ScatterPlotItem(size=15, brush=pg.mkBrush(255, 0, 0, 255))
        self.scatter_drone.addPoints([{'pos': (0, 0)}])
        self.scatter_sensors = pg.ScatterPlotItem(size=10, brush=pg.mkBrush(0, 255, 0, 255))
        
        self.radar_plot.addItem(self.scatter_drone)
        self.radar_plot.addItem(self.scatter_sensors)
        
        # Panel Sterowania i Nastaw
        control_group = QGroupBox("Panel Sterowania")
        control_layout = QGridLayout()
        
        self.btn_takeoff = QPushButton("Start (Takeoff)")
        self.btn_land = QPushButton("Lądowanie (Land)")
        self.btn_wall_follow = QPushButton("Śledź Ścianę (Start)")
        self.btn_stop = QPushButton("Zatrzymaj (Stop/Hover)")
        
        # Przypisanie sygnałów do przycisków
        self.btn_takeoff.clicked.connect(self.command_takeoff.emit)
        self.btn_land.clicked.connect(self.command_land.emit)
        self.btn_wall_follow.clicked.connect(self.command_start_wall_following.emit)
        self.btn_stop.clicked.connect(self.command_stop_wall_following.emit)
        
        control_layout.addWidget(self.btn_takeoff, 0, 0)
        control_layout.addWidget(self.btn_land, 0, 1)
        control_layout.addWidget(self.btn_wall_follow, 1, 0)
        control_layout.addWidget(self.btn_stop, 1, 1)
        
        # Suwaki (Przykładowo P)
        self.lbl_p = QLabel("Wzmocnienie P: 0.5")
        self.slider_p = QSlider(Qt.Orientation.Horizontal)
        self.slider_p.setRange(0, 50) # 0.0 do 5.0
        self.slider_p.setValue(5)
        self.slider_p.valueChanged.connect(self.update_p_label)
        
        control_layout.addWidget(self.lbl_p, 2, 0, 1, 2)
        control_layout.addWidget(self.slider_p, 3, 0, 1, 2)
        
        control_group.setLayout(control_layout)
        
        right_layout.addWidget(self.radar_plot, stretch=2)
        right_layout.addWidget(control_group, stretch=1)
        
        # Dodanie układów do głównego okna
        main_layout.addLayout(left_layout, stretch=2)
        main_layout.addLayout(right_layout, stretch=1)
        
        self.setLayout(main_layout)
        
        # Dane do buforowania historii wykresów
        self.time_data = []
        self.dist_actual_data = []
        self.dist_setpoint_data = []
        self.height_data = []

    def update_p_label(self, value):
        val_float = value / 10.0
        self.lbl_p.setText(f"Wzmocnienie P: {val_float:.1f}")

    def update_telemetry(self, t, height, dist_actual, dist_setpoint, radar_front, radar_back, radar_left, radar_right):
        """Funkcja wywoływana z zewnątrz do aktualizacji GUI nowymi danymi"""
        
        # Aktualizacja historii wykresów (utrzymujemy max 100 ostatnich próbek)
        self.time_data.append(t)
        self.height_data.append(height)
        self.dist_actual_data.append(dist_actual)
        self.dist_setpoint_data.append(dist_setpoint)
        
        if len(self.time_data) > 100:
            self.time_data.pop(0)
            self.height_data.pop(0)
            self.dist_actual_data.pop(0)
            self.dist_setpoint_data.pop(0)
            
        # Rysowanie wykresów
        self.curve_height.setData(self.time_data, self.height_data)
        self.curve_actual_dist.setData(self.time_data, self.dist_actual_data)
        self.curve_setpoint_dist.setData(self.time_data, self.dist_setpoint_data)
        
        # Aktualizacja Radaru 2D
        # Układ współrzędnych: przód to +Y, prawo to +X
        radar_points = []
        if radar_front is not None: radar_points.append({'pos': (0, radar_front)})
        if radar_back is not None: radar_points.append({'pos': (0, -radar_back)})
        if radar_right is not None: radar_points.append({'pos': (radar_right, 0)})
        if radar_left is not None: radar_points.append({'pos': (-radar_left, 0)})
        
        self.scatter_sensors.setData(radar_points)