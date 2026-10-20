# gui_window.py
import sys
import numpy as np
from PyQt6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, 
                             QPushButton, QLabel, QDoubleSpinBox, QGroupBox, QGridLayout)
from PyQt6.QtCore import Qt, pyqtSignal
import pyqtgraph as pg

class BaseStationGUI(QWidget):
    # Sygnały do logiki drona
    command_takeoff = pyqtSignal()
    command_land = pyqtSignal()
    command_start_wall_following = pyqtSignal()
    
    # NOWE: Rozdzielone sygnały zawisu i zatrzymania awaryjnego
    command_hover = pyqtSignal()
    command_emergency_stop = pyqtSignal()
    
    command_update_params = pyqtSignal(float, float, float)
    command_update_height = pyqtSignal(float) # NOWE: dynamiczna zmiana wysokości
    
    def __init__(self):
        super().__init__()
        self.init_ui()

    def init_ui(self):
        main_layout = QHBoxLayout()
        left_layout = QVBoxLayout()
        
        # Wykresy Z i Odległości
        self.plot_height = pg.PlotWidget(title="Wysokość (Z) [m]")
        self.plot_height.showGrid(x=True, y=True)
        self.curve_height = self.plot_height.plot(pen='c')
        
        self.plot_distance = pg.PlotWidget(title="Odległość od ściany [m]")
        self.plot_distance.showGrid(x=True, y=True)
        self.plot_distance.addLegend()
        self.curve_actual_dist = self.plot_distance.plot(pen='y', name="Rzeczywista (PV)")
        self.curve_setpoint_dist = self.plot_distance.plot(pen='r', name="Zadana (SP)")
        
        left_layout.addWidget(self.plot_height)
        left_layout.addWidget(self.plot_distance)
        
        right_layout = QVBoxLayout()
        
        # Radar 2D
        self.radar_plot = pg.PlotWidget(title="Radar 2D (ToF)")
        self.radar_plot.setAspectLocked(True)
        self.radar_plot.setXRange(-2, 2)
        self.radar_plot.setYRange(-2, 2)
        self.radar_plot.hideAxis('bottom')
        self.radar_plot.hideAxis('left')
        
        self.scatter_drone = pg.ScatterPlotItem(size=15, brush=pg.mkBrush(255, 0, 0, 255))
        self.scatter_drone.addPoints([{'pos': (0, 0)}])
        self.scatter_sensors = pg.ScatterPlotItem(size=10, brush=pg.mkBrush(0, 255, 0, 255))
        
        pen_wall = pg.mkPen(color='r', width=2, style=Qt.PenStyle.DashLine)
        self.line_setpoint_wall = pg.InfiniteLine(angle=90, pen=pen_wall)
        
        self.radar_plot.addItem(self.line_setpoint_wall)
        self.radar_plot.addItem(self.scatter_drone)
        self.radar_plot.addItem(self.scatter_sensors)
        
        # --- PANEL STEROWANIA ---
        control_group = QGroupBox("Panel Sterowania")
        control_layout = QGridLayout()
        
        self.btn_takeoff = QPushButton("Start (Takeoff)")
        self.btn_land = QPushButton("Lądowanie (Land)")
        self.btn_wall_follow = QPushButton("Śledź Ścianę (Start)")
        self.btn_hover = QPushButton("Zawis (Hover)") # Nowy zwykły przycisk
        
        # NOWE: Ekstremalnie widoczny przycisk Emergency Stop
        self.btn_emergency = QPushButton("EMERGENCY STOP")
        self.btn_emergency.setStyleSheet(
            "background-color: red; color: white; font-weight: bold; font-size: 14px; padding: 10px;"
        )
        
        self.btn_takeoff.clicked.connect(self.command_takeoff.emit)
        self.btn_land.clicked.connect(self.command_land.emit)
        self.btn_wall_follow.clicked.connect(self.command_start_wall_following.emit)
        self.btn_hover.clicked.connect(self.command_hover.emit)
        self.btn_emergency.clicked.connect(self.command_emergency_stop.emit)
        
        control_layout.addWidget(self.btn_takeoff, 0, 0)
        control_layout.addWidget(self.btn_land, 0, 1)
        control_layout.addWidget(self.btn_wall_follow, 1, 0)
        control_layout.addWidget(self.btn_hover, 1, 1)
        
        # NOWE: Płynne ustawianie wysokości zawisu
        self.spin_hover_height = QDoubleSpinBox()
        self.spin_hover_height.setRange(0.1, 1.5)
        self.spin_hover_height.setSingleStep(0.05)
        self.spin_hover_height.setValue(0.4)
        self.spin_hover_height.valueChanged.connect(self.emit_height)

        control_layout.addWidget(QLabel("Wysokość zawisu [m]:"), 2, 0)
        control_layout.addWidget(self.spin_hover_height, 2, 1)
        
        # Przycisk awaryjny rozciągnięty na dwie kolumny
        control_layout.addWidget(self.btn_emergency, 3, 0, 1, 2)
        
        self.spin_kp = QDoubleSpinBox()
        self.spin_kp.setRange(0.0, 10.0)
        self.spin_kp.setSingleStep(0.1)
        self.spin_kp.setValue(0.5)
        self.spin_kp.valueChanged.connect(self.emit_params)
        
        self.spin_ki = QDoubleSpinBox()
        self.spin_ki.setRange(0.0, 5.0)
        self.spin_ki.setDecimals(3)
        self.spin_ki.setSingleStep(0.01)
        self.spin_ki.setValue(0.01)
        self.spin_ki.valueChanged.connect(self.emit_params)
        
        self.spin_setpoint = QDoubleSpinBox()
        self.spin_setpoint.setRange(0.1, 2.0)
        self.spin_setpoint.setSingleStep(0.05)
        self.spin_setpoint.setValue(0.5)
        self.spin_setpoint.valueChanged.connect(self.emit_params)
        
        control_layout.addWidget(QLabel("Wzmocnienie Kp:"), 4, 0)
        control_layout.addWidget(self.spin_kp, 4, 1)
        control_layout.addWidget(QLabel("Wzmocnienie Ki:"), 5, 0)
        control_layout.addWidget(self.spin_ki, 5, 1)
        control_layout.addWidget(QLabel("Zadana odległość [m]:"), 6, 0)
        control_layout.addWidget(self.spin_setpoint, 6, 1)
        
        self.lbl_status = QLabel("STATUS: Czekam na komendy")
        self.lbl_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_status.setStyleSheet("font-weight: bold; color: gray; font-size: 14px;")
        control_layout.addWidget(self.lbl_status, 7, 0, 1, 2)
        
        control_group.setLayout(control_layout)
        
        right_layout.addWidget(self.radar_plot, stretch=2)
        right_layout.addWidget(control_group, stretch=1)
        
        main_layout.addLayout(left_layout, stretch=2)
        main_layout.addLayout(right_layout, stretch=1)
        
        self.setLayout(main_layout)
        
        self.time_data = []
        self.dist_actual_data = []
        self.dist_setpoint_data = []
        self.height_data = []

    def emit_params(self):
        self.command_update_params.emit(
            self.spin_kp.value(), self.spin_ki.value(), self.spin_setpoint.value()
        )

    def emit_height(self):
        self.command_update_height.emit(self.spin_hover_height.value())

    def set_flight_status(self, text, color="black"):
        self.lbl_status.setText(f"STATUS: {text}")
        self.lbl_status.setStyleSheet(f"font-weight: bold; color: {color}; font-size: 14px;")

    def update_telemetry(self, t, height, dist_actual, dist_setpoint, radar_front, radar_back, radar_left, radar_right):
        self.time_data.append(t)
        self.height_data.append(height)
        self.dist_actual_data.append(dist_actual)
        self.dist_setpoint_data.append(dist_setpoint)
        
        if len(self.time_data) > 300:
            self.time_data.pop(0)
            self.height_data.pop(0)
            self.dist_actual_data.pop(0)
            self.dist_setpoint_data.pop(0)
            
        self.curve_height.setData(self.time_data, self.height_data)
        self.curve_actual_dist.setData(self.time_data, self.dist_actual_data)
        self.curve_setpoint_dist.setData(self.time_data, self.dist_setpoint_data)
        
        radar_points = []
        if radar_front is not None: radar_points.append({'pos': (0, radar_front)})
        if radar_back is not None: radar_points.append({'pos': (0, -radar_back)})
        if radar_right is not None: radar_points.append({'pos': (radar_right, 0)})
        if radar_left is not None: radar_points.append({'pos': (-radar_left, 0)})
        self.scatter_sensors.setData(radar_points)
        
        if dist_setpoint is not None:
            self.line_setpoint_wall.setValue(-dist_setpoint)