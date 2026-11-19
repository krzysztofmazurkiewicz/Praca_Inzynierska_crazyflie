# gui_window.py
import sys
import numpy as np
from PyQt6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout,
                             QPushButton, QLabel, QDoubleSpinBox, QGroupBox,
                             QGridLayout, QStackedWidget, QButtonGroup)
from PyQt6.QtCore import Qt, pyqtSignal
import pyqtgraph as pg


class BaseStationGUI(QWidget):
    # Sygnały do logiki drona
    command_toggle_recording = pyqtSignal(bool)
    command_takeoff = pyqtSignal()
    command_land = pyqtSignal()

    command_enter_wall_following = pyqtSignal()
    command_update_mission = pyqtSignal(str, str)

    command_hover = pyqtSignal()
    command_emergency_stop = pyqtSignal()

    command_update_params = pyqtSignal(float, float, float)
    command_update_height = pyqtSignal(float)

    def __init__(self):
        super().__init__()
        self.init_ui()

    def init_ui(self):
        main_layout = QHBoxLayout()

        # --- LEWA STRONA (Wykresy Telemetryczne) ---
        left_layout = QVBoxLayout()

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

        # --- PRAWA STRONA (Radar i Sterowanie) ---
        right_layout = QVBoxLayout()

        self.radar_plot = pg.PlotWidget(title="Radar 2D (ToF)")
        self.radar_plot.setAspectLocked(True)
        self.radar_plot.setXRange(-2, 2)
        self.radar_plot.setYRange(-2, 2)
        self.radar_plot.hideAxis('bottom')
        self.radar_plot.hideAxis('left')

        self.scatter_drone = pg.ScatterPlotItem(size=15, brush=pg.mkBrush(255, 0, 0, 255))
        self.scatter_drone.addPoints([{'pos': (0, 0)}])
        self.scatter_sensors = pg.ScatterPlotItem(size=10, brush=pg.mkBrush(0, 255, 0, 255))

        # Kwadrat zadanej odległości
        pen_wall = pg.mkPen(color='r', width=2, style=Qt.PenStyle.DashLine)
        self.line_setpoint_left = pg.InfiniteLine(angle=90, pen=pen_wall)
        self.line_setpoint_right = pg.InfiniteLine(angle=90, pen=pen_wall)
        self.line_setpoint_front = pg.InfiniteLine(angle=0, pen=pen_wall)
        self.line_setpoint_back = pg.InfiniteLine(angle=0, pen=pen_wall)

        self.radar_plot.addItem(self.line_setpoint_left)
        self.radar_plot.addItem(self.line_setpoint_right)
        self.radar_plot.addItem(self.line_setpoint_front)
        self.radar_plot.addItem(self.line_setpoint_back)
        self.radar_plot.addItem(self.scatter_drone)
        self.radar_plot.addItem(self.scatter_sensors)

        right_layout.addWidget(self.radar_plot, stretch=2)

        # --- STACKED WIDGET DLA PANELU STEROWANIA ---
        self.control_stack = QStackedWidget()

        # === STRONA 1: Główny Panel Sterowania ===
        page_main = QGroupBox("Panel Sterowania")
        control_layout = QGridLayout(page_main)

        self.btn_takeoff = QPushButton("Start (Takeoff)")
        self.btn_land = QPushButton("Lądowanie (Land)")
        self.btn_wall_follow = QPushButton("Śledź Ścianę (Start)")
        self.btn_hover = QPushButton("Zawis (Hover)")

        self.btn_takeoff.clicked.connect(self.command_takeoff.emit)
        self.btn_land.clicked.connect(self.command_land.emit)
        self.btn_hover.clicked.connect(self.command_hover.emit)
        self.btn_wall_follow.clicked.connect(self.start_mission_ui)

        control_layout.addWidget(self.btn_takeoff, 0, 0)
        control_layout.addWidget(self.btn_land, 0, 1)
        control_layout.addWidget(self.btn_wall_follow, 1, 0)
        control_layout.addWidget(self.btn_hover, 1, 1)

        self.spin_hover_height = QDoubleSpinBox()
        self.spin_hover_height.setRange(0.1, 1.5)
        self.spin_hover_height.setSingleStep(0.05)
        self.spin_hover_height.setValue(0.4)
        self.spin_hover_height.valueChanged.connect(self.emit_height)

        control_layout.addWidget(QLabel("Wysokość zawisu [m]:"), 2, 0)
        control_layout.addWidget(self.spin_hover_height, 2, 1)

        self.spin_kp = QDoubleSpinBox()
        self.spin_kp.setRange(0.0, 10.0)
        self.spin_kp.setSingleStep(0.1)
        self.spin_kp.setValue(0.8)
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

        control_layout.addWidget(QLabel("Wzmocnienie Kp:"), 3, 0)
        control_layout.addWidget(self.spin_kp, 3, 1)
        control_layout.addWidget(QLabel("Wzmocnienie Ki:"), 4, 0)
        control_layout.addWidget(self.spin_ki, 4, 1)
        control_layout.addWidget(QLabel("Zadana odległość [m]:"), 5, 0)
        control_layout.addWidget(self.spin_setpoint, 5, 1)

        self.control_stack.addWidget(page_main)

        # === STRONA 2: Panel Misji (6 przycisków bez domyślnego wyboru) ===
        page_mission = QGroupBox("Zarządzanie Misją (Wall Follow)")
        mission_layout = QGridLayout(page_mission)

        mission_btn_style = (
            "QPushButton:checked { background-color: #2ecc71; color: white; font-weight: bold; }"
        )

        self.btn_dir_left = QPushButton("Śledź w LEWO")
        self.btn_dir_right = QPushButton("Śledź w PRAWO")
        for btn in (self.btn_dir_left, self.btn_dir_right):
            btn.setCheckable(True)
            btn.setStyleSheet(mission_btn_style)

        self.group_dir = QButtonGroup()
        self.group_dir.addButton(self.btn_dir_left)
        self.group_dir.addButton(self.btn_dir_right)

        self.btn_app_front = QPushButton("Ściana Przednia")
        self.btn_app_back = QPushButton("Ściana Tylna")
        self.btn_app_left = QPushButton("Ściana Lewa")
        self.btn_app_right = QPushButton("Ściana Prawa")

        for btn in (self.btn_app_front, self.btn_app_back, self.btn_app_left, self.btn_app_right):
            btn.setCheckable(True)
            btn.setMinimumHeight(35)
            btn.setStyleSheet(mission_btn_style)

        self.group_app = QButtonGroup()
        self.group_app.addButton(self.btn_app_front)
        self.group_app.addButton(self.btn_app_back)
        self.group_app.addButton(self.btn_app_left)
        self.group_app.addButton(self.btn_app_right)

        mission_layout.addWidget(self.btn_dir_left, 0, 0)
        mission_layout.addWidget(self.btn_dir_right, 0, 2)
        mission_layout.addWidget(self.btn_app_front, 1, 1)
        mission_layout.addWidget(self.btn_app_left, 2, 0)
        mission_layout.addWidget(self.btn_app_right, 2, 2)
        mission_layout.addWidget(self.btn_app_back, 3, 1)

        self.btn_exit_mission = QPushButton("Zakończ Śledzenie (Hover)")
        self.btn_exit_mission.setStyleSheet("background-color: orange; font-weight: bold;")
        self.btn_exit_mission.clicked.connect(self.stop_mission_ui)
        mission_layout.addWidget(self.btn_exit_mission, 4, 0, 1, 3)

        self.group_dir.buttonClicked.connect(self.check_and_emit_mission)
        self.group_app.buttonClicked.connect(self.check_and_emit_mission)

        self.control_stack.addWidget(page_mission)
        right_layout.addWidget(self.control_stack, stretch=1)

        # === PODGLĄD KĄTA YAW I BATERII ===
        telemetry_row = QHBoxLayout()

        self.lbl_yaw = QLabel("Yaw: 0.0°")
        self.lbl_yaw.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_yaw.setStyleSheet("font-weight: bold; font-size: 13px;")

        self.lbl_battery = QLabel("Bateria: -- V")
        self.lbl_battery.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_battery.setStyleSheet("font-weight: bold; font-size: 13px; color: gray;")

        telemetry_row.addWidget(self.lbl_yaw)
        telemetry_row.addWidget(self.lbl_battery)
        right_layout.addLayout(telemetry_row)

        # === NAGRYWANIE CSV ===
        self.btn_record_csv = QPushButton("Nagrywaj dane (CSV)")
        self.btn_record_csv.setCheckable(True)
        self.btn_record_csv.setStyleSheet(
            "background-color: #2e7d32; color: white; font-weight: bold; padding: 8px; border-radius: 4px;"
        )
        self.btn_record_csv.toggled.connect(self._on_record_toggled)
        right_layout.addWidget(self.btn_record_csv)

        # === GLOBALNY PRZYCISK AWARYJNY I STATUS ===
        self.btn_global_emergency = QPushButton("EMERGENCY STOP")
        self.btn_global_emergency.setStyleSheet(
            "background-color: red; color: white; font-weight: bold; font-size: 16px; padding: 12px; border-radius: 5px;"
        )
        self.btn_global_emergency.clicked.connect(self.command_emergency_stop.emit)
        self.btn_global_emergency.clicked.connect(self.show_main_panel)
        right_layout.addWidget(self.btn_global_emergency)

        self.lbl_status = QLabel("STATUS: Czekam na komendy")
        self.lbl_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_status.setStyleSheet("font-weight: bold; color: gray; font-size: 14px; margin-top: 10px;")
        right_layout.addWidget(self.lbl_status)

        main_layout.addLayout(left_layout, stretch=2)
        main_layout.addLayout(right_layout, stretch=1)
        self.setLayout(main_layout)

        self.time_data = []
        self.dist_actual_data = []
        self.dist_setpoint_data = []
        self.height_data = []

        self.btn_hover.clicked.connect(self.show_main_panel)
        self.btn_land.clicked.connect(self.show_main_panel)

    def _on_record_toggled(self, checked):
        if checked:
            self.btn_record_csv.setText("STOP Nagrywanie (CSV)")
            self.btn_record_csv.setStyleSheet(
                "background-color: #c62828; color: white; font-weight: bold; padding: 8px; border-radius: 4px;"
            )
        else:
            self.btn_record_csv.setText("Nagrywaj dane (CSV)")
            self.btn_record_csv.setStyleSheet(
                "background-color: #2e7d32; color: white; font-weight: bold; padding: 8px; border-radius: 4px;"
            )
        self.command_toggle_recording.emit(checked)

    def emit_params(self):
        self.command_update_params.emit(
            self.spin_kp.value(), self.spin_ki.value(), self.spin_setpoint.value()
        )

    def emit_height(self):
        self.command_update_height.emit(self.spin_hover_height.value())

    def reset_mission_buttons(self):
        """Odznacza wszystkie 6 przycisków misji (wymaga chwilowego wyłączenia exclusivity)."""
        for group in (self.group_dir, self.group_app):
            group.setExclusive(False)
            for btn in group.buttons():
                btn.setChecked(False)
            group.setExclusive(True)

    def start_mission_ui(self):
        """Otwiera panel wyboru bez aktywowania lotu."""
        self.reset_mission_buttons()
        self.control_stack.setCurrentIndex(1)
        self.command_enter_wall_following.emit()

    def stop_mission_ui(self):
        self.reset_mission_buttons()
        self.control_stack.setCurrentIndex(0)
        self.command_hover.emit()

    def show_main_panel(self):
        self.reset_mission_buttons()
        self.control_stack.setCurrentIndex(0)

    def check_and_emit_mission(self):
        """Emituje komendę lotu dopiero wtedy, gdy wybrano zarówno ścianę, jak i kierunek."""
        follow_dir = None
        if self.btn_dir_left.isChecked():
            follow_dir = "left"
        elif self.btn_dir_right.isChecked():
            follow_dir = "right"

        approach = None
        if self.btn_app_front.isChecked():
            approach = "front"
        elif self.btn_app_back.isChecked():
            approach = "back"
        elif self.btn_app_left.isChecked():
            approach = "left"
        elif self.btn_app_right.isChecked():
            approach = "right"

        if approach is not None and follow_dir is not None:
            self.command_update_mission.emit(approach, follow_dir)
        elif approach is not None:
            self.set_flight_status(f"ŚCIANA: {approach.upper()} -> wybierz kierunek!", "orange")
        elif follow_dir is not None:
            self.set_flight_status(f"KIERUNEK: {follow_dir.upper()} -> wybierz ścianę!", "orange")

    def set_flight_status(self, text, color="black"):
        self.lbl_status.setText(f"STATUS: {text}")
        self.lbl_status.setStyleSheet(f"font-weight: bold; color: {color}; font-size: 14px; margin-top: 10px;")

    def _update_battery_label(self, vbat):
        """Aktualizuje etykietę napięcia 1S LiPo z progami kolorystycznymi."""
        if vbat <= 0.0:
            self.lbl_battery.setText("Bateria: -- V")
            self.lbl_battery.setStyleSheet("font-weight: bold; font-size: 13px; color: gray;")
        elif vbat >= 3.70:
            self.lbl_battery.setText(f"Bateria: {vbat:.2f} V")
            self.lbl_battery.setStyleSheet("font-weight: bold; font-size: 13px; color: #2e7d32;")
        elif vbat >= 3.45:
            self.lbl_battery.setText(f"Bateria: {vbat:.2f} V")
            self.lbl_battery.setStyleSheet("font-weight: bold; font-size: 13px; color: #ef6c00;")
        else:
            self.lbl_battery.setText(f"Bateria: {vbat:.2f} V (NISKA!)")
            self.lbl_battery.setStyleSheet("font-weight: bold; font-size: 13px; color: #c62828;")

    def update_telemetry(self, t, height, dist_actual, dist_setpoint,
                         radar_front, radar_back, radar_left, radar_right,
                         yaw=0.0, vbat=0.0):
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

        # Filtracja punktów out-of-range (np. 32.766 m) na radarze 2D
        radar_points = []
        if radar_front is not None and 0.0 < radar_front < 4.0:
            radar_points.append({'pos': (0, radar_front)})
        if radar_back is not None and 0.0 < radar_back < 4.0:
            radar_points.append({'pos': (0, -radar_back)})
        if radar_right is not None and 0.0 < radar_right < 4.0:
            radar_points.append({'pos': (radar_right, 0)})
        if radar_left is not None and 0.0 < radar_left < 4.0:
            radar_points.append({'pos': (-radar_left, 0)})
        self.scatter_sensors.setData(radar_points)

        if dist_setpoint is not None:
            self.line_setpoint_left.setValue(-dist_setpoint)
            self.line_setpoint_right.setValue(dist_setpoint)
            self.line_setpoint_front.setValue(dist_setpoint)
            self.line_setpoint_back.setValue(-dist_setpoint)

        self.lbl_yaw.setText(f"Yaw: {yaw:.1f}°")
        self._update_battery_label(vbat)