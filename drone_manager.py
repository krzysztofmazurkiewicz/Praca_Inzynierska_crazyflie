# drone_manager.py
import time
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from PyQt6.QtCore import QObject, pyqtSignal, QTimer


class DroneManager(QObject):
    # Zwraca: (czas_od_startu, z, front, back, left, right, yaw, vbat)
    telemetry_signal = pyqtSignal(float, float, float, float, float, float, float, float)
    connection_status_signal = pyqtSignal(str)

    def __init__(self, uri):
        super().__init__()
        self.uri = uri
        self.cf = Crazyflie(rw_cache='./cache')
        self.is_connected = False
        self.start_time = 0.0

        # Aktualne komendy do wysyłania w pętli (vx, vy, yaw_rate, z_distance)
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_yaw_rate = 0.0
        self.target_z = 0.0
        self.current_z = 0.0

        # Zmienne do obsługi lądowania (ominiecie Ground Effect)
        self.is_landing = False
        self.actual_z = 0.0

        # Podpinamy zdarzenia (callbacki) z biblioteki cflib
        self.cf.connected.add_callback(self._connected)
        self.cf.disconnected.add_callback(self._disconnected)
        self.cf.connection_failed.add_callback(self._connection_failed)
        self.cf.connection_lost.add_callback(self._connection_lost)

        # Timer podtrzymujący połączenie (Watchdog) - 20 Hz (co 50 ms)
        self.control_timer = QTimer()
        self.control_timer.timeout.connect(self._send_current_setpoint)
        self.control_timer.start(50)

    def connect_drone(self):
        self.connection_status_signal.emit("Łączenie...")
        self.cf.open_link(self.uri)

    def disconnect_drone(self):
        """Bezpieczne rozłączenie wywoływane z głównego wątku przy zamykaniu aplikacji."""
        self.control_timer.stop()
        if self.is_connected:
            self.cf.close_link()

    def command_takeoff(self, height):
        if self.is_connected:
            self.is_landing = False
            self.cf.supervisor.send_arming_request(True)
            self.target_z = height
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_yaw_rate = 0.0
            print(f">>> START: Uzbrojono silniki. Docelowa wysokość: {self.target_z} m")

    def command_land(self):
        if self.is_connected:
            self.is_landing = True
            self.target_z = 0.0
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_yaw_rate = 0.0
            print(">>> LĄDOWANIE: Zniżam pułap")

    def command_stop(self):
        """Awaryjne rozbrojenie silników (Kill Switch)."""
        if self.is_connected:
            self.cf.supervisor.send_arming_request(False)
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_yaw_rate = 0.0
            self.target_z = 0.0
            self.current_z = 0.0
            self.is_landing = False
            print(">>> STOP: Silniki ROZBROJONE awaryjnie")

    def _send_current_setpoint(self):
        """Wysyła aktualnie zadaną prędkość i wysokość z łagodnym narastaniem (Soft-start)."""
        if self.is_connected:
            # Odcięcie silników przy samej podłodze (ochrona przed efektem ziemi)
            if self.is_landing and self.actual_z <= 0.02:
                print(f">>> LĄDOWANIE: Osiągnięto pułap {self.actual_z:.3f} m. Odcinam silniki!")
                self.command_stop()
                return

            dz = self.target_z - self.current_z
            # 0.0015 m co 50 ms = 0.03 m/s (płynne wznoszenie i opadanie)
            max_z_step = 0.0015

            if dz > max_z_step:
                self.current_z += max_z_step
            elif dz < -max_z_step:
                self.current_z -= max_z_step
            else:
                self.current_z = self.target_z

            self.cf.commander.send_hover_setpoint(
                self.target_vx, self.target_vy, self.target_yaw_rate, self.current_z
            )

    # --- Callbacks dla cflib (wywoływane z wątku tła - NIE zatrzymywać tu QTimer!) ---

    def _connected(self, link_uri):
        self.is_connected = True
        self.start_time = time.time()
        self.target_z = 0.0
        self.current_z = 0.0
        self.is_landing = False
        self.connection_status_signal.emit("Połączono!")
        self._setup_logging()

    def _disconnected(self, link_uri):
        self.is_connected = False
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_yaw_rate = 0.0
        self.target_z = 0.0
        self.current_z = 0.0
        self.is_landing = False
        self.connection_status_signal.emit("Rozłączono")

    def _connection_failed(self, link_uri, msg):
        self.connection_status_signal.emit(f"Błąd połączenia: {msg}")

    def _connection_lost(self, link_uri, msg):
        self.is_connected = False
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_yaw_rate = 0.0
        self.target_z = 0.0
        self.current_z = 0.0
        self.is_landing = False
        self.connection_status_signal.emit(f"Utracono połączenie: {msg}")

    # --- Logowanie telemetrii ---

    def _setup_logging(self):
        # Pakiet 20 bajtów (limit CRTP LogConfig to 26 bajtów), odświeżanie 20 Hz
        self.log_conf = LogConfig(name='Telemetry', period_in_ms=50)

        # Estymata wysokości Z, kąta Yaw oraz napięcie akumulatora [V]
        self.log_conf.add_variable('stateEstimate.z', 'float')
        self.log_conf.add_variable('stateEstimate.yaw', 'float')
        self.log_conf.add_variable('pm.vbat', 'float')

        # Pomiary ToF Multi-ranger (w milimetrach)
        self.log_conf.add_variable('range.front', 'uint16_t')
        self.log_conf.add_variable('range.back', 'uint16_t')
        self.log_conf.add_variable('range.left', 'uint16_t')
        self.log_conf.add_variable('range.right', 'uint16_t')

        try:
            self.cf.log.add_config(self.log_conf)
            self.log_conf.data_received_cb.add_callback(self._log_data_received)
            self.log_conf.start()
        except Exception as e:
            print(f"Błąd logowania: {e}")

    def _log_data_received(self, timestamp, data, logconf):
        """Odbieranie fizycznych danych i wysyłka przez sygnał do głównego wątku GUI."""
        t = time.time() - self.start_time

        z = data.get('stateEstimate.z', 0.0)
        self.actual_z = z

        yaw = data.get('stateEstimate.yaw', 0.0)
        vbat = data.get('pm.vbat', 0.0)

        # Konwersja mm -> m
        front = data.get('range.front', 0) / 1000.0
        back = data.get('range.back', 0) / 1000.0
        left = data.get('range.left', 0) / 1000.0
        right = data.get('range.right', 0) / 1000.0

        self.telemetry_signal.emit(t, z, front, back, left, right, yaw, vbat)