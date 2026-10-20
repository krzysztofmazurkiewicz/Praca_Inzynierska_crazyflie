# wall_follower.py
import time
import config

class WallFollowerPI:
    def __init__(self):
        # Pobranie domyślnych nastaw z pliku konfiguracyjnego
        self.kp = config.DEFAULT_KP
        self.ki = config.DEFAULT_KI
        self.setpoint = config.DEFAULT_SETPOINT_DISTANCE
        
        self.integral = 0.0
        self.last_time = time.time()
        
        # Limity bezpieczeństwa dla regulatora
        self.max_vy = 0.25  # Max prędkość boczna (m/s)
        self.max_integral = 0.5 # Anti-windup dla członu całkującego

    def update_params(self, kp, ki, setpoint):
        """Aktualizacja parametrów w locie z poziomu interfejsu GUI"""
        self.kp = kp
        self.ki = ki
        self.setpoint = setpoint

    def reset(self):
        """Wywoływane przy każdym starcie algorytmu, czyści pamięć całki i czas"""
        self.integral = 0.0
        self.last_time = time.time()

    def compute(self, current_left_distance):
        """Zwraca żądaną prędkość boczną (vy) dla drona na podstawie uchybu"""
        current_time = time.time()
        dt = current_time - self.last_time
        
        # Zabezpieczenie przed dzieleniem przez zero
        if dt <= 0.0:
            dt = 0.01
        self.last_time = current_time

        # Obliczenie uchybu: zadana odległość - rzeczywista
        # Przykład: Zadana 0.5m, rzeczywista 0.3m (za blisko) -> uchyb = +0.2m
        error = self.setpoint - current_left_distance

        # Całkowanie z metodą anti-windup (ograniczenie maksymalnego przyrostu)
        self.integral += error * dt
        self.integral = max(min(self.integral, self.max_integral), -self.max_integral)

        # Równanie regulatora PI
        output = (self.kp * error) + (self.ki * self.integral)

        # Saturacja wyjścia: dron nie może lecieć w bok szybciej niż założone max_vy
        output = max(min(output, self.max_vy), -self.max_vy)

        # Odwracamy znak dla prędkości Y.
        # Dodatni uchyb = za blisko lewej ściany = musimy odlecieć w prawo (-Y)
        vy_command = -output 
        
        return vy_command