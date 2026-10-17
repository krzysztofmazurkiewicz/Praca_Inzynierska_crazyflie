# config.py

# Ustawienia GUI
WINDOW_TITLE = "Stacja Bazowa Off-board - Crazyflie"
WINDOW_WIDTH = 1000
WINDOW_HEIGHT = 700
GUI_REFRESH_RATE_MS = 50 

# Ustawienia Drona (Zmień adres, jeśli Twoje radio ma inny!)
URI = 'radio://0/80/2M' 

# Częstotliwość pętli sterowania wysyłanej do drona
CONTROL_LOOP_RATE_MS = 100 

# Domyślne nastawy regulatora
DEFAULT_KP = 0.5
DEFAULT_KI = 0.01
DEFAULT_SETPOINT_DISTANCE = 0.5 # m
DEFAULT_HEIGHT = 0.4 # m (wysokość przelotowa)