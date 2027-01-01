ENABLE_PIN = 8
ENABLE_ACTIVE = 0
ENDSTOP_ACTIVE = 0
UART_PER = 0
UART_TX = 0
UART_RX = 1
UART_BAUD = 115200
MTR_STEPS = 200
MIC_STEPS = 16
AXES = {
    "X": {"step_pin": 6, "dir_pin": 7, "limit_pin": 20, "uart_address": 1},
    "Y": {"step_pin": 11, "dir_pin": 12, "limit_pin": 19, "uart_address": 2},
    "Z": {"step_pin": 2, "dir_pin": 3, "limit_pin": 21, "uart_address": 0},
}
SERVO = {
    "PLUNGE": {"pin": 10, "rest_us": 1750, "press_us": 300},
    "EJECT": {"pin": 13, "rest_us": 1700, "press_us": 2500},
}
SERVO_FREQ = 50
