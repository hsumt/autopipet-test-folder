from machine import Pin, PWM
from time import sleep_ms

SERVO_PIN = 13  # 10 = plunger, 13 = ejector

Pin(8, Pin.OUT, value=1)

servo = PWM(Pin(SERVO_PIN), freq=50, duty_ns=1500000)

try:
    for pulse in (1500, 1400, 1500, 1600, 1500):
        print("Pulse width:", pulse)
        servo.duty_ns(pulse * 1000)
        sleep_ms(2000)
finally:
    servo.deinit()