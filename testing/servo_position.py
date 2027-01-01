from machine import Pin, PWM
from time import sleep_ms

SERVO_PIN = 10
PULSE = 300

Pin(8, Pin.OUT, value=1)

assert 300 <= PULSE <= 3000

servo = PWM(Pin(SERVO_PIN), freq=50, duty_ns=PULSE * 1000)
sleep_ms(2000)
servo.deinit()

print("Positioned at", PULSE, "us")