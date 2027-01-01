from machine import Pin, PWM
from time import sleep_ms

REST = 1750
PRESS = 300

Pin(8, Pin.OUT, value=1)
servo = PWM(Pin(10), freq=50, duty_ns=REST * 1000)

def move(start, end):
    for i in range(1, 31):
        pulse = start + (end - start) * i // 30
        servo.duty_ns(pulse * 1000)
        sleep_ms(40)

try:
    print("Depressing plunger")
    move(REST, PRESS)

    print("Immerse tip in water NOW")
    sleep_ms(5000)

    print("Aspirating")
    move(PRESS, REST)
    sleep_ms(2000)

    print("Move empty container underneath NOW")
    sleep_ms(8000)

    print("Dispensing")
    move(REST, PRESS)
    sleep_ms(1000)

    print("Remove collection container")
    sleep_ms(3000)

finally:
    servo.duty_ns(REST * 1000)
    sleep_ms(1000)
    servo.deinit()