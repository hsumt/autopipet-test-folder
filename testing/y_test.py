from machine import Pin, UART
from time import sleep_ms, sleep_us

print("Starting Y-axis test")

en = Pin(8, Pin.OUT, value=1)
step = Pin(11, Pin.OUT, value=0)
direction = Pin(12, Pin.OUT, value=0)
limit = Pin(19, Pin.IN, Pin.PULL_UP)

uart = UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1))
ADDR = 2

def crc(data):
    c = 0
    for b in data:
        for _ in range(8):
            c = ((c << 1) ^ (7 if ((c >> 7) ^ b) & 1 else 0)) & 255
            b >>= 1
    return c

def read(reg):
    packet = bytes([5, ADDR, reg])
    uart.read()
    uart.write(packet + bytes([crc(packet)]))
    sleep_ms(20)

    response = uart.read() or b""
    r = response[-8:]

    assert len(r) == 8, "Missing UART response"
    assert r[:3] == bytes([5, 255, reg]), "Bad UART header"
    assert crc(r[:-1]) == r[-1], "CRC error"

    return int.from_bytes(r[3:7], "big")

def write(reg, value):
    packet = bytes([5, ADDR, reg | 128])
    packet += value.to_bytes(4, "big")

    uart.read()
    uart.write(packet + bytes([crc(packet)]))
    sleep_ms(20)
    uart.read()

try:
    ioin = read(0x06)
    print("IOIN:", hex(ioin))
    assert ioin >> 24 == 0x21, "Wrong driver version"
    assert ioin & 1, "Driver is not disabled"

    print("UART working")
    print("Endstop:", limit.value())

    assert limit.value() == 1, "Y endstop pressed"

    # Check physical STEP signal at driver
    step.on()
    assert read(0x06) & (1 << 7), "STEP signal not reaching driver"
    step.off()
    assert not read(0x06) & (1 << 7), "STEP stuck high"

    print("STEP signal working")

    # Configure current and microstepping
    count = read(0x02)

    gconf = (read(0x00) & ~0x203) | 0xC4
    chop = (read(0x6C) & ~(15 << 24))
    chop |= (4 << 24) | (1 << 17)

    if chop & 15 == 0:
        chop |= 3

    write(0x00, gconf)
    write(0x6C, chop)
    write(0x10, (6 << 16) | (25 << 8) | 12)

    assert (read(0x02) - count) % 256 == 3, "Configuration failed"
    assert read(0x00) == gconf
    assert read(0x6C) == chop

    print("Current and microstepping configured")

    # Enable driver
    en.off()
    sleep_ms(200)

    assert not read(0x06) & 1, "EN signal not reaching driver"

    print("Motor enabled")
    status = read(0x6F)
    print("Driver status:", hex(status))

    assert not status & 0x3F, "Driver fault"

    before = read(0x6A)
    print("Microstep counter before:", before)

    direction.value(1)

    print("Moving Y")

    for i in range(800):
        if limit.value() == 0:
            print("Endstop triggered")
            break

        step.on()
        sleep_us(10)
        step.off()
        sleep_us(2500)

    print("Microstep counter after:", read(0x6A))
    print("Final driver status:", hex(read(0x6F)))

finally:
    step.off()
    en.on()
    print("Motor disabled")

