from machine import UART, Pin
from time import sleep_ms
import config

def crc8(data):
    crc = 0
    for byte in data:
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if ((crc >> 7) ^ (byte & 1)) else 0)) & 0xff
            byte >>= 1
    return crc

def packet(data):
    return bytes(data) + bytes([crc8(data)])

class Drivers:
    def __init__(self):
        self.uart = UART(config.UART_PER, baudrate=config.UART_BAUD,
                         tx=Pin(config.UART_TX), rx=Pin(config.UART_RX),
                         timeout=0, timeout_char=1)

    def read(self, addr, reg):
        request = packet([5, addr, reg])
        for _ in range(3):
            self.uart.read()
            self.uart.write(request)
            sleep_ms(15)
            data = self.uart.read() or b""
            for i in range(len(data) - 7):
                frame = data[i:i+8]
                if (frame[0] == 5 and frame[1] == 255 and
                    frame[2] == reg and crc8(frame[:-1]) == frame[-1]):
                    return int.from_bytes(frame[3:7], "big")
        raise RuntimeError("UART read failed: driver %d register %02x" % (addr, reg))

    def write(self, addr, reg, value):
        self.uart.read()
        self.uart.write(packet(bytes([5, addr, reg | 0x80]) +
                               value.to_bytes(4, "big")))
        sleep_ms(10)
        self.uart.read()

    def configure(self, addr):
        if self.read(addr, 0x06) >> 24 != 0x21:
            raise RuntimeError("Unexpected driver version")
        before = self.read(addr, 0x02) & 255
        gconf = (self.read(addr, 0x00) & ~0x203) | 0xc4
        chop = (self.read(addr, 0x6c) & ~(15 << 24)) | (4 << 24) | (1 << 17)
        if chop & 15 == 0:
            chop |= 3
        self.write(addr, 0x00, gconf)
        self.write(addr, 0x6c, chop)
        self.write(addr, 0x10, (6 << 16) | (25 << 8) | 12)
        if ((self.read(addr, 0x02) - before) & 255) != 3:
            raise RuntimeError("Driver write count failed")
        if self.read(addr, 0x00) != gconf or self.read(addr, 0x6c) != chop:
            raise RuntimeError("Driver readback failed")
