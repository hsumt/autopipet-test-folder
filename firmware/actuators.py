"""Independent servo initialization. Ejector off unless explicitly enabled."""
from machine import Pin, PWM
from time import sleep_ms
import config

class Actuators:
    def __init__(self,check):
        self.check=check
        self.pwm={}
        self.us={}
        self.stroke_percent=50  # conservative starting point; not a volume calibration
        # Explicitly drive inactive GPIOs low; no boot-time servo pulses.
        for s in config.SERVO.values():
            Pin(s["pin"],Pin.OUT,value=0)

    def wait(self,ms):
        for _ in range((ms+19)//20):
            self.check()
            sleep_ms(20)

    def init(self,name):
        if name not in config.SERVO:
            raise ValueError("Unknown servo")
        if name in self.pwm:
            raise ValueError("Servo already initialized")
        self.check()
        s=config.SERVO[name]
        p=PWM(Pin(s["pin"]))
        self.pwm[name]=p
        p.freq(config.SERVO_FREQ)
        p.duty_ns(s["rest_us"]*1000)
        self.us[name]=s["rest_us"]
        self.wait(500)

    def ready(self,name="PLUNGE"):
        if name not in self.pwm:
            raise ValueError("Initialize "+name+" first")

    def set_stroke(self,percent):
        if not isinstance(percent,int) or not 10<=percent<=100:
            raise ValueError("Plunger stroke must be an integer from 10 to 100 percent")
        if "PLUNGE" in self.pwm and self.us.get("PLUNGE")!=config.SERVO["PLUNGE"]["rest_us"]:
            raise ValueError("Release plunger before changing its stroke")
        self.stroke_percent=percent

    def move_us(self,name,dest):
        self.ready(name)
        s=config.SERVO[name]
        if not min(s["rest_us"],s["press_us"])<=dest<=max(s["rest_us"],s["press_us"]):
            raise ValueError("Servo target outside calibrated endpoints")
        current=self.us[name]
        while current!=dest:
            self.check()
            current+=max(-70,min(70,dest-current))
            self.pwm[name].duty_ns(current*1000)
            self.us[name]=current
            self.wait(20)
        self.wait(300)

    def plunger_position(self,percent):
        # Absolute cumulative PWM position, not a volume measurement.
        if not isinstance(percent,int) or not 0<=percent<=100:
            raise ValueError("Plunger position must be 0-100 percent")
        rest,full=config.SERVO["PLUNGE"]["rest_us"],config.SERVO["PLUNGE"]["press_us"]
        dest=rest+int(round((full-rest)*percent/100))
        dest=min(max(rest,full),max(min(rest,full),dest))
        self.move_us("PLUNGE",dest)

    def require_plunger_rest(self):
        if "PLUNGE" in self.pwm and self.us.get("PLUNGE")!=config.SERVO["PLUNGE"]["rest_us"]:
            raise ValueError("Release plunger before starting or changing batch mode")

    def set(self,name,press):
        if name=="PLUNGE":
            self.plunger_position(self.stroke_percent if press else 0)
        else:
            s=config.SERVO[name]
            self.move_us(name,s["press_us"] if press else s["rest_us"])

    def eject(self):
        self.ready("EJECT")
        self.set("EJECT",True)
        self.set("EJECT",False)

    def stop(self):
        for p in self.pwm.values():
            p.deinit()
        for s in config.SERVO.values():
            Pin(s["pin"],Pin.OUT,value=0)
        self.pwm={}
        self.us={}
