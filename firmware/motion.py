"""Open-loop motion, guarded homing and coordinated XY. Coordinates are mm."""
from machine import Pin
from time import sleep_us, sleep_ms
from math import sqrt
import config
from planner import normalize_zones,local_clear,choose_route,contains,EPS

PROFILES = {"GENTLE": (5,4,3), "NORMAL": (8,6,5), "DEMO": (15,10,8), "FAST": (15,12,10)}
HOME_CHUNK = {"X":25,"Y":25,"Z":8}
HOME_BACKOFF = {"X":3,"Y":6,"Z":3}
HOME_REPEAT = {"X":2,"Y":6,"Z":2}
HOME_CLEARANCE = {"X":0.5,"Y":0.5,"Z":2.0}

class Axis:
    def __init__(self,name,s):
        self.name=name
        self.step=Pin(s["step_pin"],Pin.OUT,value=0)
        self.direction=Pin(s["dir_pin"],Pin.OUT,value=0)
        self.limit=Pin(s["limit_pin"],Pin.IN,Pin.PULL_UP)
        self.lead=self.travel=self.home_dir=self.search=None
        self.position=None
        self.searched=0

    def pressed(self):
        return self.limit.value()==config.ENDSTOP_ACTIVE

    def calibrated(self):
        return self.lead is not None

    def spm(self):
        return config.MTR_STEPS*config.MIC_STEPS/self.lead

    def mm(self):
        return None if self.position is None else self.position/self.spm()

    def configure(self,lead,travel,direction,search):
        self.lead,self.travel,self.home_dir,self.search=lead,travel,direction,search
        self.position=None
        self.searched=0

class Motion:
    def __init__(self,check):
        self.en=Pin(config.ENABLE_PIN,Pin.OUT,value=1)
        self.axes={k:Axis(k,v) for k,v in config.AXES.items()}
        self.check=check
        self.armed=False
        self.safe_z=0.0
        self.safe_confirmed=False
        self.profile="GENTLE"
        self.zones=()

    def configure_all(self,settings):
        if self.armed:
            raise ValueError("Disarm with Z supported before changing geometry")
        for k in "XYZ":
            lead,travel,direction,search=settings[k]
            if not (0.5<=lead<=16 and 1<=travel<=300 and direction in (0,1) and 1<=search<=300):
                raise ValueError("Invalid "+k+" calibration")
        for k in "XYZ":
            self.axes[k].configure(*settings[k])
        self.safe_z=0.0
        self.safe_confirmed=False
        self.zones=()

    def invalidate(self):
        for a in self.axes.values():
            a.position=None
            a.searched=0
            a.step.value(0)
        self.safe_z=0.0
        self.safe_confirmed=False
        self.zones=()

    def arm(self):
        if not all(a.calibrated() for a in self.axes.values()):
            raise ValueError("Configure all axes first")
        if any(a.pressed() for a in self.axes.values()):
            raise ValueError("Release all switches before enabling motors")
        self.en.value(0)
        self.armed=True

    def disarm(self):
        self.en.value(1)
        self.armed=False
        self.invalidate()

    def require_arm(self):
        if not self.armed:
            raise ValueError("Arm first with Z supported")

    def require_homed(self):
        if any(a.position is None for a in self.axes.values()):
            raise ValueError("Home Z, X and Y first")

    def require_z_clear(self):
        z=self.axes["Z"]
        if z.position is None or z.position>int(self.safe_z*z.spm()+0.5):
            raise ValueError("Raise homed Z to the verified clearance height first")

    def switch_stable(self,a,expected):
        # No movement during debounce. Treat a briefly asserted contact as
        # suspicious rather than blindly continuing toward a collision.
        for _ in range(3):
            self.check()
            if a.pressed()!=expected:
                raise RuntimeError(a.name+" unstable endstop; inspect switch/wiring")
            sleep_ms(2)

    def check_other_switches(self,a):
        # A stationary axis can also be struck by a racking/colliding gantry.
        for other in self.axes.values():
            if other is not a and other.pressed():
                raise RuntimeError(other.name+" unexpected endstop")

    def pulses(self,a,direction,count,rate=400,until=None,track=False,accel=3500):
        self.require_arm()
        a.direction.value(direction)
        sleep_us(20)
        done=0
        for i in range(count):
            if i%8==0:
                self.check()
            self.check_other_switches(a)
            active=a.pressed()
            if until is not None:
                if active==until:
                    self.switch_stable(a,until)
                    return done,True
            elif active:
                raise RuntimeError(a.name+" unexpected endstop")
            speed=min(rate,sqrt(160000+2*accel*min(i,count-1-i)))
            a.step.value(1)
            sleep_us(8)
            a.step.value(0)
            if track:
                a.position+=1 if direction!=a.home_dir else -1
            done+=1
            sleep_us(max(15,int(1000000/speed)-8))
        if until is not None and a.pressed()==until:
            self.switch_stable(a,until)
            return done,True
        return done,False

    def home_step(self,name,mm):
        """One explicitly bounded approach. Never auto-continue if not found."""
        self.require_arm()
        if name not in self.axes:
            raise ValueError("Unknown axis")
        a=self.axes[name]
        if a.position is not None:
            raise ValueError(name+" already homed; disarm/retest to rehome")
        if not 0<mm<=HOME_CHUNK[name]:
            raise ValueError("Home chunk exceeds "+str(HOME_CHUNK[name])+" mm")
        if name!="Z":
            if self.axes["Z"].position!=0:
                raise ValueError("Home Z at its backed-off zero before XY homing")
        toward,away=a.home_dir,1-a.home_dir
        backoff=max(1,int(HOME_BACKOFF[name]*a.spm()))
        clearance=max(1,int(HOME_CLEARANCE[name]*a.spm()))
        remaining=int(a.search*a.spm())-a.searched
        if not a.pressed():
            count=min(remaining,int(mm*a.spm()))
            if count<=0:
                raise RuntimeError(name+" cumulative home search exhausted")
            seek_rate=max(100,int(a.spm()*(1 if name=="Z" else 2)))
            moved,found=self.pulses(a,toward,count,min(1000,seek_rate),until=True)
            a.searched+=moved
            if not found:
                if a.searched>=int(a.search*a.spm()):
                    raise RuntimeError(name+" cumulative home search exhausted")
                return False
        else:
            self.switch_stable(a,True)
        # A real, stable first switch hit is mandatory.
        if not self.pulses(a,away,backoff,350,until=False)[1]:
            raise RuntimeError(name+" switch did not release")
        self.pulses(a,away,max(1,int(0.5*a.spm())),350)
        if not self.pulses(a,toward,int(HOME_REPEAT[name]*a.spm()),300,until=True)[1]:
            raise RuntimeError(name+" repeat home not found")
        if not self.pulses(a,away,backoff,350,until=False)[1]:
            raise RuntimeError(name+" final switch release failed")
        self.pulses(a,away,clearance,350)
        a.position=0
        a.searched=0
        if name=="Z":
            self.safe_z=0.0
            self.safe_confirmed=False
        return True

    def recovery_jog(self,name,mm):
        """Small unhomed movement away from home only; physical operator verification required."""
        self.require_arm()
        a=self.axes[name]
        if a.position is not None:
            raise ValueError("Use ordinary jog after homing")
        if not 0<mm<=2:
            raise ValueError("Recovery jog limited to 2 mm away from home")
        if name!="Z" and self.axes["Z"].position!=0:
            raise ValueError("Home Z before XY recovery")
        if a.pressed():
            self.pulses(a,1-a.home_dir,max(1,int(mm*a.spm())),300,until=False)
        else:
            self.pulses(a,1-a.home_dir,max(1,int(mm*a.spm())),300)
        # Keep the cumulative seek budget until a successful home or new session.

    def target(self,name,mm):
        a=self.axes[name]
        if a.position is None:
            raise ValueError(name+" not homed")
        if not 0<=mm<=a.travel:
            raise ValueError(name+" target outside configured travel")
        return min(int(a.travel*a.spm()),int(round(mm*a.spm())))

    def set_safe(self,mm):
        self.require_homed()
        self.target("Z",mm)
        self.safe_z=self.target("Z",mm)/self.axes["Z"].spm()
        self.safe_confirmed=True
        self.zones=()

    def set_zones(self,zones):
        self.require_homed()
        if not self.safe_confirmed:
            raise ValueError("Confirm global safe Z first")
        self.zones=normalize_zones(zones,self.axes["X"].travel,self.axes["Y"].travel,
                                  self.axes["Z"].travel,self.safe_z)

    def move(self,name,mm):
        self.require_arm()
        self.require_homed()
        a=self.axes[name]
        target=self.target(name,mm)
        if name!="Z":
            self.require_z_clear()
        diff=target-a.position
        if diff:
            nominal=PROFILES[self.profile]["XYZ".index(name)]
            rate=min(7000,max(100,int(a.spm()*nominal)))
            self.pulses(a,1-a.home_dir if diff>0 else a.home_dir,abs(diff),rate,
                        track=True,accel=8000 if self.profile=="DEMO" and name!="Z" else 3500)

    def jog(self,name,delta):
        self.require_homed()
        if not -10<=delta<=10 or delta==0:
            raise ValueError("Jog increment must be nonzero and within 10 mm")
        self.move(name,self.axes[name].mm()+delta)

    def interpolate(self,xyz,zone_index=-1):
        """Coordinated XYZ travel only inside a previously verified envelope."""
        self.require_arm()
        self.require_homed()
        current=tuple(self.axes[k].mm() for k in "XYZ")
        # Every planned horizontal segment must stay above the applicable Z
        # ceiling. Convex zone + straight interpolation ensures this.
        if zone_index==-1:
            ceiling=self.safe_z
        else:
            zone=self.zones[zone_index]
            ceiling=zone[4]
            if not (contains(zone,current[0],current[1]) and contains(zone,xyz[0],xyz[1])):
                # Coordinates quantize to microsteps: conservatively reject
                # rather than allow a path outside a verified region.
                tolerance=max(1/self.axes["X"].spm(),1/self.axes["Y"].spm())
                if not (zone[0]-tolerance<=current[0]<=zone[1]+tolerance and zone[2]-tolerance<=current[1]<=zone[3]+tolerance and contains(zone,xyz[0],xyz[1])):
                    raise RuntimeError("Planned segment left verified clearance zone")
        ztol=1/self.axes["Z"].spm()
        if current[2]>ceiling+ztol or xyz[2]>ceiling+EPS:
            raise RuntimeError("Trajectory exceeds verified clearance")
        axes=tuple(self.axes[k] for k in "XYZ")
        targets=tuple(self.target(k,v) for k,v in zip("XYZ",xyz))
        delta=[t-a.position for a,t in zip(axes,targets)]
        counts=[abs(d) for d in delta]
        total=max(counts)
        if not total:return
        for a,d in zip(axes,delta):
            if d:a.direction.value(1-a.home_dir if d>0 else a.home_dir)
        sleep_us(20)
        speeds=PROFILES[self.profile]
        caps=[axes[i].spm()*speeds[i]*total/counts[i] for i in range(3) if counts[i]]
        rate=min(7000,max(100,int(min(caps))))
        accel=8000 if self.profile=="DEMO" and counts[2]==0 else 3500
        errors=[0,0,0]
        for i in range(total):
            if i%8==0:self.check()
            for a in axes:
                if a.pressed():raise RuntimeError(a.name+" unexpected endstop during trajectory")
            active=[]
            for j in range(3):
                errors[j]+=counts[j]
                if errors[j]>=total:
                    errors[j]-=total
                    active.append(j)
            for j in active:axes[j].step.value(1)
            sleep_us(8)
            for j in active:
                axes[j].step.value(0)
                axes[j].position+=1 if delta[j]>0 else -1
            speed=min(rate,sqrt(160000+2*accel*min(i,total-1-i)))
            sleep_us(max(15,int(1000000/speed)-8))

    def move_xy(self,x_mm,y_mm):
        self.require_z_clear()
        self.interpolate((x_mm,y_mm,self.axes["Z"].mm()),-1)

    def retract_here(self):
        x,y,z=(self.axes[k].mm() for k in "XYZ")
        self.move("Z",min(z,local_clear(x,y,self.safe_z,self.zones)))

    def approach(self,xyz):
        self.validate_goto(xyz)
        start=tuple(self.axes[k].mm() for k in "XYZ")
        points,_,_=choose_route(start,xyz[:2],self.safe_z,self.zones,
                                tuple(self.axes[k].spm() for k in "XYZ"),
                                PROFILES[self.profile],self.profile=="DEMO")
        # Validate every waypoint before movement; zone checks also run in
        # interpolate() against the actual tracked start of each segment.
        for x,y,z,idx in points:
            for k,v in zip("XYZ",(x,y,z)):self.target(k,v)
            if idx==-2 and z>local_clear(x,y,self.safe_z,self.zones)+EPS:
                raise RuntimeError("Vertical clearance waypoint invalid")
        for x,y,z,idx in points:
            if idx==-2:
                self.move("Z",z)
            else:
                self.interpolate((x,y,z),idx)

    def validate_goto(self,xyz):
        self.require_homed()
        if not self.safe_confirmed:
            raise ValueError("Confirm safe Z before station travel")
        if len(xyz)!=3:
            raise ValueError("Expected XYZ")
        for k,v in zip("XYZ",xyz):
            self.target(k,v)
        self.target("Z",self.safe_z)
        if xyz[2]<self.safe_z-0.00001:
            raise ValueError("Station Z above configured safe Z")
        if self.zones and xyz[2]<local_clear(xyz[0],xyz[1],self.safe_z,self.zones)-0.00001:
            raise ValueError("Station depth above local clearance; lower zone clearance height")

    def goto(self,xyz):
        self.validate_goto(xyz)
        self.approach(xyz)
        self.move("Z",xyz[2])  # Critical: actual supplied version omitted this descent.
