"""APCI 3.0. Explicit session startup, guarded home, dry-validated protocols."""
import sys,select,json
from time import ticks_ms,ticks_diff,sleep_ms
import config
from tmc2209 import Drivers
from motion import Motion,PROFILES,HOME_CHUNK
from actuators import Actuators

def grid_plan(dest,rows,cols,col_axis,col_step,row_step):
    if not (1<=rows<=8 and 1<=cols<=12 and rows*cols<=96):
        raise ValueError("Grid must fit 8 rows x 12 columns")
    if col_axis not in ("X","Y"):
        raise ValueError("Column axis must be X or Y")
    if not (1<=abs(col_step)<=30 and 1<=abs(row_step)<=30):
        raise ValueError("Signed spacing must be 1–30 mm")
    x,y,z=dest
    points=[]
    for r in range(rows):
        for c in (range(cols) if r%2==0 else range(cols-1,-1,-1)):
            dx,dy=(c*col_step,r*row_step) if col_axis=="X" else (r*row_step,c*col_step)
            points.append((chr(65+r)+str(c+1),(x+dx,y+dy,z)))
    return points

def vector_grid(dest,rows,cols,cx,cy,rx,ry):
    if not (1<=rows<=8 and 1<=cols<=12):
        raise ValueError("Grid must fit 8 rows x 12 columns")
    c2=cx*cx+cy*cy
    r2=rx*rx+ry*ry
    if not (1<=c2<=900 and 1<=r2<=900 and (cx*ry-cy*rx)**2>=0.49*c2*r2):
        raise ValueError("Measured row/column vectors invalid or too close to collinear")
    x,y,z=dest
    points=[]
    for r in range(rows):
        for c in (range(cols) if r%2==0 else range(cols-1,-1,-1)):
            points.append((chr(65+r)+str(c+1),(x+c*cx+r*rx,y+c*cy+r*ry,z)))
    return points

def selected_grid(dest,cx,cy,rx,ry,mask):
    # A fixed-size binary bitmap means even 96 selected wells fit in one
    # bounded serial command. Index rows A-H, columns 1-12; execute serpentine.
    if len(mask)!=96 or any(bit not in "01" for bit in mask) or "1" not in mask:
        raise ValueError("Select 1-96 wells using a 96-bit plate mask")
    return [(label,xyz) for label,xyz in vector_grid(dest,8,12,cx,cy,rx,ry)
            if mask[(ord(label[0])-65)*12+int(label[1:])-1]=="1"]

def batch_stops(values):
    if not values:
        return ()
    if not 2<=len(values)<=4 or any(not isinstance(v,int) or not 10<=v<=100 for v in values):
        raise ValueError("Batch needs 2-4 cumulative stops in 10-100%; zero stops means single dispense")
    if any(values[i]<=values[i-1] for i in range(1,len(values))):
        raise ValueError("Batch stops must strictly increase")
    return tuple(values)

class Stop(RuntimeError):
    pass

class Controller:
    def __init__(self):
        self.poll=select.poll()
        self.poll.register(sys.stdin,select.POLLIN)
        self.line=""
        self.last_ping=ticks_ms()
        self.last_status=ticks_ms()
        self.motion=Motion(self.check)
        self.servos=Actuators(self.check)
        self.drivers=Drivers()
        self.ready=False
        self.fault=None
        self.test={k:0 for k in "XYZ"} # 0/1/2 = need press / need release / verified
        self.test_enabled=False
        self.dry_key=None
        self.batch=()
        self.progress=""
        self.eject_allowed=False
        self.in_command=False
        self.started_motion=False

    def receive(self,busy=False):
        for _ in range(160):
            if not self.poll.poll(0):
                break
            ch=sys.stdin.read(1)
            if not ch:
                break
            if ch=="!":
                self.line=""
                raise Stop("Operator STOP")
            if ch in "\r\n":
                line,self.line=self.line.strip(),""
                if not line:
                    continue
                if line=="PING":
                    self.last_ping=ticks_ms()
                elif busy:
                    print("NOTICE Ignored command during active motion")
                else:
                    return line
            elif len(self.line)<350:
                self.line+=ch
            else:
                self.line=""
                raise Stop("Serial input overflow")
        return None

    def check_timeout(self):
        if (self.motion.armed or self.servos.pwm) and self.fault is None and ticks_diff(ticks_ms(),self.last_ping)>5000:
            raise Stop("USB heartbeat lost")

    def check(self):
        if self.in_command:
            self.started_motion=True
        self.receive(True)
        self.check_timeout()

    def update_test(self):
        if not self.test_enabled or self.motion.armed:
            return
        for k,a in self.motion.axes.items():
            # Require a stable observed press and release; motor outputs disabled.
            if self.test[k]==0 and a.pressed():
                sleep_ms(8)
                if a.pressed():
                    self.test[k]=1
            elif self.test[k]==1 and not a.pressed():
                sleep_ms(8)
                if not a.pressed():
                    self.test[k]=2

    def status(self):
        m=self.motion
        print("STATUS "+json.dumps({
            "armed":m.armed,"fault":self.fault,"ready":self.ready,"selective_wells":True,
            "servos":list(self.servos.pwm.keys()),"eject_allowed":self.eject_allowed,
            "plunger_stroke":self.servos.stroke_percent,"batch_stops":list(self.batch),
            "safe_z":m.safe_z,"safe_confirmed":m.safe_confirmed,
            "profile":m.profile,"progress":self.progress,"zones":len(m.zones),"zone_data":m.zones,
            "dry_ok":self.dry_key is not None,"testing":self.test_enabled,
            "axes":{k:{"mm":a.mm(),"limit":a.pressed(),"configured":a.calibrated(),
                       "test":self.test[k],"searched":a.searched/a.spm() if a.calibrated() else 0}
                    for k,a in m.axes.items()}
        }))

    def latch_fault(self,message):
        # Stop ALL STEP outputs. Keep an already-enabled Z under HOLD torque
        # instead of deliberately releasing the axis during a software abort.
        # This does NOT protect against power loss or insufficient hold torque.
        self.motion.invalidate()
        self.servos.stop()
        self.fault=str(message)
        self.dry_key=None
        self.batch=()
        self.progress=""
        self.test_enabled=False
        self.eject_allowed=False
        self.motion.profile="GENTLE"
        print("FAULT "+self.fault+"; motion stopped. Motor hold may remain ON. Support Z before disarm.")
        self.status()

    def power_off(self):
        self.servos.stop()
        self.motion.disarm()
        self.eject_allowed=False
        self.test={k:0 for k in "XYZ"}
        self.test_enabled=False
        self.dry_key=None
        self.batch=()
        self.progress=""
        self.fault=None
        self.motion.profile="GENTLE"

    def validate_protocol(self,source,points):
        self.motion.require_arm()
        self.motion.validate_goto(source)
        for _,xyz in points:
            self.motion.validate_goto(xyz)

    def protocol_key(self,source,points):
        # Exact same geometry and clearance must be dry-tested in this session.
        return (source,tuple(points),self.motion.safe_z,self.motion.profile,self.motion.zones,self.batch)

    def protocol(self,source,points,dry):
        m,s=self.motion,self.servos
        self.validate_protocol(source,points)
        key=self.protocol_key(source,points)
        # Empty batch preserves original one-aspiration-per-well procedure.
        stops=self.batch or (s.stroke_percent,)
        group_size=len(stops)
        if dry:
            self.dry_key=None
            self.progress="Dry protocol"
            self.status()
        else:
            if key!=self.dry_key:
                raise ValueError("Dry-run this exact source, well pattern, batch, speed and clearance first")
            s.ready("PLUNGE")
            s.require_plunger_rest()
            # A wet run consumes its dry validation even on intermediate failure.
            self.dry_key=None
        total=len(points)
        for base in range(0,total,group_size):
            self.check()
            group=points[base:base+group_size]
            # A partial final group aspirates only to its last cumulative stop.
            # No sensor feedback; dispensing volume depends on measured calibration.
            if dry:
                m.goto(source)
            else:
                m.approach(source)
                s.plunger_position(stops[len(group)-1])
                m.move("Z",source[2])
                s.plunger_position(0)
                s.wait(1200)
            for j,(label,xyz) in enumerate(group):
                self.check()
                self.progress="%s %d/%d: %s, load %d/%d"%("Dry" if dry else "Filling",base+j+1,total,label,base//group_size+1,(total+group_size-1)//group_size)
                self.status()
                print("NOTICE "+self.progress)
                m.goto(xyz)
                if not dry:
                    # Progressive depression; NEVER release between destinations.
                    s.plunger_position(stops[j])
                    s.wait(500)
                m.retract_here()
            if not dry:
                # Only release above the final well of this load.
                s.plunger_position(0)
        if dry:
            # Check final-to-source route and begin wet at the verified position.
            m.approach(source)
            self.dry_key=key
        self.progress="Dry run complete; above source" if dry else "Transfer complete"

    def sensors(self):
        # Read-only diagnostics. No inference of liquid volume or tip presence.
        if self.motion.armed:
            raise ValueError("Disarm with Z supported before sensor diagnostics")
        from machine import I2C,Pin,ADC
        result={}
        try:
            bus=I2C(0,sda=Pin(4),scl=Pin(5),freq=100000)
            result["i2c_addresses"]=[hex(a) for a in bus.scan()]
        except Exception as e:
            result["i2c_error"]=str(e)
        try:
            result["pressure_adc_raw"]=ADC(Pin(26)).read_u16()
        except Exception as e:
            result["pressure_error"]=str(e)
        try:
            result["ir_raw"]=Pin(15,Pin.IN,Pin.PULL_UP).value()
        except Exception as e:
            result["ir_error"]=str(e)
        print("SENSORS "+json.dumps(result))

    def execute(self,line):
        a=line.split()
        if not a:
            return
        cmd=a[0].upper()
        m,s=self.motion,self.servos
        if self.fault is not None and cmd not in ("STATUS","DISARM"):
            raise ValueError("Latched fault: support Z, disarm, inspect hardware, retest switches")
        if cmd=="STATUS" and len(a)==1:
            pass
        elif cmd=="CONFIGALL" and len(a)==13:
            settings={}
            for i,k in enumerate("XYZ"):
                p=1+4*i
                settings[k]=(float(a[p]),float(a[p+1]),int(a[p+2]),float(a[p+3]))
            m.configure_all(settings)
            self.dry_key=None
        elif cmd=="TESTRESET" and len(a)==1:
            if m.armed or s.pwm:
                raise ValueError("Disarm and support Z before switch tests")
            if any(x.pressed() for x in m.axes.values()):
                raise ValueError("All switches must begin released")
            self.test={k:0 for k in "XYZ"}
            self.test_enabled=True
        elif cmd=="ARM" and len(a)==1:
            if not self.ready or not all(n==2 for n in self.test.values()):
                raise ValueError("Complete three press/release switch tests first")
            self.last_ping=ticks_ms()
            m.arm()
            self.test_enabled=False
        elif cmd=="DISARM" and len(a)==1:
            self.power_off()
        elif cmd=="HOME" and len(a)==3:
            self.dry_key=None
            self.progress="Homing "+a[1]
            self.status()
            found=m.home_step(a[1],float(a[2]))
            self.progress=a[1]+" homed" if found else a[1]+" approach finished; inspect clearance before continuing"
            print("NOTICE "+self.progress)
        elif cmd=="RECOVER" and len(a)==3:
            self.dry_key=None
            m.recovery_jog(a[1],float(a[2]))
        elif cmd=="MOVE" and len(a)==3:
            self.dry_key=None
            m.move(a[1],float(a[2]))
        elif cmd=="JOG" and len(a)==3:
            self.dry_key=None
            m.jog(a[1],float(a[2]))
        elif cmd=="SAFEZ" and len(a)==2:
            m.set_safe(float(a[1]))
            self.dry_key=None
        elif cmd=="ZONES" and len(a)>=2:
            n=int(a[1])
            if n not in (0,1,2) or len(a)!=2+5*n:
                raise ValueError("Provide zero, one, or two five-value zones")
            m.set_zones([tuple(map(float,a[2+5*i:7+5*i])) for i in range(n)])
            self.dry_key=None
        elif cmd=="PARK" and len(a)==1:
            m.require_homed()
            if not m.safe_confirmed:raise ValueError("Confirm safe Z before parking")
            self.dry_key=None
            m.move("Z",m.safe_z)
            m.move_xy(0,0)
            m.move("Z",0)
            self.progress="Parked near home; physically support Z before disarming"
        elif cmd=="RAISE" and len(a)==1:
            self.dry_key=None
            m.move("Z",m.safe_z)
        elif cmd=="ABOVEXY" and len(a)==3:
            m.require_homed()
            if not m.safe_confirmed:
                raise ValueError("Confirm global safe Z first")
            x,y=float(a[1]),float(a[2])
            m.target("X",x);m.target("Y",y)
            self.dry_key=None
            m.move("Z",m.safe_z)
            m.move_xy(x,y)
        elif cmd=="PROFILE" and len(a)==2 and a[1] in PROFILES:
            if m.armed:
                m.require_homed()
            m.profile=a[1]
            self.dry_key=None
        elif cmd=="GOTO" and len(a)==4:
            self.dry_key=None
            m.goto(tuple(map(float,a[1:])))
        elif cmd=="BATCH" and 2<=len(a)<=6:
            m.require_arm()
            m.require_homed()
            n=int(a[1])
            if n!=len(a)-2:
                raise ValueError("BATCH count does not match cumulative stops")
            new_batch=batch_stops(tuple(map(int,a[2:])))
            s.require_plunger_rest()
            if new_batch!=self.batch:
                self.batch=new_batch
                self.dry_key=None
        elif cmd=="SETSTROKE" and len(a)==2:
            # No motion, no changed XYZ geometry; retain the geometry dry key.
            m.require_arm()
            m.require_homed()
            s.set_stroke(int(a[1]))
        elif cmd=="INITPLUNGER" and len(a)==1:
            m.require_arm()
            m.require_homed()
            s.init("PLUNGE")
        elif cmd=="ENABLEEJECT" and len(a)==1:
            m.require_arm()
            m.require_homed()
            self.eject_allowed=True
        elif cmd=="INITEJECT" and len(a)==1:
            m.require_arm()
            m.require_homed()
            if not self.eject_allowed:
                raise ValueError("Ejector disabled until physically repaired and verified")
            s.init("EJECT")
        elif cmd=="PLUNGER" and len(a)==2 and a[1] in ("PRESS","REST"):
            m.require_arm()
            s.set("PLUNGE",a[1]=="PRESS")
        elif cmd=="EJECT" and len(a)==1:
            m.require_arm()
            if not self.eject_allowed:
                raise ValueError("Ejector disabled")
            s.eject()
        elif cmd in ("DRY","TRANSFER") and len(a)==7:
            source=tuple(map(float,a[1:4]))
            dest=tuple(map(float,a[4:7]))
            self.protocol(source,[("Destination",dest)],cmd=="DRY")
        elif cmd in ("GRIDDRY","GRIDFILL") and len(a)==12:
            source=tuple(map(float,a[1:4]))
            dest=tuple(map(float,a[4:7]))
            points=grid_plan(dest,int(a[7]),int(a[8]),a[9],float(a[10]),float(a[11]))
            self.protocol(source,points,cmd=="GRIDDRY")
        elif cmd in ("GRIDVDRY","GRIDVFILL") and len(a)==13:
            source=tuple(map(float,a[1:4]));dest=tuple(map(float,a[4:7]))
            points=vector_grid(dest,int(a[7]),int(a[8]),*map(float,a[9:13]))
            self.protocol(source,points,cmd=="GRIDVDRY")
        elif cmd in ("MASKDRY","MASKFILL") and len(a)==12:
            source=tuple(map(float,a[1:4]));dest=tuple(map(float,a[4:7]))
            v=tuple(map(float,a[7:11]))
            points=selected_grid(dest,v[0],v[1],v[2],v[3],a[11])
            self.protocol(source,points,cmd=="MASKDRY")
        elif cmd=="SENSORS" and len(a)==1:
            self.sensors()
        else:
            raise ValueError("Unknown command or arguments")
        self.status()
        print("OK "+cmd)

    def run(self):
        try:
            for k,a in config.AXES.items():
                self.drivers.configure(a["uart_address"])
                print("NOTICE Driver "+k+" verified")
            self.ready=True
            print("READY APCI3")
            self.status()
            while True:
                try:
                    self.check_timeout()
                    self.update_test()
                    line=self.receive()
                    if line:
                        self.in_command=True
                        self.started_motion=False
                        try:
                            self.execute(line)
                        except (ValueError,KeyError,IndexError) as e:
                            if self.started_motion:
                                self.latch_fault(e)
                            else:
                                print("ERR "+str(e))
                                self.status()
                        finally:
                            self.in_command=False
                    if ticks_diff(ticks_ms(),self.last_status)>=250:
                        self.status()
                        self.last_status=ticks_ms()
                except Exception as e:
                    self.latch_fault(e)
                sleep_ms(10)
        finally:
            # A reset/REPL interrupt necessarily loses software control.
            # The physical Z support is required.
            self.power_off()

def run():
    Controller().run()
