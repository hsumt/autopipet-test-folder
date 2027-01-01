"""Desktop fake-hardware regression tests. Never a substitute for physical tests."""
import sys,types,time,select,contextlib,io
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"firmware"))
time.sleep_us=lambda n:None
time.sleep_ms=lambda n:None
time.ticks_ms=lambda:0
time.ticks_diff=lambda a,b:a-b

machine=types.ModuleType("machine")
class Pin:
    OUT=1; IN=0; PULL_UP=2
    pins={}; hooks={}
    def __init__(self,n,mode=None,pull=None,value=None):
        self.n=n;self.v=1 if value is None else value;Pin.pins[n]=self
    def value(self,v=None):
        if v is None:return self.v
        old=self.v;self.v=v
        if v and not old and self.n in self.hooks:self.hooks[self.n]()
class PWM:
    def __init__(self,pin):self.pin=pin;self.duty=None
    def freq(self,f):self.frequency=f
    def duty_ns(self,v):self.duty=v
    def deinit(self):self.duty=None
class Poll:
    def register(self,*args):pass
    def poll(self,*args):return []
select.poll=Poll
machine.Pin=Pin;machine.PWM=PWM;machine.UART=lambda *a,**k:None
sys.modules["machine"]=machine
from controller import Controller, grid_plan, vector_grid, Stop
from tmc2209 import packet
from planner import route,normalize_zones,contains,local_clear
from motion import Motion

def rejects(fn):
    try:fn()
    except (RuntimeError,ValueError,KeyError):return
    raise AssertionError("Expected rejection")

assert packet([5,1,6]).hex()=="050106d9"
assert packet([5,1,0x90,0,6,25,12]).hex()=="0501900006190ca0"
p=grid_plan((10,20,30),2,3,"X",9,-9)
assert p[-1]==("B1",(10,11,30))
assert len(grid_plan((0,0,0),8,12,"X",9,9))==96
assert vector_grid((30,30,50),2,2,7,6,-6,7)[-1]==("B1",(24,37,50))
rejects(lambda:vector_grid((0,0,0),2,2,9,0,9,0))

c=Controller()
c.ready=True
m=c.motion
phys={k:1000 for k in "XYZ"}
traces=[]
def install_hooks():
    for k,a in m.axes.items():
        def step(k=k,a=a):
            phys[k]+=1 if a.direction.value()!=a.home_dir else -1
            a.limit.v=0 if phys[k]<=0 else 1
            traces.append((k,phys[k],tuple(phys[x] for x in "XYZ")))
        Pin.hooks[a.step.n]=step
install_hooks()
def execute(cmd):
    with contextlib.redirect_stdout(io.StringIO()):c.execute(cmd)
execute("CONFIGALL 8 140 0 150 8 190 0 200 8 130 1 140")
rejects(lambda:execute("ARM"))
execute("TESTRESET")
for k,a in m.axes.items():
    a.limit.v=0;c.update_test()
    a.limit.v=1;c.update_test()
assert all(c.test[k]==2 for k in "XYZ")
execute("ARM")
rejects(lambda:m.home_step("X",2))
rejects(lambda:m.home_step("Z",9))
assert not m.home_step("Z",1) # first chunk cannot reach switch
assert m.axes["Z"].position is None and m.armed
assert m.home_step("Z",8)
assert m.axes["Z"].position==0
assert phys["Z"]>=800 # 2 mm backed off
assert m.home_step("X",5)
assert m.home_step("Y",5)
m.set_safe(10)
# Regression: original uploaded goto() did not descend.
m.goto((12,8,24))
assert [m.axes[k].mm() for k in "XYZ"]==[12,8,24]
rejects(lambda:m.move_xy(15,15)) # not at global safe Z
m.move("Z",10);m.move_xy(14,3)
assert [m.axes[k].mm() for k in "XYZ"]==[14,3,10]
# Confirm exact grid validation and wet prerequisite.
rejects(lambda:execute("GRIDFILL 12 8 24 20 20 32 1 2 X 9 9"))
execute("INITPLUNGER")
assert list(c.servos.pwm)==["PLUNGE"]
rejects(lambda:execute("INITEJECT"))
rejects(lambda:execute("EJECT"))
before=len(traces)
execute("GRIDDRY 12 8 24 20 20 32 1 2 X 9 9")
assert [m.axes[k].mm() for k in "XYZ"]==[12,8,10]
# Source depth and destination depth each physically reached.
base_z=801 # switch release + 2mm margin
assert any(t[0]=="Z" and t[1]==base_z+24*400 for t in traces[before:])
assert any(t[0]=="Z" and t[1]==base_z+32*400 for t in traces[before:])
assert c.dry_key is not None
rejects(lambda:execute("GRIDFILL 12 8 24 20 20 32 1 3 X 9 9"))
execute("GRIDFILL 12 8 24 20 20 32 1 2 X 9 9")
assert c.dry_key is None
assert [m.axes[k].mm() for k in "XYZ"]==[29,20,10]
# Planner: no zones implies global safe clearance; two disjoint verified
# regions generate diagonal 3-axis segments without leaving their ceilings.
zs=normalize_zones([(5,30,5,40,20),(40,70,5,40,25)],140,190,130,10)
way=route((12,8,24),(60,20),10,zs)
prev=(12,8,24)
for x,y,z,idx in way:
    if idx==-1:
        assert max(prev[2],z)<=10+1e-6
    elif idx>=0:
        zone=zs[idx]
        assert contains(zone,prev[0],prev[1]) and contains(zone,x,y)
        assert max(prev[2],z)<=zone[4]+1e-6
    else:
        assert abs(x-prev[0])+abs(y-prev[1])<1e-6
    prev=(x,y,z)
assert way[-1][:3]==(60.,20.,25.)
execute("ZONES 2 5 30 5 40 20 40 70 5 40 25")
m.goto((12,8,24))
m.goto((60,20,32))
assert [m.axes[k].mm() for k in "XYZ"]==[60,20,32]
m.retract_here()
assert m.axes["Z"].mm()==25
# Verify actual smart dry/fill and geometry-based dry-key invalidation.
execute("GRIDDRY 12 8 24 60 20 32 1 2 X 9 9")
assert m.axes["Z"].mm()==20
execute("GRIDFILL 12 8 24 60 20 32 1 2 X 9 9")
assert m.axes["X"].mm()==69 and m.axes["Z"].mm()==25
# Fault stops step outputs and leaves enabled motor torque (if supply present).
with contextlib.redirect_stdout(io.StringIO()):c.latch_fault("test STOP")
assert m.armed and m.en.value()==0
assert not c.servos.pwm and all(a.mm() is None for a in m.axes.values())
rejects(lambda:execute("ARM"))
execute("DISARM")
assert not m.armed and m.en.value()==1 and not c.fault
assert not any(c.test.values())
print("PASS: UART packets; press/release gating; bounded home; Z margin; actual descent; safe XY; independent servos; full dry/wet; grid validation; coordinated XYZ zones; STOP hold/disarm")
