import json
import time
import tkinter as tk
from tkinter import ttk, messagebox
from pathlib import Path
import serial
from serial.tools import list_ports

SETTINGS = Path(__file__).with_name("machine_settings.json")

class App:
    def __init__(self, root):
        self.root = root
        root.title("AutoPipette Control Interface (APCI)")
        root.geometry("1040x735")
        self.ser = None
        self.ready = False
        self.busy = False
        self.buffer = ""
        self.last_ping = self.last_status = 0
        self.state = {}
        self.commands = []
        self.port = tk.StringVar()
        self.connection = tk.StringVar(value="Disconnected")
        self.armed = tk.StringVar(value="DISARMED")
        self.position = {k:tk.StringVar(value="—") for k in "XYZ"}
        self.endstop = {k:tk.StringVar(value="—") for k in "XYZ"}
        self.axis = tk.StringVar(value="Z")
        self.count = tk.StringVar(value="200")
        self.target = tk.StringVar(value="0")
        self.safe = tk.StringVar(value="0")
        self.cal = {k:[tk.StringVar() for _ in range(4)] for k in "XYZ"}
        self.coords = {label:[tk.StringVar() for _ in "XYZ"] for label in ("Source","Destination")}
        self.make_ui()
        self.load()
        self.refresh_ports()
        self.root.after(50,self.tick)
        self.root.protocol("WM_DELETE_WINDOW",self.close)

    def make_ui(self):
        wrap = ttk.Frame(self.root,padding=14)
        wrap.pack(fill="both",expand=True)
        bar = ttk.Frame(wrap)
        bar.pack(fill="x")
        ttk.Label(bar,text="AutoPipette",font=("Segoe UI",19,"bold")).pack(side="left")
        ttk.Label(bar,textvariable=self.connection).pack(side="right")
        conn = ttk.Frame(wrap)
        conn.pack(fill="x",pady=(10,8))
        self.portbox=ttk.Combobox(conn,textvariable=self.port,width=15)
        self.portbox.pack(side="left")
        ttk.Button(conn,text="Refresh",command=self.refresh_ports).pack(side="left",padx=3)
        ttk.Button(conn,text="Connect",command=self.connect).pack(side="left",padx=3)
        ttk.Button(conn,text="Disconnect",command=self.disconnect).pack(side="left",padx=3)
        ttk.Button(conn,text="Arm",command=self.arm).pack(side="left",padx=(18,3))
        ttk.Button(conn,text="Disarm",command=lambda:self.send("DISARM")).pack(side="left",padx=3)
        tk.Button(conn,text="STOP",bg="#b42318",fg="white",font=("Segoe UI",12,"bold"),
                  command=self.stop).pack(side="right",ipadx=15)
        ttk.Label(conn,textvariable=self.armed,font=("Segoe UI",11,"bold")).pack(side="right",padx=12)
        self.notice=ttk.Label(wrap,text="Support Z against a power loss. Confirm clear motion and use physical power cutoff if needed.",foreground="#a64b00")
        self.notice.pack(anchor="w",pady=(0,8))
        readings=ttk.LabelFrame(wrap,text="Machine coordinates (mm)",padding=8)
        readings.pack(fill="x")
        for i,k in enumerate("XYZ"):
            c=ttk.Frame(readings)
            c.grid(row=0,column=i,sticky="ew",padx=8)
            readings.columnconfigure(i,weight=1)
            ttk.Label(c,text=k).pack(anchor="w")
            ttk.Label(c,textvariable=self.position[k],font=("Segoe UI",23,"bold")).pack(anchor="w")
            ttk.Label(c,textvariable=self.endstop[k]).pack(anchor="w")
        body=ttk.Frame(wrap)
        body.pack(fill="both",expand=True,pady=8)
        body.columnconfigure(0,weight=1)
        body.columnconfigure(1,weight=1)
        left=ttk.Frame(body)
        left.grid(row=0,column=0,sticky="nsew",padx=(0,6))
        right=ttk.Frame(body)
        right.grid(row=0,column=1,sticky="nsew",padx=(6,0))
        cal=ttk.LabelFrame(left,text="1  Measure and configure",padding=8)
        cal.pack(fill="x")
        for i,l in enumerate(("Axis","Lead mm/rev","Travel mm","Home DIR","Search mm")):
            ttk.Label(cal,text=l).grid(row=0,column=i,padx=2)
        for j,k in enumerate("XYZ"):
            ttk.Label(cal,text=k).grid(row=j+1,column=0)
            for i,v in enumerate(self.cal[k]):
                if i==2:
                    ttk.Combobox(cal,textvariable=v,values=("0","1"),state="readonly",width=7).grid(row=j+1,column=i+1,padx=2,pady=3)
                else:
                    ttk.Entry(cal,textvariable=v,width=10).grid(row=j+1,column=i+1,padx=2,pady=3)
        buttons=ttk.Frame(cal)
        buttons.grid(row=4,column=0,columnspan=5,sticky="ew",pady=5)
        for k in "XYZ":
            ttk.Button(buttons,text="Apply "+k,command=lambda k=k:self.apply(k)).pack(side="left",padx=2)
        ttk.Button(buttons,text="Save local",command=self.save).pack(side="right")
        jog=ttk.LabelFrame(left,text="2  Raw jog / homing",padding=8)
        jog.pack(fill="x",pady=7)
        r=ttk.Frame(jog); r.pack(fill="x")
        ttk.Label(r,text="Axis").pack(side="left")
        ttk.Combobox(r,textvariable=self.axis,values=("X","Y","Z"),width=3,state="readonly").pack(side="left",padx=5)
        ttk.Label(r,text="Pulses").pack(side="left")
        ttk.Entry(r,textvariable=self.count,width=7).pack(side="left",padx=5)
        for d in (0,1):
            ttk.Button(r,text="DIR "+str(d),command=lambda d=d:self.raw(d)).pack(side="left",padx=2)
        r=ttk.Frame(jog); r.pack(fill="x",pady=(6,0))
        for k in ("Z","X","Y","ALL"):
            ttk.Button(r,text="Home "+k,command=lambda k=k:self.home(k)).pack(side="left",padx=2)
        move=ttk.LabelFrame(left,text="3  Absolute motion",padding=8)
        move.pack(fill="x")
        r=ttk.Frame(move); r.pack(fill="x")
        ttk.Label(r,text="Selected axis target mm").pack(side="left")
        ttk.Entry(r,textvariable=self.target,width=8).pack(side="left",padx=8)
        ttk.Button(r,text="Move",command=lambda:self.send("MOVE "+self.axis.get()+" "+self.target.get())).pack(side="left")
        r=ttk.Frame(move);r.pack(fill="x",pady=(5,0))
        ttk.Label(r,text="Safe Z (default top = 0)").pack(side="left")
        ttk.Entry(r,textvariable=self.safe,width=8).pack(side="left",padx=8)
        ttk.Button(r,text="Set",command=self.set_safe).pack(side="left")
        servo=ttk.LabelFrame(right,text="4  Pipette actuators",padding=8)
        servo.pack(fill="x")
        ttk.Button(servo,text="Initialize at rest",command=self.init_servos).pack(fill="x",pady=2)
        r=ttk.Frame(servo);r.pack(fill="x")
        ttk.Button(r,text="Plunger press",command=lambda:self.send("PLUNGER PRESS")).pack(side="left",padx=2)
        ttk.Button(r,text="Release",command=lambda:self.send("PLUNGER REST")).pack(side="left",padx=2)
        ttk.Button(r,text="Eject tip",command=self.eject).pack(side="left",padx=2)
        task=ttk.LabelFrame(right,text="5  Source and destination",padding=8)
        task.pack(fill="x",pady=7)
        for i,k in enumerate("XYZ"):
            ttk.Label(task,text=k).grid(row=0,column=i+1)
        for j,label in enumerate(self.coords):
            ttk.Label(task,text=label).grid(row=j+1,column=0,sticky="w")
            for i,v in enumerate(self.coords[label]):
                ttk.Entry(task,textvariable=v,width=8).grid(row=j+1,column=i+1,padx=2,pady=4)
            ttk.Button(task,text="Capture",command=lambda l=label:self.capture(l)).grid(row=j+1,column=4,padx=2)
            ttk.Button(task,text="Go",command=lambda l=label:self.goto(l)).grid(row=j+1,column=5,padx=2)
        ttk.Button(task,text="Run one water transfer",command=self.transfer).grid(row=3,column=0,columnspan=6,sticky="ew",pady=(7,0))
        ttk.Label(task,text="First validate both locations dry. No automatic liquid sensing.",wraplength=400).grid(row=4,column=0,columnspan=6,sticky="w",pady=5)
        logbox=ttk.LabelFrame(right,text="Controller log",padding=6)
        logbox.pack(fill="both",expand=True)
        self.log=tk.Text(logbox,height=10,wrap="word",font=("Consolas",9),state="disabled")
        self.log.pack(fill="both",expand=True)

    def note(self,text):
        self.log.configure(state="normal")
        self.log.insert("end",text+"\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def refresh_ports(self):
        ports=[p.device for p in list_ports.comports()]
        self.portbox["values"]=ports
        if ports and self.port.get() not in ports:
            self.port.set(ports[0])

    def connect(self):
        if self.ser:
            return
        try:
            self.ser=serial.Serial(self.port.get(),115200,timeout=0,write_timeout=0.5)
            self.ready=False; self.busy=False; self.buffer=""
            self.connection.set("Starting controller…")
            self.ser.write(b"\x03\x03\x02")
            self.root.after(350,self.start_controller)
        except Exception as e:
            self.note(str(e))
            self.disconnect()

    def start_controller(self):
        if not self.ser:
            return
        try:
            self.ser.reset_input_buffer()
            self.ser.write(b'import sys; sys.path.insert(0, "/ap_fast"); import controller; controller.run()\r\n')
        except Exception as e:
            self.note(str(e))
            self.disconnect()

    def disconnect(self):
        if self.ser:
            try:
                self.ser.write(b"!\n")
                self.ser.close()
            except Exception:
                pass
        self.ser=None; self.busy=False; self.ready=False
        self.connection.set("Disconnected")
        self.armed.set("UNKNOWN — support Z")
        self.state={}
        for k in "XYZ":
            self.position[k].set("—")
            self.endstop[k].set("—")

    def close(self):
        self.disconnect()
        self.root.destroy()

    def send(self,cmd):
        if not self.ready or not self.ser:
            self.note("Connect and wait for READY first.")
            return False
        if self.busy:
            self.note("Wait for current command or use STOP.")
            return False
        if "\n" in cmd or "\r" in cmd:
            self.note("Invalid command")
            return False
        try:
            self.ser.write((cmd+"\n").encode())
            self.busy=True
            self.note("> "+cmd)
            return True
        except Exception as e:
            self.note(str(e));self.disconnect()
            return False

    def stop(self):
        if self.ser:
            try:
                self.ser.write(b"!\n")
                self.note("STOP sent — confirm controller response; power cutoff if needed.")
            except Exception as e:
                self.note(str(e))
        self.commands=[]

    def tick(self):
        if self.ser:
            try:
                if self.ser.in_waiting:
                    self.buffer+=self.ser.read(self.ser.in_waiting).decode(errors="replace")
                    while "\n" in self.buffer:
                        line,self.buffer=self.buffer.split("\n",1)
                        self.handle(line.strip())
                now=time.monotonic()
                if self.ready and now-self.last_ping>0.75:
                    self.ser.write(b"PING\n"); self.last_ping=now
                if self.ready and not self.busy and now-self.last_status>0.7:
                    self.ser.write(b"STATUS\n")
                    self.busy=True
                    self.last_status=now
            except Exception as e:
                self.note(str(e));self.disconnect()
        self.root.after(50,self.tick)

    def handle(self,line):
        if not line:
            return
        if line=="READY":
            self.ready=True;self.busy=False;self.connection.set("Connected")
        elif line.startswith("STATUS "):
            try:
                self.state=json.loads(line[7:])
                self.armed.set("ARMED" if self.state["armed"] else "DISARMED")
                for k,a in self.state["axes"].items():
                    self.position[k].set("Unhomed" if a["mm"] is None else "%.2f"%a["mm"])
                    self.endstop[k].set("Switch: PRESSED" if a["limit"] else "Switch: released")
            except Exception as e:
                self.note("Bad status: "+str(e))
            return
        elif line.startswith(("OK ","ERR ","FAULT ")):
            self.busy=False
            if line=="OK STATUS":
                return
        elif "Traceback" in line:
            self.ready=False;self.busy=False;self.connection.set("Controller error")
        self.note(line)

    def arm(self):
        if messagebox.askyesno("Arm motors","Is Z mechanically supported against power loss, and are all axes clear?"):
            self.send("ARM")

    def apply(self,k):
        vals=[v.get().strip() for v in self.cal[k]]
        try:
            float(vals[0]);float(vals[1]);int(vals[2]);float(vals[3])
        except ValueError:
            self.note("Enter measured lead, travel, verified DIR and search distance.")
            return
        self.send("CONFIG "+k+" "+" ".join(vals))

    def raw(self,d):
        self.send("RAW "+self.axis.get()+" "+str(d)+" "+self.count.get())

    def home(self,k):
        if messagebox.askyesno("Home "+k,"Verified home direction, clear path and bounded search? Z homes upward first."):
            self.send("HOME "+k)

    def init_servos(self):
        if messagebox.askyesno("Initialize","Clear mechanism and confirm both servo rest positions are safe?"):
            self.send("SERVOS")

    def set_safe(self):
        self.send("SAFEZ "+self.safe.get())

    def capture(self,label):
        vals=[self.state.get("axes",{}).get(k,{}).get("mm") for k in "XYZ"]
        if None in vals or self.busy:
            self.note("All axes must be homed and stationary.")
            return
        for v,n in zip(self.coords[label],vals):
            v.set("%.3f"%n)
        self.save()

    def location(self,label):
        vals=[v.get().strip() for v in self.coords[label]]
        try:
            for v in vals:float(v)
            return " ".join(vals)
        except ValueError:
            self.note("Enter all three coordinates for "+label)
            return None

    def goto(self,label):
        loc=self.location(label)
        if loc and messagebox.askyesno("Move to "+label,"Verify tip and labware clearance for the entire path."):
            self.send("GOTO "+loc)

    def transfer(self):
        s,d=self.location("Source"),self.location("Destination")
        if s and d and messagebox.askyesno("Water transfer","Both locations dry-tested? Tip installed manually? Water only?"):
            self.send("TRANSFER "+s+" "+d)

    def eject(self):
        if messagebox.askyesno("Eject","Is the pipette over the disposal bin with clear space?"):
            self.send("EJECT")

    def save(self):
        data={"cal":{k:[v.get() for v in vs] for k,vs in self.cal.items()},
              "coords":{k:[v.get() for v in vs] for k,vs in self.coords.items()},
              "safe":self.safe.get()}
        try:
            SETTINGS.write_text(json.dumps(data,indent=2))
            self.note("Saved measured settings locally.")
        except Exception as e:self.note(str(e))

    def load(self):
        try:
            data=json.loads(SETTINGS.read_text())
            for key, group in (("cal",self.cal),("coords",self.coords)):
                for k,vs in group.items():
                    for v,n in zip(vs,data.get(key,{}).get(k,[])):v.set(n)
            self.safe.set(data.get("safe","0"))
        except (OSError,ValueError,TypeError):
            pass

if __name__=="__main__":
    root=tk.Tk()
    App(root)
    root.mainloop()
