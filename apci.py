"""AutoPipette Control Interface 3.0 — commissioning and protocol runner."""
import json, math, time
from pathlib import Path
import tkinter as tk
from tkinter import ttk,messagebox
import serial
from serial.tools import list_ports
from firmware.planner import choose_route,local_clear,route_time

SETTINGS=Path(__file__).with_name("machine_settings.json")
AXES="XYZ"
CHUNKS={"Z":8,"X":25,"Y":25}
DEFAULT_CAL={"X":["8","140","0","150"],"Y":["8","190","0","200"],"Z":["8","130","1","140"]}
STATIONS=("Source","Destination","A2 ref","B1 ref","Tip rack","Disposal")

# A-H, 1-12; the presets are plain lettering made from filled wells.
PLATE_PRESETS={
    "MIT":("............","#...#.#.###.","##.##.#..#..","#.#.#.#..#..",
           "#...#.#..#..","#...#.#..#..","............","............"),
    "CT":("............","..###..####.","..#.....#...","..#.....#...",
          "..#.....#...","..###...#...","............","............"),
    "2 x 2 test":("##..........","##..........","............","............",
                  "............","............","............","............"),
}
def preset_mask(name):
    return "".join("1" if c=="#" else "0" for row in PLATE_PRESETS[name] for c in row)

def selected_points(dest,vectors,mask):
    if len(mask)!=96 or any(bit not in "01" for bit in mask) or "1" not in mask:
        raise ValueError("Select at least one well")
    x,y,z=dest
    cx,cy,rx,ry=vectors
    c2,r2=cx*cx+cy*cy,rx*rx+ry*ry
    if not (1<=c2<=900 and 1<=r2<=900 and (cx*ry-cy*rx)**2>=.49*c2*r2):
        raise ValueError("Invalid measured row/column vectors")
    return [(chr(65+r)+str(c+1),(x+c*cx+r*rx,y+c*cy+r*ry,z))
            for r in range(8) for c in (range(12) if r%2==0 else range(11,-1,-1))
            if mask[r*12+c]=="1"]

def parse_batch(text):
    if not text.strip():return ()
    try: values=tuple(int(v.strip()) for v in text.split(","))
    except (ValueError,TypeError):raise ValueError("Enter comma-separated cumulative stops, e.g. 30,44")
    if not 2<=len(values)<=4 or any(not 10<=v<=100 for v in values) or any(a>=b for a,b in zip(values,values[1:])):
        raise ValueError("Use 2-4 strictly increasing integer stops from 10 to 100, or blank for single dispensing")
    return values

def estimate_batch(percent,max_aliquots=4):
    # Idealized Scotch yoke: full PWM span = 180 degrees from dead center.
    # This is ONLY an editable guess, never a measured liquid calibration.
    if not 10<=percent<=100:raise ValueError("Single-dose stroke must be 10-100%")
    displacement=(1-math.cos(math.pi*percent/100))/2
    n=min(max_aliquots,int((1+1e-9)/displacement))
    if n<2:raise ValueError("Ideal model has room for only one dose at this stroke; use single dispense")
    stops=[]
    for i in range(1,n+1):
        d=min(1.0,i*displacement)
        stops.append(int(round(100*math.acos(max(-1,min(1,1-2*d)))/math.pi)))
    return parse_batch(",".join(map(str,stops)))

class App:
    def __init__(self,root):
        self.root=root
        root.title("AutoPipette Control Interface | APCI 3")
        root.geometry("1130x790")
        root.minsize(970,670)
        self.ser=None
        self.ready=False
        self.pending=None
        self.buffer=""
        self.last_ping=0
        self.last_rx=0
        self.state={}
        self.captured=set()
        self.dry_signature=None
        self.close_after=False
        self.closed=False
        self.port=tk.StringVar()
        self.link=tk.StringVar(value="Disconnected")
        self.mode=tk.StringVar(value="DISCONNECTED")
        self.progress=tk.StringVar(value="Connect to begin.")
        self.instructions=tk.StringVar(value="Repair and verify Z clearance before any motion.")
        self.pos={k:tk.StringVar(value="—") for k in AXES}
        self.switch={k:tk.StringVar(value="—") for k in AXES}
        self.cal={k:[tk.StringVar(value=v) for v in DEFAULT_CAL[k]] for k in AXES}
        self.coords={k:[tk.StringVar() for _ in AXES] for k in STATIONS}
        self.safe=tk.StringVar(value="40")
        self.profile=tk.StringVar(value="GENTLE")
        self.stroke=tk.StringVar(value="50")
        self.stroke_active=tk.StringVar(value="Active: —")
        self.batch_text=tk.StringVar(value="")
        self.batch_active=tk.StringVar(value="Active: —")
        self.active_profile=tk.StringVar(value="Active: —")
        self.home_dist=tk.StringVar(value="2")
        self.home_axis=None
        self.jog_size=tk.StringVar(value="2")
        self.axis=tk.StringVar(value="Z")
        self.target=tk.StringVar(value="0")
        self.rows=tk.StringVar(value="1")
        self.cols=tk.StringVar(value="4")
        self.col_axis=tk.StringVar(value="X")
        self.col_step=tk.StringVar(value="9")
        self.row_step=tk.StringVar(value="9")
        self.vector_mode=tk.BooleanVar(value=False)
        self.mask_mode=tk.BooleanVar(value=False)
        self.mask=tk.StringVar(value="0"*96)
        self.mask_summary=tk.StringVar(value="0 selected wells")
        self.mask_color="#a31f34"
        self.preview=tk.StringVar(value="Capture or accept measured Source and A1 after homing.")
        self.zone_info=tk.StringVar(value="Global safe-Z only")
        self.zone_values=[[tk.StringVar() for _ in range(5)] for _ in range(2)]
        self.capture_status={k:tk.StringVar(value="Unverified") for k in STATIONS}
        self.buttons=[]
        self.build()
        self.load()
        self.update_mask_summary()
        for k,vs in self.coords.items():
            for v in vs:
                v.trace_add("write",lambda *_,k=k:self.station_changed(k))
        for v in (self.rows,self.cols,self.col_axis,self.col_step,self.row_step,self.safe,self.profile,self.vector_mode):
            v.trace_add("write",lambda *_:self.invalidate_dry())
        self.batch_text.trace_add("write",lambda *_:self.invalidate_dry())
        for v in (self.mask_mode,self.mask):
            v.trace_add("write",lambda *_:self.mask_changed())
        for vs in self.cal.values():
            for v in vs:
                v.trace_add("write",lambda *_:self.invalidate_dry())
        self.refresh_ports()
        self.refresh()
        self.root.after(50,self.tick)
        self.root.protocol("WM_DELETE_WINDOW",self.close)

    def btn(self,parent,text,cmd,group=None,**kw):
        b=ttk.Button(parent,text=text,command=cmd,**kw)
        if group:self.buttons.append((group,b))
        return b

    def build(self):
        style=ttk.Style()
        style.configure("Heading.TLabel",font=("Segoe UI",19,"bold"))
        style.configure("Position.TLabel",font=("Segoe UI",24,"bold"))
        style.configure("Status.TLabel",font=("Segoe UI",11,"bold"))
        outer=ttk.Frame(self.root,padding=15)
        outer.pack(fill="both",expand=True)
        head=ttk.Frame(outer)
        head.pack(fill="x")
        ttk.Label(head,text="APCI 3",style="Heading.TLabel").pack(side="left")
        ttk.Label(head,text="AutoPipette Control Interface").pack(side="left",padx=12)
        ttk.Label(head,textvariable=self.link).pack(side="right")
        bar=ttk.Frame(outer)
        bar.pack(fill="x",pady=(10,8))
        self.portbox=ttk.Combobox(bar,textvariable=self.port,width=13)
        self.portbox.pack(side="left")
        self.btn(bar,"Refresh",self.refresh_ports).pack(side="left",padx=4)
        self.btn(bar,"Connect",self.connect,"disconnected").pack(side="left",padx=3)
        self.btn(bar,"Disconnect",self.disconnect,"connected").pack(side="left",padx=3)
        self.btn(bar,"Disarm",self.disarm,"idle").pack(side="left",padx=10)
        tk.Button(bar,text="STOP MOTION",bg="#b42318",fg="white",font=("Segoe UI",12,"bold"),
                  command=self.stop).pack(side="right",ipadx=15)
        ttk.Label(bar,textvariable=self.mode,style="Status.TLabel").pack(side="right",padx=10)
        ttk.Label(outer,text="Physical Z support required. STOP holds motors if powered; disarm releases them. Hardware cutoff remains the emergency fallback.",
                  foreground="#9b5104",wraplength=1080).pack(anchor="w")
        coords=ttk.LabelFrame(outer,text="Machine position (mm)",padding=9)
        coords.pack(fill="x",pady=8)
        for i,k in enumerate(AXES):
            c=ttk.Frame(coords)
            c.grid(row=0,column=i,sticky="ew",padx=12)
            coords.columnconfigure(i,weight=1)
            ttk.Label(c,text=k,style="Status.TLabel").pack(anchor="w")
            ttk.Label(c,textvariable=self.pos[k],style="Position.TLabel").pack(anchor="w")
            ttk.Label(c,textvariable=self.switch[k]).pack(anchor="w")
        ttk.Label(outer,textvariable=self.progress,style="Status.TLabel",wraplength=1060).pack(anchor="w",pady=(0,7))
        tabs=ttk.Notebook(outer)
        tabs.pack(fill="both",expand=True)
        self.tabs=tabs
        def scroll_tab(title):
            page=ttk.Frame(tabs)
            tabs.add(page,text=title)
            canvas=tk.Canvas(page,highlightthickness=0)
            bar=ttk.Scrollbar(page,orient="vertical",command=canvas.yview)
            canvas.configure(yscrollcommand=bar.set)
            bar.pack(side="right",fill="y")
            canvas.pack(side="left",fill="both",expand=True)
            body=ttk.Frame(canvas,padding=12)
            window=canvas.create_window((0,0),window=body,anchor="nw")
            body.bind("<Configure>",lambda e:canvas.configure(scrollregion=canvas.bbox("all")))
            canvas.bind("<Configure>",lambda e:canvas.itemconfigure(window,width=e.width))
            return page,body
        setup_page,setup=scroll_tab("1  Setup & home")
        jog_page,jog=scroll_tab("2  Jog & stations")
        run_page,run=scroll_tab("3  Run protocol")
        diag_page,diag=scroll_tab("4  Calibration & diagnostics")
        ttk.Label(setup,textvariable=self.instructions,wraplength=980,font=("Segoe UI",11)).pack(anchor="w",pady=(0,12))
        row=ttk.Frame(setup); row.pack(fill="x")
        self.btn(row,"Start switch test",self.test_switches,"test").pack(side="left",padx=4)
        self.btn(row,"Arm motors",self.arm,"arm").pack(side="left",padx=4)
        ttk.Label(setup,text="With motors disabled, press and release each switch by hand. Observe each switch's verified state.").pack(anchor="w",pady=8)
        frame=ttk.LabelFrame(setup,text="Guarded homing: Z → X → Y",padding=12)
        frame.pack(fill="x",pady=8)
        row=ttk.Frame(frame);row.pack(fill="x")
        ttk.Label(row,text="Verified clear approach (mm):").pack(side="left")
        ttk.Entry(row,textvariable=self.home_dist,width=8).pack(side="left",padx=8)
        self.home_button=self.btn(row,"Home next axis",self.home_next,"home")
        self.home_button.pack(side="left",padx=4)
        self.btn(row,"Move away 1 mm",self.recover,"home").pack(side="left",padx=4)
        ttk.Label(frame,text="One click moves only the entered distance toward the home switch. If the switch is not found, motion stops; inspect and continue. Z: max 8 mm per approach; X/Y: max 25 mm.",wraplength=800).pack(anchor="w",pady=8)
        safe=ttk.LabelFrame(setup,text="Clearance height (Z increases downward)",padding=12)
        safe.pack(fill="x",pady=8)
        row=ttk.Frame(safe);row.pack(fill="x")
        ttk.Label(row,text="Saved Safe Z (mm)").pack(side="left")
        ttk.Entry(row,textvariable=self.safe,width=10).pack(side="left",padx=10)
        self.btn(row,"Confirm safe Z",self.set_safe,"homed").pack(side="left",padx=3)
        self.btn(row,"Go to safe Z",lambda:self.send("RAISE"),"homed").pack(side="left",padx=3)
        self.btn(row,"Park near home",self.park,"safe").pack(side="left",padx=3)
        ttk.Label(safe,text="New Z zero is 2 mm below the switch release point. Old station coordinates are reference values only; recapture actual heights.",wraplength=800).pack(anchor="w",pady=8)
        self.btn(setup,"Open jog and stations",lambda:tabs.select(jog_page),"homed").pack(anchor="e",pady=5)
        # Manual motion and stations.
        motion=ttk.LabelFrame(jog,text="Position controls",padding=10)
        motion.pack(fill="x")
        r=ttk.Frame(motion);r.pack(fill="x")
        ttk.Label(r,text="Jog step (mm)").pack(side="left")
        ttk.Combobox(r,textvariable=self.jog_size,values=("0.25","0.5","1","2","5","10"),width=7,state="readonly").pack(side="left",padx=6)
        self.btn(r,"Raise Z",lambda:self.send("RAISE"),"homed").pack(side="right")
        for k in AXES:
            f=ttk.Frame(motion);f.pack(fill="x",pady=3)
            ttk.Label(f,text=k,width=4).pack(side="left")
            self.btn(f,k+" −",lambda k=k:self.jog(k,-1),"homed").pack(side="left",padx=3)
            self.btn(f,k+" +",lambda k=k:self.jog(k,1),"homed").pack(side="left",padx=3)
        r=ttk.Frame(motion);r.pack(fill="x",pady=5)
        ttk.Label(r,text="Absolute axis").pack(side="left")
        ttk.Combobox(r,textvariable=self.axis,values=tuple(AXES),width=5,state="readonly").pack(side="left",padx=4)
        ttk.Entry(r,textvariable=self.target,width=9).pack(side="left",padx=4)
        self.btn(r,"Go to mm",lambda:self.send("MOVE "+self.axis.get()+" "+self.target.get()),"homed").pack(side="left",padx=3)
        stations=ttk.LabelFrame(jog,text="Stations — capture current position or accept previously measured coordinates",padding=10)
        stations.pack(fill="x",pady=10)
        for i,k in enumerate(("Station","X","Y","Z","Status","Capture","Approach","Go","Measured XYZ")):
            ttk.Label(stations,text=k).grid(row=0,column=i,padx=4)
        for j,k in enumerate(STATIONS,1):
            ttk.Label(stations,text=k).grid(row=j,column=0,sticky="w")
            for i,v in enumerate(self.coords[k],1):
                ttk.Entry(stations,textvariable=v,width=10).grid(row=j,column=i,padx=4,pady=4)
            ttk.Label(stations,textvariable=self.capture_status[k],width=12).grid(row=j,column=4)
            self.btn(stations,"Capture",lambda k=k:self.capture(k),"homed").grid(row=j,column=5,padx=4)
            self.btn(stations,"Above XY",lambda k=k:self.approach(k),"safe").grid(row=j,column=6,padx=4)
            self.btn(stations,"Go",lambda k=k:self.goto(k),"safe").grid(row=j,column=7,padx=4)
            self.btn(stations,"Use entered",lambda k=k:self.accept_entered((k,)),"safe").grid(row=j,column=8,padx=4)
        self.btn(stations,"Accept measured Source + A1",lambda:self.accept_entered(("Source","Destination")),"safe").grid(row=len(STATIONS)+1,column=0,columnspan=9,sticky="w",pady=(6,0))
        servo=ttk.LabelFrame(jog,text="Actuators",padding=10)
        servo.pack(fill="x")
        self.btn(servo,"Initialize plunger",self.init_plunger,"plunger_init").pack(side="left",padx=3)
        self.btn(servo,"Press",lambda:self.send("PLUNGER PRESS"),"plunger").pack(side="left",padx=3)
        self.btn(servo,"Release",lambda:self.send("PLUNGER REST"),"plunger").pack(side="left",padx=3)
        self.btn(servo,"Enable repaired ejector",self.enable_eject,"eject_enable").pack(side="left",padx=8)
        self.btn(servo,"Initialize ejector",self.init_eject,"eject_init").pack(side="left",padx=3)
        self.btn(servo,"Eject tip",self.eject,"eject").pack(side="left",padx=3)
        # Protocol user interface.
        p=ttk.LabelFrame(run,text="Protocol: Source → Destination grid",padding=12)
        p.pack(fill="x")
        ttk.Label(p,text="For a single transfer use 1 row × 1 column. For larger patterns, capture A1 and choose the measured column axis and signed spacing.").pack(anchor="w",pady=5)
        r=ttk.Frame(p);r.pack(fill="x",pady=8)
        for label,var in (("Rows",self.rows),("Columns",self.cols),("Column axis",self.col_axis),("Column pitch",self.col_step),("Row pitch",self.row_step)):
            c=ttk.Frame(r);c.pack(side="left",padx=6)
            ttk.Label(c,text=label).pack(anchor="w")
            if var is self.col_axis:
                ttk.Combobox(c,textvariable=var,values=("X","Y"),state="readonly",width=8).pack()
            else:
                ttk.Entry(c,textvariable=var,width=10).pack()
        ttk.Checkbutton(p,text="Use captured A2 and B1 XY reference vectors (rotated labware)",variable=self.vector_mode).pack(anchor="w")
        maskbar=ttk.Frame(p);maskbar.pack(fill="x",pady=5)
        ttk.Checkbutton(maskbar,text="Use selected wells instead of rectangle",variable=self.mask_mode).pack(side="left")
        self.btn(maskbar,"Select wells…",self.select_wells).pack(side="left",padx=8)
        ttk.Label(maskbar,textvariable=self.mask_summary).pack(side="left",padx=4)
        amount=ttk.Frame(p);amount.pack(fill="x",pady=5)
        ttk.Label(amount,text="Plunger stroke (%)").pack(side="left")
        ttk.Spinbox(amount,from_=10,to=100,increment=5,textvariable=self.stroke,width=6).pack(side="left",padx=6)
        self.btn(amount,"Apply amount",self.apply_stroke,"homed").pack(side="left",padx=4)
        ttk.Label(amount,textvariable=self.stroke_active).pack(side="left",padx=8)
        ttk.Label(p,text="10–100% of the tested servo stroke; NOT calibrated µL. Measure one transfer before a large pattern.",wraplength=920).pack(anchor="w",pady=3)
        batchbar=ttk.Frame(p);batchbar.pack(fill="x",pady=(5,2))
        ttk.Label(batchbar,text="Batch stops (%)").pack(side="left")
        ttk.Entry(batchbar,textvariable=self.batch_text,width=17).pack(side="left",padx=6)
        self.btn(batchbar,"Estimate stops",self.estimate_stops).pack(side="left",padx=3)
        self.btn(batchbar,"Apply batch",self.apply_batch,"homed").pack(side="left",padx=3)
        ttk.Label(batchbar,textvariable=self.batch_active).pack(side="left",padx=8)
        ttk.Label(p,text="Blank = single dispense. 2–4 increasing cumulative stops = one aspiration, several wells. Verify each dose and hold clearance first.",wraplength=920).pack(anchor="w",pady=3)
        ttk.Label(p,textvariable=self.preview,wraplength=920).pack(anchor="w",pady=8)
        r=ttk.Frame(p);r.pack(fill="x")
        self.btn(r,"Preview grid",self.show_preview).pack(side="left",padx=4)
        self.btn(r,"Dry-run source + wells",self.dry,"protocol").pack(side="left",padx=4)
        self.btn(r,"Fill wells",self.fill,"fill").pack(side="left",padx=4)
        self.btn(r,"Save settings",self.save).pack(side="right")
        speed=ttk.LabelFrame(run,text="Motion profile",padding=12)
        speed.pack(fill="x",pady=12)
        r=ttk.Frame(speed);r.pack(fill="x")
        ttk.Combobox(r,textvariable=self.profile,values=("GENTLE","NORMAL","DEMO","FAST"),state="readonly",width=12).pack(side="left")
        self.btn(r,"Apply profile",self.apply_profile,"homed").pack(side="left",padx=6)
        ttk.Label(r,textvariable=self.active_profile).pack(side="left",padx=6)
        ttk.Label(speed,text="GENTLE 5/4/3     NORMAL 8/6/5     DEMO 15/10/8     FAST 15/12/10 (X/Y/Z mm/s).\nHigher speeds require verified no missed steps and a fresh dry run.",wraplength=880).pack(anchor="w",pady=5)
        zbox=ttk.LabelFrame(run,text="Trajectory planner",padding=10)
        zbox.pack(fill="x",pady=6)
        r=ttk.Frame(zbox);r.pack(fill="x")
        ttk.Label(r,textvariable=self.zone_info).pack(side="left")
        self.btn(r,"Verified clearance zones…",self.zone_dialog,"safe").pack(side="right")
        self.btn(r,"Global safe Z only",lambda:self.send("ZONES 0"),"safe").pack(side="right",padx=4)
        ttk.Label(zbox,text="Optional measured rectangles permit diagonal XYZ travel above their local clearances. Default: retract, coordinated XY, descend.",wraplength=900).pack(anchor="w",pady=4)
        ttk.Label(run,text="Automatic tip pickup and sensor-based volume control are not enabled. Install tips manually, use clean water, and keep the source sufficiently filled.").pack(anchor="w")
        # Advanced calibration / sensor diagnostics.
        cf=ttk.LabelFrame(diag,text="Saved calibration — applied automatically at connection",padding=12)
        cf.pack(fill="x")
        for i,label in enumerate(("Axis","Lead mm/rev","Travel mm","Home DIR","Total search max mm")):
            ttk.Label(cf,text=label).grid(row=0,column=i,padx=6)
        for j,k in enumerate(AXES,1):
            ttk.Label(cf,text=k).grid(row=j,column=0)
            for i,v in enumerate(self.cal[k],1):
                if i==3:ttk.Combobox(cf,textvariable=v,values=("0","1"),state="readonly",width=10).grid(row=j,column=i,padx=6,pady=4)
                else:ttk.Entry(cf,textvariable=v,width=13).grid(row=j,column=i,padx=6,pady=4)
        self.btn(cf,"Apply all & save",self.apply_cal,"test").grid(row=4,column=0,columnspan=5,sticky="ew",pady=5)
        sf=ttk.LabelFrame(diag,text="Optional sensors — raw diagnostics only",padding=12)
        sf.pack(fill="x",pady=8)
        self.btn(sf,"Read I2C / pressure ADC / IR",lambda:self.send("SENSORS"),"test").pack(anchor="w")
        self.sensor_text=tk.StringVar(value="No sensor data yet. Only use with known PCB connections.")
        ttk.Label(sf,textvariable=self.sensor_text,wraplength=940).pack(anchor="w",pady=7)
        # Log visible on every screen.
        logbox=ttk.LabelFrame(outer,text="Controller events",padding=4)
        logbox.pack(before=tabs,fill="x",pady=(4,8))
        self.log=tk.Text(logbox,height=4,wrap="word",font=("Consolas",9),state="disabled")
        logscroll=ttk.Scrollbar(logbox,orient="vertical",command=self.log.yview)
        self.log.configure(yscrollcommand=logscroll.set)
        logscroll.pack(side="right",fill="y")
        self.log.pack(side="left",fill="both",expand=True)

    def note(self,t):
        self.log.configure(state="normal")
        self.log.insert("end",str(t)+"\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def invalidate_dry(self):
        self.dry_signature=None
        self.refresh()

    def station_changed(self,k):
        self.captured.discard(k)
        self.capture_status[k].set("Unverified")
        self.invalidate_dry()

    def clear_stations(self):
        self.captured.clear()
        for v in self.capture_status.values():v.set("Unverified")
        self.dry_signature=None

    def refresh_ports(self):
        ports=[p.device for p in list_ports.comports()]
        self.portbox["values"]=ports
        if ports and self.port.get() not in ports:self.port.set(ports[0])

    def connect(self):
        if self.ser:return
        if not messagebox.askyesno("Connect","Is Z physically supported against power loss, the broken ejector removed or repaired, and the machine free of obstructions? Connecting does not move the machine."):
            return
        try:
            self.ser=serial.Serial(self.port.get(),115200,timeout=0,write_timeout=.5)
            self.ready=False;self.pending=None;self.state={};self.buffer=""
            self.clear_stations()
            self.last_rx=time.monotonic()
            self.link.set("Connecting…")
            self.ser.write(b"\x03\x03\x02")
            self.root.after(450,self.start_controller)
        except Exception as e:
            self.note(e);self.drop_link()
        self.refresh()

    def start_controller(self):
        if not self.ser:return
        try:
            self.ser.reset_input_buffer()
            self.ser.write(b'import sys; sys.path.insert(0, "/ap_final"); import controller; controller.run()\r\n')
        except Exception as e:
            self.note(e);self.drop_link()

    def send(self,cmd):
        if not self.ready or not self.ser:
            self.note("Connect and wait for READY.")
            return False
        if self.pending:
            self.note("Command active. Wait or STOP.")
            return False
        if "\r" in cmd or "\n" in cmd:return False
        try:
            self.ser.write((cmd+"\n").encode())
            self.pending=cmd
            self.note("> "+cmd)
            self.refresh()
            return True
        except Exception as e:
            self.note(e);self.drop_link();return False

    def stop(self):
        if self.ser:
            try:
                self.ser.write(b"!\n")
                self.note("STOP sent. Verify fault/hold state; use physical cutoff if motion continues.")
            except Exception as e:self.note(e)
        self.dry_signature=None

    def disarm(self):
        if messagebox.askyesno("Disarm","Disarming releases motor torque. Confirm Z is mechanically supported and the machine is stationary."):
            self.send("DISARM")

    def disconnect(self):
        if not self.ser:return
        if self.pending:
            self.note("STOP active motion and wait for acknowledgement before disconnecting.")
            return
        if self.state.get("armed") or self.state.get("servos"):
            if not messagebox.askyesno("Disconnect","Support Z physically. Disarm before disconnecting?"):
                return
            self.close_after="disconnect"
            self.send("DISARM")
        else:self.drop_link()

    def drop_link(self):
        if self.ser:
            try:self.ser.close()
            except Exception:pass
        self.ser=None;self.ready=False;self.pending=None;self.state={}
        self.close_after=False
        self.link.set("Disconnected")
        self.mode.set("UNKNOWN — support Z")
        self.clear_stations()
        for k in AXES:self.pos[k].set("—");self.switch[k].set("—")
        self.refresh()

    def close(self):
        if self.ser and self.pending:
            self.note("STOP active motion and wait before closing.")
            return
        if self.ser and (self.state.get("armed") or self.state.get("servos")):
            if not messagebox.askyesno("Exit","Support Z physically, then disarm and exit?"):return
            self.close_after="exit"
            self.send("DISARM")
        else:
            self.save(quiet=True)
            self.drop_link()
            self.closed=True
            self.root.destroy()

    def tick(self):
        if self.ser:
            try:
                n=self.ser.in_waiting
                if n:
                    self.last_rx=time.monotonic()
                    self.buffer+=self.ser.read(n).decode(errors="replace")
                    while "\n" in self.buffer:
                        line,self.buffer=self.buffer.split("\n",1)
                        self.handle(line.strip())
                now=time.monotonic()
                if self.ready and now-self.last_ping>.7:
                    self.ser.write(b"PING\n");self.last_ping=now
                if now-self.last_rx>15 and not self.ready:
                    self.link.set("No READY — check console")
            except Exception as e:
                self.note("Connection lost: "+str(e)+"; Z hold may remain.")
                self.drop_link()
        if not self.closed:
            self.root.after(50,self.tick)

    def handle(self,line):
        if not line:return
        if line=="READY APCI3":
            self.ready=True;self.pending=None;self.link.set("Connected")
            self.note(line)
            self.profile.set("GENTLE")
            self.apply_cal(auto=True)
        elif line.startswith("STATUS "):
            try:
                self.state=json.loads(line[7:])
                self.refresh()
            except Exception as e:self.note("Status parse: "+str(e))
            return
        elif line.startswith(("OK ","ERR ","FAULT ")):
            old=self.pending or ""
            self.pending=None
            if line.startswith("FAULT "):
                self.clear_stations()
                self.profile.set("GENTLE")
                self.close_after=False
            elif line=="OK DISARM":
                self.clear_stations()
                self.profile.set("GENTLE")
                action=self.close_after
                self.close_after=False
                if action:
                    self.save(quiet=True)
                    self.drop_link()
                    if action=="exit":
                        self.closed=True
                        self.root.destroy()
                    return
            elif line=="OK SETSTROKE":
                self.save(quiet=True)
            elif line=="OK BATCH":
                self.dry_signature=None
                self.save(quiet=True)
            elif line in ("OK GRIDDRY","OK GRIDVDRY","OK MASKDRY"):
                self.dry_signature=old.split(" ",1)[1]
            elif line in ("OK GRIDFILL","OK GRIDVFILL","OK MASKFILL","OK MOVE","OK JOG","OK GOTO","OK RAISE","OK ABOVEXY","OK ZONES","OK PROFILE","OK SAFEZ","OK PARK"):
                self.dry_signature=None
            elif line.startswith("ERR "):
                self.close_after=False
            self.refresh()
        elif line.startswith("SENSORS "):
            self.sensor_text.set(line[8:])
        elif "Traceback" in line:
            self.ready=False;self.pending=None
            self.link.set("Controller error — support Z")
            self.refresh()
        self.note(line)

    def homed(self):
        axes=self.state.get("axes",{})
        return bool(axes) and all(axes.get(k,{}).get("mm") is not None for k in AXES)

    def next_axis(self):
        axes=self.state.get("axes",{})
        return next((k for k in "ZXY" if axes.get(k,{}).get("mm") is None),None)

    def refresh(self):
        if not hasattr(self,"home_button"):return
        st=self.state;axes=st.get("axes",{})
        connected=bool(self.ser and self.ready)
        idle=connected and not self.pending
        armed=st.get("armed",False)
        fault=st.get("fault")
        homed=self.homed()
        safe=homed and st.get("safe_confirmed",False)
        conf=bool(axes) and all(axes[k].get("configured") for k in AXES)
        tested=bool(axes) and all(axes[k].get("test")==2 for k in AXES)
        servos=st.get("servos",[])
        self.mode.set("FAULT / HOLD" if fault and armed else "FAULT" if fault else "ARMED" if armed else "DISARMED" if connected else "DISCONNECTED")
        self.progress.set(st.get("progress") or ("Ready" if homed else "Awaiting setup"))
        self.zone_info.set(("Active verified zones: "+str(st.get("zones"))) if st.get("zones") else "Global safe-Z only")
        self.stroke_active.set(f"Active: {st['plunger_stroke']}%" if "plunger_stroke" in st else "Active: —")
        b=st.get("batch_stops")
        self.batch_active.set("Active: —" if b is None else "Active: single" if not b else "Active: "+",".join(map(str,b)))
        self.active_profile.set("Active: "+str(st.get("profile","—")))
        if self.pending:self.progress.set((st.get("progress") or self.pending)+"  ·  running")
        for k,a in axes.items():
            self.pos[k].set("Unhomed" if a.get("mm") is None else "%.2f"%a["mm"])
            state=("verified" if a.get("test")==2 else "release switch" if a.get("test")==1 else "test needed")
            self.switch[k].set(("PRESSED" if a["limit"] else "Released")+" · "+state)
        nxt=self.next_axis()
        if nxt!=self.home_axis:
            self.home_axis=nxt
            self.home_dist.set("3" if nxt=="Z" else "5")
        self.home_button.configure(text=("Approach home "+nxt) if nxt else "All axes homed")
        if fault:self.instructions.set("FAULT: "+str(fault)+" — support Z, disarm, inspect, then repeat switch tests. No automatic restart.")
        elif not connected:self.instructions.set("Connect after clearing the deck and verifying the repaired Z stage.")
        elif not conf:self.instructions.set("Check saved calibration in tab 4. Apply all.")
        elif not tested:self.instructions.set("Step 1: start the switch test, then press and release X, Y and Z.")
        elif not armed:self.instructions.set("Step 2: verify that the Z switch trips BEFORE the upper servo/mount can collide. Then arm.")
        elif not homed:self.instructions.set("Step 3: "+str(nxt)+" homing. Enter only the physically inspected clear approach distance and click once. Repeat if needed.")
        elif not safe:self.instructions.set("Step 4: confirm the saved Safe Z is physically clear across the deck. Then re-capture stations.")
        else:self.instructions.set("Setup complete. Capture or accept measured station depths, then dry-run the exact protocol.")
        eligible={
            "disconnected":not self.ser,
            "connected":bool(self.ser) and not self.pending,
            "idle":idle,
            "test":idle and not armed and not fault,
            "arm":idle and not armed and not fault and conf and tested and not any(a.get("limit") for a in axes.values()),
            "home":idle and armed and not fault and bool(nxt),
            "homed":idle and armed and not fault and homed,
            "safe":idle and armed and not fault and safe,
            "plunger_init":idle and armed and not fault and homed and "PLUNGE" not in servos,
            "plunger":idle and armed and not fault and "PLUNGE" in servos,
            "eject_enable":idle and armed and not fault and homed and not st.get("eject_allowed"),
            "eject_init":idle and armed and not fault and st.get("eject_allowed") and "EJECT" not in servos,
            "eject":idle and armed and not fault and "EJECT" in servos,
            "protocol":idle and armed and not fault and safe and {"Source","Destination"}<=self.captured,
            "fill":idle and armed and not fault and safe and {"Source","Destination"}<=self.captured and bool(self.dry_signature) and st.get("dry_ok") and "PLUNGE" in servos,
        }
        for group,b in self.buttons:b.state(["!disabled"] if eligible.get(group) else ["disabled"])

    def apply_cal(self,auto=False):
        try:
            values=[]
            for k in AXES:
                lead,travel,direction,search=[v.get() for v in self.cal[k]]
                if not (.5<=float(lead)<=16 and 1<=float(travel)<=300 and int(direction) in (0,1) and 1<=float(search)<=300):
                    raise ValueError("Invalid "+k+" calibration")
                values.extend((lead,travel,direction,search))
            if self.send("CONFIGALL "+" ".join(values)):
                self.clear_stations()
                self.save(quiet=auto)
        except ValueError as e:self.note(e)

    def test_switches(self):
        if messagebox.askyesno("Switch test","Motors disabled and Z supported? Start with all switches released, then press and release each switch for at least one second."):
            self.send("TESTRESET")

    def arm(self):
        if messagebox.askyesno("Arm","Confirm Z support, all broken parts removed or repaired, servo arms clear throughout upper travel, and each switch physically trips before a collision."):
            self.send("ARM")

    def home_next(self):
        k=self.next_axis()
        if not k:return
        try:
            d=float(self.home_dist.get())
            if not 0<d<=CHUNKS[k]:raise ValueError("Limit "+str(CHUNKS[k])+" mm per "+k+" approach.")
        except ValueError as e:
            self.note(e);return
        if messagebox.askyesno("Bounded home "+k,"Is the entire next %.2f mm toward the %s switch physically clear, with room for the small backoff? Watch the mechanism. Stop if any part approaches a collision."%(d,k)):
            self.send("HOME "+k+" "+str(d))

    def recover(self):
        k=self.next_axis()
        if k and messagebox.askyesno("Recovery","Move "+k+" 1 mm away from its home switch? Verify the opposite path is clear."):
            self.send("RECOVER "+k+" 1")

    def set_safe(self):
        if messagebox.askyesno("Clearance","Is this exact Z height verified to clear all labware, tip racks, wires and obstacles across every planned XY path?"):
            if self.send("SAFEZ "+self.safe.get()):
                self.invalidate_dry();self.save(quiet=True)

    def park(self):
        if messagebox.askyesno("Park","All paths at global Safe Z and the backed-off home position verified clear? This moves to X/Y/Z zero. Physically support Z before disarming."):
            self.send("PARK")

    def jog(self,k,sign):
        self.send("JOG "+k+" "+str(sign*float(self.jog_size.get())))

    def capture(self,k):
        if not self.homed() or self.pending:
            self.note("Home and stop motion first.");return
        for a,v in zip(AXES,self.coords[k]):v.set("%.3f"%self.state["axes"][a]["mm"])
        self.captured.add(k)
        self.capture_status[k].set("Captured")
        self.save(quiet=True)
        self.refresh()

    def accept_entered(self, keys):
        """Operator acceptance of physically measured coordinates in the current frame.
        No motion or controller command is issued. Wet-run interlocks stay unchanged.
        """
        if not (self.ser and self.ready and not self.pending and self.homed()
                and self.state.get("armed") and not self.state.get("fault")
                and self.state.get("safe_confirmed")):
            self.note("Home all axes, confirm safe Z and stop motion first.")
            return
        try:
            positions = [(k,self.location(k)) for k in keys]
            limits = [float(self.cal[a][1].get()) for a in AXES]
            if not all(math.isfinite(v) and v>0 for v in limits):
                raise ValueError("Invalid configured travel")
            safe = float(self.state["safe_z"])
            zones = self.state.get("zone_data",[])
            for k,xyz in positions:
                if any(not 0<=v<=limit for v,limit in zip(xyz,limits)):
                    raise ValueError(k+" outside configured travel")
                if xyz[2]+1e-5 < local_clear(xyz[0],xyz[1],safe,zones):
                    raise ValueError(k+" station Z above required clearance")
        except (ValueError,KeyError,TypeError) as e:
            self.note(e)
            return
        listing = "\n".join(k+": "+", ".join("%.3f"%v for v in xyz) for k,xyz in positions)
        if not messagebox.askyesno("Accept measured XYZ — no motion",
                "Use these coordinates only if physically measured and checked against the current homed frame, after the repair. Confirm the descent and operating depth are clear.\n\n"
                +listing+"\n\nThis does not move the machine or replace the supervised dry run. Accept?"):
            return
        if not (self.ser and self.ready and not self.pending and self.homed()
                and self.state.get("armed") and not self.state.get("fault")
                and self.state.get("safe_confirmed")):
            self.note("Machine state changed; acceptance cancelled.")
            return
        if any(self.location(k)!=xyz for k,xyz in positions):
            self.note("Coordinates changed; acceptance cancelled.")
            return
        for k,_ in positions:
            self.captured.add(k)
            self.capture_status[k].set("Accepted")
        self.invalidate_dry()
        self.save(quiet=True)
        self.note("Accepted operator-measured coordinates: "+", ".join(keys)+". No motion issued; supervised dry run required.")

    def location(self,k):
        vals=[float(v.get()) for v in self.coords[k]]
        if not all(math.isfinite(v) for v in vals):raise ValueError("Invalid station "+k)
        return vals

    def approach(self,k):
        try:
            x,y=[float(v.get()) for v in self.coords[k][:2]]
            if not math.isfinite(x) or not math.isfinite(y):raise ValueError("Invalid XY")
            if messagebox.askyesno("Approach "+k,"Move to XY above "+k+" at confirmed safe Z? No lowering."):
                self.send("ABOVEXY %.6f %.6f"%(x,y))
        except (ValueError,KeyError) as e:self.note(e)

    def goto(self,k):
        if k not in self.captured:
            self.note("Capture the current location or accept physically measured entered XYZ first.")
            return
        try:
            pos=self.location(k)
            if messagebox.askyesno("Go to "+k,"Verify the full path and captured depth are clear."):
                self.send("GOTO "+" ".join(map(str,pos)))
        except ValueError as e:self.note(e)

    def init_plunger(self):
        if messagebox.askyesno("Plunger","Confirm plunger mechanism is clear and its calibrated rest position is safe."):
            self.send("INITPLUNGER")

    def enable_eject(self):
        if messagebox.askyesno("Ejector repair","Ejector disabled by default. Is the fractured mount fully repaired, securely installed, and physically clear through full Z travel?"):
            self.send("ENABLEEJECT")

    def init_eject(self):
        if messagebox.askyesno("Ejector","Confirm the repaired mechanism is clear at rest."):
            self.send("INITEJECT")

    def eject(self):
        if "Disposal" not in self.captured:
            self.note("Capture disposal station and move to it before ejecting.")
            return
        try:
            d=self.location("Disposal")
            p=[self.state["axes"][k]["mm"] for k in AXES]
            if any(abs(x-y)>.5 for x,y in zip(d,p)):
                self.note("Go to the captured disposal station first.");return
            if messagebox.askyesno("Eject","Over disposal bin with clear space?"):
                self.send("EJECT")
        except (ValueError,KeyError) as e:self.note(e)

    def update_mask_summary(self):
        n=self.mask.get().count("1")
        self.mask_summary.set(f"{n} selected well"+("s" if n!=1 else ""))

    def mask_changed(self):
        self.update_mask_summary()
        self.invalidate_dry()

    def select_wells(self):
        if self.pending:
            self.note("Wait for motion to finish before editing the well selection.")
            return
        win=tk.Toplevel(self.root)
        win.title("Select wells — 96-well plate")
        win.transient(self.root)
        win.resizable(False,False)
        panel=ttk.Frame(win,padding=14)
        panel.pack(fill="both",expand=True)
        ttk.Label(panel,text="Select wells to dispense to",font=("Segoe UI",14,"bold")).pack(anchor="w")
        ttk.Label(panel,text="A1 = captured Destination. Preview only; clicking does not move the machine.").pack(anchor="w",pady=(4,8))
        selection=list(self.mask.get()) if len(self.mask.get())==96 else list("0"*96)
        color=[self.mask_color]
        count=tk.StringVar()
        plate=ttk.Frame(panel)
        plate.pack(pady=4)
        cells=[]
        for c in range(12):
            ttk.Label(plate,text=str(c+1)).grid(row=0,column=c+1,padx=1)
        def update():
            for i,b in enumerate(cells):
                chosen=selection[i]=="1"
                b.configure(bg=color[0] if chosen else "#e9edf1",fg="white" if chosen else "#273648",
                            activebackground=color[0] if chosen else "#d4dbe3",activeforeground="white" if chosen else "#273648",
                            relief="sunken" if chosen else "raised")
            count.set(f"{selection.count('1')} / 96 wells selected")
        def toggle(i):
            selection[i]="1" if selection[i]!="1" else "0"
            update()
        for r in range(8):
            ttk.Label(plate,text=chr(65+r)).grid(row=r+1,column=0,padx=(0,5))
            for c in range(12):
                i=r*12+c
                b=tk.Button(plate,text=chr(65+r)+str(c+1),width=4,height=1,
                            font=("Segoe UI",9),command=lambda i=i:toggle(i))
                b.grid(row=r+1,column=c+1,padx=1,pady=1)
                cells.append(b)
        def choose(name):
            selection[:]=list(preset_mask(name) if name in PLATE_PRESETS else ("1"*96 if name=="All" else "0"*96))
            if name=="MIT":color[0]="#a31f34"
            elif name=="CT":color[0]="#ed7c19"
            update()
        presets=ttk.Frame(panel);presets.pack(fill="x",pady=7)
        for label in ("MIT","CT","2 x 2 test","All","Clear"):
            ttk.Button(presets,text=label,command=lambda name=label:choose(name)).pack(side="left",padx=3)
        ttk.Label(panel,textvariable=count).pack(anchor="w",pady=4)
        ttk.Label(panel,text="Only selected wells are included. Confirm actual plate orientation, spacing, reach, and tip clearance.",wraplength=620).pack(anchor="w",pady=4)
        def accept():
            if "1" not in selection:
                messagebox.showinfo("Select wells","Select at least one well.",parent=win)
                return
            if self.pending:
                messagebox.showinfo("Motion active","Wait for motion to finish.",parent=win)
                return
            self.mask_color=color[0]
            self.mask.set("".join(selection))
            self.mask_mode.set(True)
            self.save(quiet=True)
            win.destroy()
            self.show_preview()
        footer=ttk.Frame(panel);footer.pack(fill="x",pady=(7,0))
        ttk.Button(footer,text="Cancel",command=win.destroy).pack(side="right",padx=4)
        ttk.Button(footer,text="Use selection",command=accept).pack(side="right")
        update()
        win.lift()

    def masked_args(self):
        s=self.location("Source");d=self.location("Destination")
        mask=self.mask.get()
        if self.vector_mode.get():
            if not {"A2 ref","B1 ref"}<=self.captured:
                raise ValueError("Accept measured A2 and B1 reference positions first")
            a2,b1=self.location("A2 ref"),self.location("B1 ref")
            vectors=(a2[0]-d[0],a2[1]-d[1],b1[0]-d[0],b1[1]-d[1])
        else:
            ca,cs,rs=self.col_axis.get(),float(self.col_step.get()),float(self.row_step.get())
            if ca not in ("X","Y"):raise ValueError("Column axis must be X or Y")
            if not (1<=abs(cs)<=30 and 1<=abs(rs)<=30):raise ValueError("Signed pitches must be 1–30 mm")
            vectors=(cs,0,0,rs) if ca=="X" else (0,cs,rs,0)
        points=selected_points(d,vectors,mask)
        travels=[float(self.cal[k][1].get()) for k in AXES]
        for label,xyz in [("Source",s),("A1 reference",d)]+points:
            for k,p,t in zip(AXES,xyz,travels):
                if not (math.isfinite(t) and 0<=p<=t):
                    raise ValueError(f"{label}: {k}={p:.2f} outside configured travel (0–{t:.2f})")
        if self.state.get("safe_confirmed"):
            safe=float(self.state["safe_z"])
            zones=self.state.get("zone_data",[])
            for label,xyz in [("Source",s)]+points:
                if xyz[2]+1e-5<local_clear(xyz[0],xyz[1],safe,zones):
                    raise ValueError(label+": depth above confirmed clearance height")
        labels=", ".join(label for label,xyz in points)
        self.preview.set(f"{len(points)} selected wells: {labels}\nA1 ({d[0]:.2f}, {d[1]:.2f}), Z {d[2]:.2f} mm.\nColumns {vectors[0]:g}, {vectors[1]:g} mm; rows {vectors[2]:g}, {vectors[3]:g} mm. Verify alignment.")
        # Numeric precision is bounded to comfortably fit the Pico's line buffer.
        return " ".join("%.6f"%n for n in s+d+list(vectors))+" "+mask

    def grid_args(self):
        if self.mask_mode.get():return self.masked_args()
        s=self.location("Source");d=self.location("Destination")
        nr,nc=int(self.rows.get()),int(self.cols.get())
        ca,cs,rs=self.col_axis.get(),float(self.col_step.get()),float(self.row_step.get())
        if not (1<=nr<=8 and 1<=nc<=12 and ca in ("X","Y") and 1<=abs(cs)<=30 and 1<=abs(rs)<=30):
            raise ValueError("Rows 1–8, columns 1–12; signed pitch 1–30 mm")
        if self.vector_mode.get():
            if not {"A2 ref","B1 ref"}<=self.captured:
                raise ValueError("Capture or accept measured A2 and B1 reference positions in this session")
            a2,b1=self.location("A2 ref"),self.location("B1 ref")
            cx,cy=a2[0]-d[0],a2[1]-d[1]
            rx,ry=b1[0]-d[0],b1[1]-d[1]
            c2,r2=cx*cx+cy*cy,rx*rx+ry*ry
            if not (1<=c2<=900 and 1<=r2<=900 and (cx*ry-cy*rx)**2>=.49*c2*r2):
                raise ValueError("Invalid A2/B1 vector measurements")
            dx,dy=(nc-1)*cx+(nr-1)*rx,(nc-1)*cy+(nr-1)*ry
            extra=[cx,cy,rx,ry]
            # All four corners bound the rotated rectangular grid.
            corners=[(d[0]+c*cx+r*rx,d[1]+c*cy+r*ry)
                     for c in (0,nc-1) for r in (0,nr-1)]
        else:
            dx,dy=((nc-1)*cs,(nr-1)*rs) if ca=="X" else ((nr-1)*rs,(nc-1)*cs)
            extra=[ca,cs,rs]
            corners=[(d[0],d[1]),(d[0]+dx,d[1]+dy)]
        # Desktop pre-check plus authoritative full controller validation.
        for i,k in enumerate(AXES):
            travel=float(self.cal[k][1].get())
            vals=[s[i],d[i]]
            if i in (0,1):vals.extend(c[i] for c in corners)
            if any(not 0<=v<=travel for v in vals):raise ValueError(k+" pattern exceeds configured travel")
        summary=f"{nr*nc} wells. A1 ({d[0]:.2f}, {d[1]:.2f}), far corner ({d[0]+dx:.2f}, {d[1]+dy:.2f}); Z {d[2]:.2f} mm."
        if self.state.get("safe_confirmed"):
            safe=float(self.state["safe_z"])
            speeds={"GENTLE":(5,4,3),"NORMAL":(8,6,5),"DEMO":(15,10,8),"FAST":(15,12,10)}[self.state.get("profile","GENTLE")]
            zones=self.state.get("zone_data",[])
            spm=tuple(3200/float(self.cal[k][0].get()) for k in AXES)
            demo=self.state.get("profile")=="DEMO"
            old_points=[(s[0],s[1],safe,-2),(d[0],d[1],safe,-1),(*d,-2)]
            old=route_time(s,old_points,spm,speeds,demo)
            planned,_,_=choose_route(s,d[:2],safe,zones,spm,speeds,demo)
            est=route_time(s,planned+[(*d,-2)],spm,speeds,demo)
            summary+=f"\nSource → A1 estimated motion: traditional global {old:.1f} s; selected route {est:.1f} s ({len(planned)+1} segments), excluding interpreter & servo overhead."
        self.preview.set(summary)
        return " ".join(map(str,s+d+[nr,nc]+extra))

    def show_preview(self):
        try:
            self.grid_args()
            n=self.mask.get().count("1") if self.mask_mode.get() else int(self.rows.get())*int(self.cols.get())
            size=len(parse_batch(self.batch_text.get())) or 1
            self.preview.set(self.preview.get()+f"\n{n} wells, {(n+size-1)//size} aspiration cycles with requested batch.")
        except ValueError as e:self.preview.set(str(e))

    def check_batch(self):
        requested=parse_batch(self.batch_text.get())
        if "batch_stops" not in self.state:
            raise ValueError("Upload the revised batch firmware files and reconnect")
        if requested!=tuple(self.state.get("batch_stops",[])):
            raise ValueError("Click Apply batch first; empty batch field means single dispense")
        return requested

    def estimate_stops(self):
        try:
            stops=estimate_batch(self.requested_stroke())
            proposed=",".join(map(str,stops))
            if messagebox.askyesno("Ideal Scotch-yoke estimate",
                    f"Suggested cumulative stops: {proposed}%. This model assumes a 180-degree dead-center sweep; actual linkage contact, air compression and liquid volume are not calibrated. Test TWO aliquots before using a full batch. Enter these editable estimates?"):
                self.batch_text.set(proposed)
                self.show_preview()
        except ValueError as e:
            self.note(e)
            messagebox.showinfo("Batch estimate",str(e))

    def apply_batch(self):
        try:
            b=parse_batch(self.batch_text.get())
            if "batch_stops" not in self.state:
                raise ValueError("Upload the revised batch firmware files and reconnect")
            if b and not messagebox.askyesno("Multi-dispense",
                    "Confirm plunger at rest. Stops are cumulative PWM positions, NOT calibrated equal volumes. Verify liquid retention and servo hold, then test a small batch before the lettering run."):
                return
            if self.send("BATCH "+str(len(b))+(" "+" ".join(map(str,b)) if b else "")):
                self.invalidate_dry()
                self.note("Batch setting only; no movement. Dry-run this geometry before filling.")
        except ValueError as e:
            self.note(e)
            messagebox.showinfo("Batch settings",str(e))

    def dry(self):
        try:
            args=self.grid_args()
            self.check_batch()
            if not {"Source","Destination"}<=self.captured:raise ValueError("Capture or accept physically measured Source and Destination after homing")
            if self.mask_mode.get() and not self.state.get("selective_wells"):raise ValueError("Upload the selective-well controller.py to /ap_final and reconnect")
            count=self.mask.get().count("1") if self.mask_mode.get() else int(self.rows.get())*int(self.cols.get())
            if count>4 and not messagebox.askyesno("Large pattern","Have you already verified a 1–4 well pattern and actual repeatability?"):return
            if messagebox.askyesno("Dry run","Empty source, no liquid, no tip collision risk? The dry run visits the SOURCE depth and every destination depth. Watch closely."):
                self.dry_signature=None
                self.send(("MASKDRY " if self.mask_mode.get() else "GRIDVDRY " if self.vector_mode.get() else "GRIDDRY ")+args)
        except ValueError as e:self.note(e)

    def requested_stroke(self):
        try:
            n=int(self.stroke.get())
        except (ValueError,TypeError):
            raise ValueError("Enter a whole-number stroke percentage from 10 to 100")
        if not 10<=n<=100:
            raise ValueError("Stroke must be 10–100%")
        return n

    def apply_stroke(self):
        try:
            n=self.requested_stroke()
            if "plunger_stroke" not in self.state:
                raise ValueError("Upload both updated firmware files and reconnect")
            if self.send("SETSTROKE "+str(n)):
                self.note("Amount setting only; no motion. Confirm a single measured transfer.")
        except ValueError as e:
            self.note(e)
            messagebox.showinfo("Plunger amount",str(e))

    def fill(self):
        try:
            args=self.grid_args()
            if args!=self.dry_signature:raise ValueError("Dry-run the exact pattern again first")
            b=self.check_batch()
            if b:
                description=f"Batch: cumulative stops {', '.join(map(str,b))}%. Verify each aliquot, including short final load, before large runs."
            else:
                n=self.requested_stroke()
                if self.state.get("plunger_stroke")!=n:
                    raise ValueError("Click Apply amount first to send the requested stroke to the controller")
                description=f"Applied plunger stroke: {n}% (not calibrated µL)."
            if messagebox.askyesno("Fill wells",description+" Have you verified actuator clearance, liquid retention and actual delivered volume? Tip fitted, adequate clean colored water, no changes to stations? Watch the whole run."):
                self.save(quiet=True)
                self.send(("MASKFILL " if self.mask_mode.get() else "GRIDVFILL " if self.vector_mode.get() else "GRIDFILL ")+args)
        except ValueError as e:
            self.note(e)
            messagebox.showinfo("Cannot fill wells",str(e))

    def zone_dialog(self):
        win=tk.Toplevel(self.root)
        win.title("Verified clearance zones")
        win.transient(self.root)
        panel=ttk.Frame(win,padding=14);panel.pack(fill="both",expand=True)
        ttk.Label(panel,text="Optional 3-axis trajectory optimization",font=("Segoe UI",12,"bold")).grid(row=0,column=0,columnspan=6,sticky="w")
        ttk.Label(panel,text="Enter one or two rectangles only after physically verifying the ENTIRE swept volume is clear at the stated maximum downward Z, including the tip, servo assembly, wires and gantry racking. Leave an explicit physical margin. Empty row = disabled. Do not estimate from well centers alone.",wraplength=650).grid(row=1,column=0,columnspan=6,sticky="w",pady=8)
        for j,h in enumerate(("Zone","X min","X max","Y min","Y max","Clear Z")):
            ttk.Label(panel,text=h).grid(row=2,column=j,padx=3)
        for i,vs in enumerate(self.zone_values,3):
            ttk.Label(panel,text="Zone "+str(i-2)).grid(row=i,column=0)
            for j,v in enumerate(vs,1):
                ttk.Entry(panel,textvariable=v,width=11).grid(row=i,column=j,padx=3,pady=4)
        ttk.Label(panel,text="Increasing Z moves down. Each zone's Clear Z must be at or below global Safe Z numerically (larger number), yet physically ABOVE all obstacles in that region. The planner insets XY bounds by 0.5 mm; this does not replace your physical clearance margin.",wraplength=650).grid(row=5,column=0,columnspan=6,sticky="w",pady=8)
        def apply():
            try:
                zs=[]
                for row in self.zone_values:
                    vals=[v.get().strip() for v in row]
                    if not any(vals):continue
                    if not all(vals):raise ValueError("Complete each used rectangle or leave it empty")
                    nums=list(map(float,vals))
                    if not all(math.isfinite(v) for v in nums):raise ValueError("Non-finite zone value")
                    zs.extend(nums)
                if not messagebox.askyesno("Verify clearance","The measured rectangles are unobstructed over their entire safe volume, with additional clearance for the whole moving assembly? This plan will require a new dry run.",parent=win):return
                if self.send("ZONES "+str(len(zs)//5)+(" "+" ".join(map(str,zs)) if zs else "")):
                    self.save(quiet=True)
                    win.destroy()
            except ValueError as e:messagebox.showerror("Zone",str(e),parent=win)
        ttk.Button(panel,text="Apply verified zones",command=apply).grid(row=6,column=0,columnspan=6,sticky="ew",pady=4)

    def apply_profile(self):
        p=self.profile.get()
        if p=="DEMO" and not messagebox.askyesno("Demo speed","Have you verified normal-speed repeatability, repaired the scraping collar, and confirmed no binding on all axes? Test short moves at the new speed before dry runs."):
            return
        if p=="FAST" and not messagebox.askyesno("Experimental FAST profile","Unvalidated X15/Y12/Z10. Only use after successful DEMO repeatability, then short unobstructed moves on each axis. Watch Y racking, Z binding and missed steps. Homing stays slow."):
            return
        if self.send("PROFILE "+p):self.invalidate_dry()

    def save(self,quiet=False):
        data={"cal":{k:[v.get() for v in vs] for k,vs in self.cal.items()},
              "coords":{k:[v.get() for v in vs] for k,vs in self.coords.items()},
              "safe":self.safe.get(),
              "stroke_percent":self.stroke.get(),
              "batch_stops_text":self.batch_text.get(),
              "pattern":{"rows":self.rows.get(),"cols":self.cols.get(),"axis":self.col_axis.get(),"col_step":self.col_step.get(),"row_step":self.row_step.get(),"vector_mode":self.vector_mode.get(),"mask_mode":self.mask_mode.get(),"mask":self.mask.get(),"mask_color":self.mask_color},
              "zone_reference":[[v.get() for v in row] for row in self.zone_values],
              "version":3}
        try:
            temp=SETTINGS.with_suffix(".tmp")
            temp.write_text(json.dumps(data,indent=2))
            temp.replace(SETTINGS)
            if not quiet:self.note("Settings saved. Physical verification must be repeated each session.")
        except OSError as e:self.note(e)

    def load(self):
        try:
            d=json.loads(SETTINGS.read_text())
            for name,group in (("cal",self.cal),("coords",self.coords)):
                for k,vs in group.items():
                    for v,n in zip(vs,d.get(name,{}).get(k,[])):v.set(n)
            self.safe.set(d.get("safe","40"))
            try:
                b=str(d.get("batch_stops_text",""))
                parse_batch(b)
                self.batch_text.set(b)
            except ValueError:pass
            try:
                n=int(d.get("stroke_percent",50))
                if 10<=n<=100:self.stroke.set(str(n))
            except (ValueError,TypeError):pass
            for row,stored in zip(self.zone_values,d.get("zone_reference",[])):
                for v,n in zip(row,stored):v.set(n)
            p=d.get("pattern",{})
            for k,v in (("rows",self.rows),("cols",self.cols),("axis",self.col_axis),("col_step",self.col_step),("row_step",self.row_step)):
                if k in p:v.set(p[k])
            self.vector_mode.set(p.get("vector_mode",False) is True)
            mask=p.get("mask","0"*96)
            if isinstance(mask,str) and len(mask)==96 and all(b in "01" for b in mask):
                self.mask.set(mask)
                self.mask_mode.set(p.get("mask_mode",False) is True and "1" in mask)
            if p.get("mask_color") in ("#a31f34","#ed7c19"):
                self.mask_color=p["mask_color"]
        except (OSError,ValueError,TypeError):pass

if __name__=="__main__":
    root=tk.Tk()
    App(root)
    root.mainloop()
