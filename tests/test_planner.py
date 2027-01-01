"""Randomized geometry tests for 2.5-D planner. Standard Python only."""
import sys,random,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"firmware"))
from planner import route,normalize_zones,contains,local_clear
r=random.Random(42)
for i in range(1000):
    g=10
    boxes=[]
    for _ in range(r.randint(0,2)):
        x=r.uniform(0,90);y=r.uniform(0,90)
        boxes.append((x,x+r.uniform(2,10),y,y+r.uniform(2,10),r.uniform(10,45)))
    zones=normalize_zones(boxes,110,110,100,g)
    s=(r.uniform(0,100),r.uniform(0,100),r.uniform(0,80))
    d=(r.uniform(0,100),r.uniform(0,100))
    pts=route(s,d,g,zones)
    prev=s
    for x,y,z,idx in pts:
        if idx==-2:
            assert abs(x-prev[0])+abs(y-prev[1])<1e-5
            assert z<=local_clear(x,y,g,zones)+1e-5
        else:
            for t in (0,.25,.5,.75,1):
                p=tuple(a+(b-a)*t for a,b in zip(prev,(x,y,z)))
                assert p[2]<=local_clear(p[0],p[1],g,zones)+1e-5
            if idx>=0:
                assert contains(zones[idx],prev[0],prev[1]) and contains(zones[idx],x,y)
            else:
                assert max(prev[2],z)<=g+1e-5
        prev=(x,y,z)
    assert math.dist(prev[:2],d)<1e-5 and abs(prev[2]-local_clear(*d,g,zones))<1e-5
print("PASS: 1,000 randomized clearance envelope routes")
