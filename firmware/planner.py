"""Conservative 2.5-D clearance planner.

A zone is a physically verified rectangular swept-volume clearance:
(xmin,xmax,ymin,ymax,max_downward_z). All other XY is limited to global Z.
Straight-line XY, segmented at zone boundaries, with bounded XYZ interpolation.
This is not a general 3-D collision detector or an encoder feedback system.
"""
INSET=0.5
EPS=1e-7

def contains(zone,x,y):
    return zone[0]-EPS<=x<=zone[1]+EPS and zone[2]-EPS<=y<=zone[3]+EPS

def normalize_zones(zones,xmax,ymax,zmax,global_z):
    if len(zones)>2:
        raise ValueError("At most two clearance zones")
    out=[]
    for z in zones:
        if len(z)!=5:raise ValueError("Zone requires xmin xmax ymin ymax Z")
        a,b,c,d,h=z
        if not (0<=a<b<=xmax and 0<=c<d<=ymax and global_z<=h<=zmax):
            raise ValueError("Zone outside verified travel or clearance")
        if b-a<=2*INSET or d-c<=2*INSET:
            raise ValueError("Zone too narrow for boundary margin")
        # Deliberate geometric inset; actual operator clearance margin must
        # additionally account for tip, servo/carriage envelope and racking.
        out.append((a+INSET,b-INSET,c+INSET,d-INSET,h))
    return tuple(out)

def local_clear(x,y,global_z,zones):
    return max([global_z]+[z[4] for z in zones if contains(z,x,y)])

def clip_segment(p,q,zone):
    lo,hi=0.,1.
    for a,b,mn,mx in ((p[0],q[0],zone[0],zone[1]),(p[1],q[1],zone[2],zone[3])):
        d=b-a
        if abs(d)<EPS:
            if not mn<=a<=mx:return None
            continue
        u,v=(mn-a)/d,(mx-a)/d
        lo=max(lo,min(u,v));hi=min(hi,max(u,v))
        if hi<lo:return None
    return max(0.,lo),min(1.,hi)

def route(start,dest_xy,global_z,zones):
    """Return tuples (x,y,z,zone_index): -1=global plane, -2=vertical only.

    The horizontal path is the direct line. Split at rectangle boundaries.
    At every interface both neighboring clearance constraints are satisfied.
    A straight interpolation toward the endpoint, clipped by clearances,
    avoids needless lift/descent while preserving the verified safe envelope.
    """
    sx,sy,sz=start; dx,dy=dest_xy
    end_z=local_clear(dx,dy,global_z,zones)
    if abs(dx-sx)<EPS and abs(dy-sy)<EPS:
        return [(dx,dy,end_z,-2)]
    cuts=[0.,1.]
    for z in zones:
        span=clip_segment((sx,sy),(dx,dy),z)
        if span:cuts.extend(span)
    cuts.sort()
    ts=[]
    for t in cuts:
        if not ts or t-ts[-1]>EPS:ts.append(t)
    spans=[]
    for a,b in zip(ts,ts[1:]):
        mid=(a+b)/2
        x,y=sx+(dx-sx)*mid,sy+(dy-sy)*mid
        best=-1
        limit=global_z
        for i,z in enumerate(zones):
            if contains(z,x,y) and z[4]>limit:
                limit=z[4];best=i
        spans.append((a,b,limit,best))
    start_z=min(sz,spans[0][2])
    result=[]
    if abs(start_z-sz)>EPS:result.append((sx,sy,start_z,-2))
    for i,(a,b,limit,zone) in enumerate(spans):
        boundary=min(limit,spans[i+1][2]) if i+1<len(spans) else min(limit,end_z)
        ideal=start_z+(end_z-start_z)*b
        # At the last point, end at the deepest verified clearance.
        height=min(boundary,ideal) if i+1<len(spans) else boundary
        result.append((sx+(dx-sx)*b,sy+(dy-sy)*b,height,zone))
    if abs(result[-1][2]-end_z)>EPS:
        result.append((dx,dy,end_z,-2))
    return result

def global_route(start,dest_xy,global_z,zones):
    sx,sy,sz=start;dx,dy=dest_xy
    result=[]
    clearance=min(sz,global_z)
    if sz>global_z:result.append((sx,sy,global_z,-2))
    # Downward movement during XY stays entirely within the global envelope.
    result.append((dx,dy,global_z,-1))
    local=local_clear(dx,dy,global_z,zones)
    if local>global_z+EPS:result.append((dx,dy,local,-2))
    return result

def route_time(start,points,spm,speed,demo=False):
    """Axis-rate + acceleration model; excludes interpreter, serial and servo time."""
    from math import sqrt
    prev=start
    estimate=0.
    for point in points:
        xyz=point[:3]
        counts=[abs(b-a)*q for a,b,q in zip(prev,xyz,spm)]
        n=max(counts)
        if n>EPS:
            rate=min(7000,max(100,min(spm[i]*speed[i]*n/counts[i] for i in range(3) if counts[i]>EPS)))
            accel=8000 if demo and counts[2]<=EPS else 3500
            v0=min(400,rate)
            peak=min(rate,sqrt(v0*v0+accel*n))
            ramp_distance=(peak*peak-v0*v0)/accel
            estimate+=2*(peak-v0)/accel+max(0,n-ramp_distance)/peak
        prev=xyz
    return estimate

def choose_route(start,dest_xy,global_z,zones,spm,speed,demo=False):
    """Select the faster of global-plane and clearance-segmented candidates."""
    baseline=global_route(start,dest_xy,global_z,zones)
    smart=route(start,dest_xy,global_z,zones)
    a=route_time(start,baseline,spm,speed,demo)
    b=route_time(start,smart,spm,speed,demo)
    return (smart,b,a) if b<a else (baseline,a,a)
