"""Python 3.11+. Run without arguments for synthetic data. --sitl PATH uses your existing simulator helpers."""
import argparse, asyncio, csv, math, runpy, time
from datetime import datetime
from pathlib import Path
from html import escape

FIELDS = ("elapsed_s phase waypoint north_m east_m down_m target_north_m target_east_m "
          "target_down_m velocity_north velocity_east velocity_down flight_mode armed").split()

def report(path):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    nav = [r for r in rows if r["phase"] == "navigation"]
    if not nav:
        print("No navigation samples. Retained", path)
        return
    def point(r, prefix=""):
        return tuple(float(r[prefix+k+"_m"]) for k in ("north","east","down"))
    def t(r):
        return float(r["elapsed_s"])
    def xy(p):
        return p[:2]
    def target(r):
        return point(r, "target_")
    # First target is due north of the origin by 10 m.
    n,e,d = target(nav[0])
    origin = (n-10,e,d)
    plan = [origin,(n,e,d),(n,e+10,d),(n-10,e+10,d),origin]
    def errors(r):
        i = int(r["waypoint"])
        a,b = plan[i-1],plan[i]
        u,v = (b[0]-a[0])/10,(b[1]-a[1])/10
        x,y,z = point(r)
        along = (x-a[0])*u+(y-a[1])*v
        cross = abs((x-a[0])*v-(y-a[1])*u)
        return cross, max(0,along-10), math.hypot(cross,max(0,-along,along-10))
    worst = max(nav,key=lambda r:errors(r)[2])
    pairs = list(zip(nav,nav[1:]))
    distance = sum(math.dist(xy(point(a)),xy(point(b))) for a,b in pairs if t(b)-t(a)<=0.35)
    peak = max(math.hypot(float(r["velocity_north"]),float(r["velocity_east"])) for r in nav)
    rmse = math.sqrt(sum((point(r)[2]-d)**2 for r in nav)/len(nav))
    gaps = sum(t(b)-t(a)>0.35 for a,b in pairs)
    complete = rows[-1]["phase"] == "complete"
    title = ("Synthetic demo" if rows[0]["phase"]=="demo" else "PX4 SITL") + (" / complete" if complete else " / partial")
    stats = [("Altitude RMSE",f"{rmse:.3f} m"),("Peak horizontal speed",f"{peak:.2f} m/s"),
             ("Horizontal path",f"{distance:.2f} m"),("Peak cross-track",f"{max(errors(r)[0] for r in nav):.3f} m"),
             ("Forward overshoot",f"{max(errors(r)[1] for r in nav):.3f} m"),
             ("Landing offset",f"{math.dist(xy(point(rows[-1])),xy(origin)):.3f} m" if complete else "Unavailable")]
    note = f"Largest horizontal distance from the active segment was {errors(worst)[2]:.3f} m on leg {worst['waypoint']} at {t(worst):.2f} s."
    print(title, note, *[f"{k} = {v}" for k,v in stats],sep="\n")
    pts = [point(r) for r in nav]
    radius = max(6,*(max(abs(x-n+5),abs(y-e-5)) for x,y,z in pts))
    def mapxy(p):
        return 300+250*(p[1]-e-5)/radius,300-250*(p[0]-n+5)/radius
    def line(points,color,dash=""):
        coords = " ".join(f"{x:.2f},{y:.2f}" for x,y in points)
        return f'<polyline fill="none" stroke="{color}" stroke-width="3" stroke-dasharray="{dash or "none"}" points="{coords}"/>'
    x,y = mapxy(point(worst))
    cards = "".join(f"<div>{k}<strong>{v}</strong></div>" for k,v in stats)
    svg = line(map(mapxy,plan),"#ffa844","8 5")+line(map(mapxy,pts),"#36ded1")
    svg += f'<circle cx="{x}" cy="{y}" r="7" fill="#fc647d"/>'
    for label,p in zip("ABCD",plan):
        x,y=mapxy(p)
        svg+=f'<text x="{x+9}" y="{y-10}" fill="white">{label}</text>'
    legs=""
    for i in range(1,5):
        group=[r for r in nav if int(r["waypoint"])==i]
        if group:
            legs+=f"<tr><td>{i}</td>"+"".join(f"<td>{max(errors(r)[j] for r in group):.3f}</td>" for j in range(3))+"</tr>"
    out=path.with_suffix(".html")
    out.write_text(f"""<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">
    <title>Square flight review</title><style>body{{background:#091625;color:#c7d7e8;font:16px/1.5 system-ui;margin:4% auto;padding:0 4%;max-width:950px}}
    h1,strong{{color:white}}section{{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:10px}}
    div,article{{background:#11283c;border-radius:12px;padding:16px}}strong{{display:block;font-size:1.6em}}
    svg{{width:100%;max-width:580px;display:block;margin:auto}}table{{width:100%;text-align:right}}td,th{{padding:8px;border-bottom:1px solid #395164}}
    </style>FLIGHT LAB &nbsp; / &nbsp; {title}<h1>10 m square flight review</h1><p>{note}</p><section>{cards}</section>
    <h2>North up · East right</h2><article><span style="color:#ffa844">Dashed plan</span> / <span style="color:#36ded1">Recorded track</span> / <span style="color:#fc647d">Largest deviation</span>
    <svg viewBox="0 0 600 600">{svg}</svg></article>
    <h2>Peak horizontal errors in metres</h2><table><tr><th>Leg</th><th>Cross-track</th><th>Overshoot</th><th>Segment distance</th></tr>{legs}</table>
    <p>{len(nav)} navigation samples · {gaps} gaps over 0.35 s. Path length excludes gaps. The plot joins successive samples.
    Altitude errors use the starting hover height. Landing offset compares the final disarmed position to the hover origin.
    Overshoot counts travel past the target along the active leg only. All peaks are sampled estimates.</p>
    <small>{escape(path.name)}</small>""",encoding="utf-8")
    print(out.resolve())

class Log:
    def __init__(self,f):
        self.writer=csv.writer(f)
        self.writer.writerow(FIELDS)
        self.phase="ready"
        self.k=0
        self.goal=(None,)*3
        self.mode="UNKNOWN"
        self.armed=None
        self.pos=None
        self.start=time.monotonic()
        self.last=self.start
        self.vel=(0.,)*3
    def sample(self,seconds=None):
        if self.pos is None:
            return
        ts=time.monotonic()-self.start if seconds is None else seconds
        self.writer.writerow([round(ts,5),self.phase,self.k,*self.pos,*self.goal,*self.vel,self.mode,self.armed])

def demo(log):
    log.phase="demo"
    log.armed=False
    log.pos=(0,0,0)
    log.sample(0)
    log.phase="navigation"
    log.armed=True
    log.mode="OFFBOARD"
    a=(0,0,-5)
    for k,b in enumerate([(10,0,-5),(10,10,-5),(0,10,-5),(0,0,-5)],1):
        log.k,log.goal=k,b
        for j in range(51):
            s=j/50
            bend=.6 if k==2 else .1
            x,y=(b[0]-a[0])/10,(b[1]-a[1])/10
            w=bend*math.sin(math.pi*s)
            rate=bend*math.pi/5*math.cos(math.pi*s)
            log.pos=(a[0]+10*s*x-y*w,a[1]+10*s*y+x*w,-5)
            log.vel=(2*x-y*rate,2*y+x*rate,0)
            log.sample(1+(k-1)*5.1+j/10)
        a=b
    log.phase="complete"
    log.mode="HOLD"
    log.pos=(.03,.04,0)
    log.vel=(0,0,0)
    log.armed=False
    log.sample(28)

async def fly(log,m):
    drone=await m["connect_drone"]()
    tel=drone.telemetry
    async def state(stream,key):
        async for v in stream:
            setattr(log,key,v.name if key=="mode" else v)
        raise RuntimeError(key+" stream ended")
    async def record():
        last=-1
        async for pv in tel.position_velocity_ned():
            log.last=time.monotonic()
            p,v=pv.position,pv.velocity
            log.pos=(p.north_m,p.east_m,p.down_m)
            log.vel=(v.north_m_s,v.east_m_s,v.down_m_s)
            if log.last-last>=.095:
                log.sample()
                last=log.last
        raise RuntimeError("Position stream ended")
    tasks=[asyncio.create_task(c) for c in (state(tel.flight_mode(),"mode"),state(tel.armed(),"armed"),record())]
    def check():
        for job in tasks:
            if job.done():
                job.result()
        if time.monotonic()-log.last>1:
            raise RuntimeError("Position stream stale")
    active=False
    attempted=False
    try:
        await m["wait_until_healthy"](drone)
        async with asyncio.timeout(8):
            while log.pos is None or log.mode=="UNKNOWN" or log.armed is None:
                await asyncio.sleep(.05)
        if log.armed:
            raise RuntimeError("Expected a disarmed simulator")
        async with asyncio.timeout(160):
            check()
            log.phase="takeoff"
            attempted=True
            await m["takeoff"](drone)
            log.phase="hover"
            await m["verify_hover"](drone)
            check()
            origin=log.pos
            log.goal=origin
            log.phase="hold"
            await m["start_offboard"](drone,origin)
            active=True
            async with asyncio.timeout(5):
                while log.mode!="OFFBOARD":
                    check()
                    await asyncio.sleep(.05)
            for k,goal in enumerate(m["generate_square_waypoints"](origin,10),1):
                check()
                if log.mode!="OFFBOARD":
                    raise RuntimeError("Offboard lost")
                log.phase,log.k,log.goal="navigation",k,goal
                log.sample()
                start=time.monotonic()
                job=asyncio.create_task(m["fly_to_waypoint"](drone,goal))
                try:
                    async with asyncio.timeout(32):
                        while not job.done():
                            check()
                            if log.mode!="OFFBOARD" or not log.armed:
                                raise RuntimeError("Offboard or armed state lost")
                            await asyncio.sleep(.05)
                        await job
                        check()
                        if log.mode!="OFFBOARD" or math.dist(log.pos,goal)>.5:
                            raise RuntimeError("Arrival check failed")
                        log.sample()
                        print(f"WP {k} completed in {time.monotonic()-start:.2f} s")
                finally:
                    job.cancel()
                    await asyncio.gather(job,return_exceptions=True)
            log.phase="return_hold"
    finally:
        try:
            try:
                if active:
                    async with asyncio.timeout(5):
                        await drone.offboard.stop()
            finally:
                if attempted:
                    log.phase="landing"
                    log.goal=(None,)*3
                    log.k=0
                    async with asyncio.timeout(75):
                        await m["land"](drone)
                    end=time.monotonic()
                    async with asyncio.timeout(5):
                        while log.armed or log.last<=end:
                            await asyncio.sleep(.05)
                    check()
                    log.sample()
        finally:
            for job in tasks:
                job.cancel()
            await asyncio.gather(*tasks,return_exceptions=True)
    log.phase="complete"
    log.sample()

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group()
    group.add_argument("--sitl",type=Path,help="Path to trusted square mission with guarded main; starts simulated flight")
    group.add_argument("--report",type=Path)
    args=parser.parse_args()
    if args.report:
        report(args.report)
    else:
        m=None
        if args.sitl:
            import sys
            sys.path.insert(0,str(args.sitl.resolve().parent))
            m=runpy.run_path(str(args.sitl))
            for name in "connect_drone wait_until_healthy takeoff verify_hover start_offboard generate_square_waypoints fly_to_waypoint land".split():
                if not callable(m.get(name)):
                    parser.error("Missing helper: "+name)
            if list(m["generate_square_waypoints"]((0,0,-5),10))!=[(10,0,-5),(10,10,-5),(0,10,-5),(0,0,-5)]:
                parser.error("Unexpected waypoint layout")
        path=Path("experiments")/("square_" if m else "demo_")
        path.parent.mkdir(exist_ok=True)
        path=path.with_name(path.name+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".csv")
        print(path.resolve())
        try:
            with path.open("x",newline="",buffering=1) as f:
                log=Log(f)
                if m:
                    asyncio.run(fly(log,m))
                else:
                    demo(log)
        finally:
            report(path)
