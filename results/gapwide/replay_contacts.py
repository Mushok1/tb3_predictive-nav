import json,bisect,collections,math,re,sys
W=open('/home/ayan/turtlebot3_ws_test2/src/tb3_predictive_nav/worlds/arena_gaps_wide.world').read()
boxes=[]
for m in re.finditer(r'<model name="(\w+)">\s*(?:<static>\w+</static>\s*)?<pose>([^<]+)</pose>.*?<size>([^<]+)</size>',W,re.S):
    if m[1]!='arena_walls':
        p=list(map(float,m[2].split()));s=list(map(float,m[3].split()));boxes.append((m[1],p[0],p[1],s[0]/2,s[1]/2,p[5]))
print(boxes)
def load(s):
    ev=collections.defaultdict(list)
    for l in open(f'/tmp/tb3_quick_check/{s}.jsonl'):
        try:t,k,d=json.loads(l)
        except ValueError: continue
        ev[k].append((t,d))
    return ev,{k:[t for t,_ in v] for k,v in ev.items()}
def at(ev,T,k,t):
    i=bisect.bisect_right(T[k],t)-1; return ev[k][i][1] if i>=0 else None
def db(b,x,y):
    dx,dy=x-b[1],y-b[2];c,s=math.cos(-b[5]),math.sin(-b[5]);dx,dy=dx*c-dy*s,dx*s+dy*c
    return math.hypot(max(abs(dx)-b[3],0),max(abs(dy)-b[4],0))
def show(run,n,last,step):
    ev,T=load(run); G=[]
    for t,p in ev['plan']:
        if p and (not G or math.dist(G[-1][0],p[-1])>.35): G.append([p[-1],t])
    t0=G[n-1][1]; t1=G[n][1] if n<len(G) else ev['odom'][-1][0]
    # end of driving = before the respawn jump
    od=[(t,d) for t,d in ev['odom'] if t0-1<=t<=t1+1]
    for a,b in zip(od,od[1:]):
        if math.dist(a[1][:2],b[1][:2])>.3 and b[0]>t0+2: t1=a[0]; break
    print(f'--- {run} goal {n} {G[n-1][0]}, ended {t1-t0:.1f} s in')
    nx=0
    for t,d in od:
        if t<t1-last or t>t1 or t<nx: continue
        nx=t+step
        b=min(boxes,key=lambda b:db(b,*d[:2])); g=at(ev,T,'gt',t); c=min(math.dist(d[:2],q) for q in g)
        tr=[(round(k[0],2),round(k[1],2),round(k[5],2),round(k[6],2)) for k in at(ev,T,'trk',t) if math.hypot(k[0]-d[0],k[1]-d[1])<.8]
        print(f'{t-t0:5.1f}s at({d[0]:.2f},{d[1]:.2f},{math.degrees(d[2]):4.0f}) v{d[3]:5.2f} raw{at(ev,T,"raw",t)} cmd{at(ev,T,"cmd",t)} box {b[0]} {db(b,*d[:2]):.3f} cyl centre {c:.3f} tracks(x,y,speed,travel) {tr}')

import csv
for run in('fit2val_s707','fit2val_s808','oldval_s707','oldval_s808'):
    ev,T=load(run)
    # goals end with a respawn jump; match contacts by goal end position + elapsed time
    jumps=[a[0] for a,b in zip(ev['odom'],ev['odom'][1:]) if math.dist(a[1][:2],b[1][:2])>.25 or b[0]-a[0]>3]+[ev['odom'][-1][0]]
    rows=list(csv.DictReader(open(f'results/gapwide/{run}.csv')))
    for x in rows:
        if x['collision']!='True': continue
        g=(float(x['target_x']),float(x['target_y'])); el=float(x['elapsed_sec'])
        best=None
        for j in jumps:
            i=bisect.bisect_right(T['plan'],j-.2)-1
            if i<0 or not ev['plan'][i][1] or math.dist(ev['plan'][i][1][-1],g)>.35: continue
            d=at(ev,T,'odom',j); m=min(min(db(b,*d[:2]) for b in boxes),min(math.dist(d[:2],q) for q in at(ev,T,'gt',j))-.08)
            if best is None or m<best[0]: best=(m,j)
        if not best: print(run,x['goal_idx'],'not found'); continue
        t1=best[1]; print(f"--- {run} goal {x['goal_idx']} target {g} after {el}s; closest thing at end {best[0]:.3f}")
        for back in(3,2.5,2,1.5,1,.75,.5,.25,0):
            t=t1-back; d=at(ev,T,'odom',t); b=min(boxes,key=lambda b:db(b,*d[:2])); gt=at(ev,T,'gt',t); gp=at(ev,T,'gt',t-.6)
            k=min(range(len(gt)),key=lambda i:math.dist(d[:2],gt[i])); sp=math.dist(gt[k],gp[k])/.6
            tr=[(round(q[5],2),round(q[6],2)) for q in at(ev,T,'trk',t) if math.dist(q[:2],gt[k])<.25]
            wall=1.5-max(abs(d[0]),abs(d[1]))
            print(f'  -{back:4.2f}s at({d[0]:.2f},{d[1]:.2f},{math.degrees(d[2]):4.0f}) v{d[3]:5.2f} raw{at(ev,T,"raw",t)} cmd{at(ev,T,"cmd",t)} | {b[0]} {db(b,*d[:2]):.3f} wall {wall:.2f} | cyl centre {math.dist(d[:2],gt[k]):.3f} speed {sp:.2f} tracked(speed,travel) {tr}')
