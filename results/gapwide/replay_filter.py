import json,bisect,collections,math,sys,numpy as np
sys.path.insert(0,'/home/ayan/turtlebot3_ws_test2/src/tb3_predictive_nav')
from tb3_predictive_nav.predictive_safety_filter import *
ev=collections.defaultdict(list)
for l in open('/tmp/tb3_quick_check/rec_s505.jsonl'):
    try:t,k,d=json.loads(l)
    except ValueError: continue
    ev[k].append((t,d))
T={k:[t for t,_ in v] for k,v in ev.items()}
def at(k,t):
    i=bisect.bisect_right(T[k],t)-1; return ev[k][i][1] if i>=0 else None
# box row faces (world = odom frame)
B=[(-1.5,-.88),(-.48,.135),(.585,1.5)]
P=[]
for a,b in B:
    X=np.arange(a,b+.001,.01); P+=[(x,s) for x in X for s in(-.15,.15)]
    P+=[(e,y) for e in(a,b) for y in np.arange(-.15,.151,.01)]
P=np.array(P); clr=lambda x,y:float(np.min(np.hypot(P[:,0]-x,P[:,1]-y)))
m=[]
for t,p in ev['plan']:
    f=at('tf',t)
    if not f: continue
    X,Y,a=f; q=[((x-X)*math.cos(a)+(y-Y)*math.sin(a),-(x-X)*math.sin(a)+(y-Y)*math.cos(a)) for x,y in p]
    if any(u[1]*v[1]<0 for u,v in zip(q,q[1:])): m.append(min(clr(*u) for u in q if abs(u[1])<.35))
m=np.array(m); print('routes through a gap',len(m),'closest point to a box: median %.3f'%np.median(m),'| <0.162: %.0f%% | <0.14: %.0f%% | <0.125: %.0f%%'%tuple(100*np.mean(m<v) for v in(.162,.14,.125)))
gv,gw=build_candidate_grid(.18,-.16,1.6); dt=.145; TT=np.arange(1,11)*dt
hold=[]; 
for t,d in ev['odom']:
    n=at('raw',t)
    if n and n[0]>.05 and abs(d[3])<.03 and abs(d[1])<.45: hold.append((d,n))
print('held at a gap: samples',len(hold),'| distance to box now: median %.3f, min %.3f'%(np.median([clr(*d[:2]) for d,_ in hold]),min(clr(*d[:2]) for d,_ in hold)))
lead=[min(clr(d[0]+n[0]*s*math.cos(d[2]+n[1]*s/2),d[1]+n[0]*s*math.sin(d[2]+n[1]*s/2)) for s in TT[:4]) for d,n in hold]
print("distance Nav2's command would reach within 0.58 s: 10%% %.3f, median %.3f, 90%% %.3f"%tuple(np.percentile(lead,(10,50,90))))
for sd in(.162,.15,.14,.13):
    o=[select_safe_velocity(n[0],n[1],d[0],d[1],d[2],[],P,gv,gw,TT,4,.165,sd,.12) for d,n in hold]
    print(f'filter wall distance {sd}: passes Nav2 command {np.mean([not x[2] for x in o]):.0%}, output speed >0.05 in {np.mean([x[0]>.05 for x in o]):.0%}, output turns >0.25 in {np.mean([abs(x[1])>.25 for x in o]):.0%}')
# parked near goal
s=[(d,at('plan',t)[-1],at('tf',t)) for t,d in ev['odom'] if at('plan',t) and at('tf',t) and abs(d[3])<.03 and abs(d[4])<.1]
c=collections.Counter()
for d,g,f in s:
    x=f[0]+d[0]*math.cos(f[2])-d[1]*math.sin(f[2]); y=f[1]+d[0]*math.sin(f[2])+d[1]*math.cos(f[2]); D=math.dist((x,y),g)
    if D<.35: c[(tuple(g),round(D,2),round(math.degrees(math.atan2(g[1]-y,g[0]-x)-d[2]-f[2])))]+=1
print('parked near goal (goal, distance, direction of goal relative to heading): samples',c.most_common(6))
