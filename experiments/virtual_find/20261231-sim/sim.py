# 커버리지 탐색 경로에서 가상 물건이 발견되는지 비교한 시뮬레이션이다. 실물 주행 결과가 아니다.
# 실행: TRACE_COV=<feat/coverage-exploration 체크아웃> ORD=0 python3 sim.py (ORD는 0~3, 탐색 순서)
import sys,random,math,yaml,itertools
import os; from pathlib import Path; R=str(Path(__file__).resolve().parents[3]); S=os.environ['TRACE_COV']
sys.path[:0]=[R+'/experiments/virtual_find',S+'/ros2_ws/src/trace_navigation']
sys.dont_write_bytecode=True
import numpy as np, inspect, virtual_find as v
from nav_msgs.msg import OccupancyGrid
from trace_navigation.coverage_grid import CoverageGrid
f=v.FloorMap(v.BRINGUP/'maps/map.yaml'); d=yaml.safe_load(open(v.BRINGUP/'config/zones.yaml'))
Z={z['zone_id']:z for z in d['zones']}
m=OccupancyGrid(); m.info.resolution=f.res; m.info.height,m.info.width=f.free.shape
m.info.origin.position.x=f.ox; m.info.origin.position.y=f.oy; m.info.origin.orientation.w=1.0
m.data=[0 if c else 100 for c in f.free.flatten()]

def views():
    g=CoverageGrid.from_occupancy_grid(m,d)
    P={'robot1':(-0.714,-0.026,0.),'robot2':(-0.605,-1.14,0.)};L={'robot1':'','robot2':''};out=[];idle=0
    while idle<4 and len(out)<200:
        for n in P:
            o={k:p for k,p in P.items() if k!=n}
            b,L[n]=g.select_next_batch(n,P[n],o,[],L[n],0.)
            if not b: idle+=1; continue
            idle=0
            for x,y,yaw,z in b:
                P[n]=(x,y,yaw); out.append((n,P[n])); g.mark_visible(x,y,yaw,2.0)
    return out,g.coverage_ratio()
import os
starts=int(os.environ['ORD']); base=views
if starts:
    # 출발 순서가 달라도 같은지 보기 위해 우선 구역을 바꾼다
    pr=[['zone_b'],['zone_c','zone_b'],['zone_a','zone_b']][starts-1]
    orig=CoverageGrid.select_next_batch
    def s(self,n,p,o,prio,l='',now=0.,*a,**k): return orig(self,n,p,o,pr,l,now,*a,**k)
    CoverageGrid.select_next_batch=s
o,c=views(); print('순서',starts,'coverage %.2f'%c)
class Pick:
    def choice(self,a): self.a=a; return a[0]
items={}
for z in Z:
    p=Pick(); v.hide_item(f,Z[z],p); items[z]=random.Random(0).sample(p.a,min(60,len(p.a)))
for gap in (0.8,0.6,0.0):
    v.GUIDE_GAP_M=gap; r={}
    for z in Z:
        df=v.xy(Z[z]['safe_arrival_pose']); r[z]='%d/%d'%(sum(any(v.can_see(f,p,it,df) for n,p in o) for it in items[z]),len(items[z]))
    print(' 이격',gap,r)
print([(n[-1],round(p[0],2),round(p[1],2),round(math.degrees(p[2]))) for n,p in o if p[1]>2.3 and p[0]>-1.2])
