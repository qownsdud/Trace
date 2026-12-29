# bt_navigator.log에서 목표별 결과를 뽑아 CSV로 저장한다. 실행: python3 summarize.py goals.csv
import re,glob,math,csv,sys,datetime
L=open('bt_navigator.log').read().splitlines();R=[];cur=None
for x in L:
    t=re.search(r'\[(\d+\.\d+)\]',x);t=float(t[1]) if t else None
    m=re.search(r'location \((\S+), (\S+)\) to \((\S+), (\S+)\)',x)
    if m:
        if cur: R.append(cur+['다음 목표로 교체됨 또는 결과 없음',''])
        cur=[t]+[float(v) for v in m.groups()]
    elif cur and re.search(r'Goal (succeeded|failed|canceled|aborted)',x,re.I): R.append(cur+[re.search(r'Goal (\w+)',x)[1],round(t-cur[0],1)]);cur=None
if cur:R.append(cur+['결과 없음',''])
w=csv.writer(open(sys.argv[1],'w'));w.writerow(['번호','시작(KST)','출발x_m','출발y_m','목표x_m','목표y_m','직선거리_m','결과','소요_초'])
for i,r in enumerate(R,1):
    o=[i,datetime.datetime.fromtimestamp(r[0]).strftime('%H:%M:%S'),*r[1:5],round(math.hypot(r[3]-r[1],r[4]-r[2]),2),r[5],r[6]];w.writerow(o);print(*o)
