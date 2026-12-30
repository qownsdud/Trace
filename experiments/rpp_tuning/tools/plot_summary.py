"""SUMMARY.md의 전후 속도 그림을 만든다. 실행: rpp_tuning 폴더에서 /usr/bin/python3 tools/plot_summary.py"""
import csv, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, sys
plt.rcParams.update({'font.family':'NanumSquareRound','axes.unicode_minus':False,'font.size':12})
b='20261230-180140-sim/route_1to6-'; f,ax=plt.subplots(2,1,figsize=(10,5.6),sharex=True,sharey=True)
for a,k,c,t in ((ax[0],'A','#8a8a8a','바꾸기 전: 코너에서 느려졌다 빨라지기를 반복'),(ax[1],'E','#257de0','바꾼 뒤: 거의 일정한 속도')):
    rows=list(csv.DictReader(open(b+k+'/timeseries.csv',encoding='utf-8-sig')))
    d=next(csv.DictReader(open(b+k+'/drives.csv',encoding='utf-8-sig')))
    key=[x for x in rows[0] if x in('v_odom','실제속도','odom_v')] or [x for x in rows[0] if 'odom' in x]
    tk=list(rows[0])[0]; v=[(float(r[tk]),float(r[key[0]])) for r in rows if r[key[0]] not in('','nan')]
    s=next(x for x,y in v if y>.01); a.plot([x-s for x,_ in v if -1<x-s<20],[y for x,y in v if -1<x-s<20],color=c,lw=2)
    a.set_title(t,loc='left',fontsize=13); a.set_ylabel('속도 (m/s)'); a.set_ylim(0,.3); a.grid(alpha=.25); a.spines[['top','right']].set_visible(False); print(k,tk,key,d['시간_s'])
ax[1].set_xlabel('출발한 뒤 시간 (s)'); f.suptitle('1번 → 6번 주행 속도 (가상 시험)',x=.01,ha='left'); f.tight_layout(); f.savefig('speed_before_after.png',dpi=120)
