"""동일한 도형 목록에서 SVG와 편집 가능한 diagrams.net XML을 생성합니다."""
from pathlib import Path
from xml.etree.ElementTree import Element,SubElement as add,tostring
from html import escape
out=Path('dist/TRACE_00_Wireframe')
doc=Element('mxfile',host='app.diagrams.net')
graph=add(add(doc,'diagram',name='TRACE UI Mock-up',id='trace-ui'),'mxGraphModel',page='1',pageWidth='1600',pageHeight='1000',grid='1',gridSize='10')
root=add(graph,'root');add(root,'mxCell',id='0');add(root,'mxCell',id='1',parent='0')
ink='#20252b';light='#f1f3f5';white='#ffffff'
svg=['''<svg xmlns="http://www.w3.org/2000/svg" width="1600" height="1000" viewBox="0 0 1600 1000" font-family="Noto Sans CJK KR,Malgun Gothic,sans-serif"><title>TRACE 고객용 및 직원용 화면 연결도</title><defs><pattern id="grid" width="20" height="20" patternUnits="userSpaceOnUse"><path d="M20 0H0V20" fill="none" stroke="#dfe3e7" stroke-width="1"/></pattern></defs><rect width="1600" height="1000" fill="white"/><rect width="1600" height="1000" fill="url(#grid)"/>''']
def cell(x,y,w,h,t='',sz=17,fill=white,bold=False,shape='rect',left=False):
 stroke='none' if shape=='label' else ink
 st='shape='+('cylinder3;size=13' if shape=='cyl' else 'rectangle')+f';rounded=0;fillColor={fill};strokeColor={stroke};strokeWidth=1.5;fontColor={ink};fontSize={sz};fontFamily=Noto Sans CJK KR;fontStyle={int(bold)};verticalAlign=middle;align='+('left;spacingLeft=10;' if left else 'center;')
 c=add(root,'mxCell',id=str(len(root)),parent='1',vertex='1',style=st,value=t)
 add(c,'mxGeometry',x=str(x),y=str(y),width=str(w),height=str(h),**{'as':'geometry'})
 if shape=='cyl':
  svg.append(f'<path d="M{x} {y+13}a{w/2} 13 0 0 1 {w} 0v{h-26}a{w/2} 13 0 0 1 -{w} 0Z M{x} {y+13}a{w/2} 13 0 0 0 {w} 0" stroke="{ink}" stroke-width="1.8" fill="white"/>')
 else: svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
 lines=t.split('\n')
 for i,line in enumerate(lines):
  if line:svg.append(f'<text x="{x+10 if left else x+w/2}" y="{y+h/2+sz*.34+(i-(len(lines)-1)/2)*(sz+9)+(6 if shape=="cyl" else 0)}" font-size="{sz}" font-weight="{700 if bold else 400}" text-anchor="{"start" if left else "middle"}" fill="{ink}">{escape(line)}</text>')
def label(x,y,w,t,sz=17,b=False):cell(x,y,w,32,t,sz,'none',b,'label')
def line(x,y,u,v,both=False,dash=False,head=True):
 st=f'edgeStyle=none;strokeColor={ink};strokeWidth=1.7;dashed={int(dash)};startArrow={"block" if both else "none"};endArrow={"block" if head else "none"};'
 g=add(add(root,'mxCell',id=str(len(root)),parent='1',edge='1',style=st),'mxGeometry',relative='1',**{'as':'geometry'})
 for i,j,k in [(x,y,'sourcePoint'),(u,v,'targetPoint')]:add(g,'mxPoint',x=str(i),y=str(j),**{'as':k})
 svg.append(f'<path d="M{x} {y}L{u} {v}" stroke="{ink}" stroke-width="1.7" stroke-dasharray="{"7 5" if dash else "none"}"/>')
 def tip(a,b,c,d):
  angle=90 if d>b else -90 if d<b else 0 if c>a else 180
  svg.append(f'<path d="M0 0L-11 5V-5Z" transform="translate({c} {d}) rotate({angle})" fill="{ink}"/>')
 if head:tip(x,y,u,v)
 if both:tip(u,v,x,y)
cell(32,28,550,52,'TRACE   /   UI Mock-up',30,'none',True,'label',True)
cell(34,82,510,36,'고객용·직원용 화면 전환과 데이터 흐름',20,'none',False,'label',True)
label(1200,38,350,'P3-05   ·   P3-06   ·   P3-07',19,True)
line(1220,102,1290,102);label(1295,86,90,'현재');line(1400,102,1470,102,dash=True);label(1472,86,90,'설계안')
cell(687,22,226,82,'SQLite DB  ·  8개 테이블',17,white,True,'cyl')
line(800,104,800,160,True,True);label(811,115,169,'저장·조회 예정',16)
cell(230,160,1140,62,'현재 HTML 메모리     /     items  습득물·후보 상태        +        reports  미발견 신고',20,white,True)
for x,title,action in [(36,'UserView   /   고객용','후보 조회 · 응답 · 신고'),(876,'StaffView   /   직원용','습득물 등록 · 현황 조회')]:
 cell(x,312,688,566)
 cell(x,312,688,56,title,21,light,True,'rect',True)
 line(x+420,222,x+420,312,True)
 label(x+430,248,240,action,17)
 cell(x+523,325,149,30,'한국어   ▾',16)
 cell(x+20,388,103,38,'고객용',17,light if x==36 else white,x==36)
 cell(x+123,388,103,38,'직원용',17,light if x==876 else white,x==876)
label(464,391,250,'화면 언어 6개',16);label(1290,391,250,'화면 언어 2개',16)
line(724,407,876,407,True);label(726,367,148,'탭 전환',17,True)
label(726,418,148,'입력 유지',15)
def group(x,w,t):cell(x,450,w,399);cell(x,450,w,42,t,18,light,True)
group(56,288,'분실물 찾기')
group(411,293,'후보 확인 팝업')
for y,h,t in [(508,63,'물품 설명  ·  50자 이내'),(584,48,'분실 장소 입력 / 선택'),(645,48,'분실 날짜 · 시각'),(706,49,'국가번호 · 연락처 (선택)')]:cell(72,y,256,h,t)
cell(72,777,256,52,'분실물 찾기',18,light,True)
line(344,650,411,650);label(346,609,63,'후보',15)
cell(426,508,262,81,'물품 사진   /   후보 목록')
cell(426,603,262,94,'발견 위치 · 이동 경로\n예시 평면도')
cell(426,711,171,44,'현재 위치',16);cell(597,711,91,44,'길 안내',16,light)
cell(426,777,125,52,'아니요');cell(563,777,125,52,'맞아요',18,light,True)
group(896,258,'습득물 수동 등록')
for i,t in enumerate(['물품명 · 특징','습득 장소 · 일시','소속 · 수령 장소','사진 첨부 / 미리보기']):cell(910,508+i*65,230,50,t,16)
cell(910,777,230,52,'습득물 등록',18,light,True)
cell(1214,450,330,164,'공항 지도  ·  예시 경로\n\n로봇 1   ·   로봇 2',18)
cell(1214,635,330,133)
cell(1214,635,330,42,'유실물 현황  /  상태 필터',17,light,True)
cell(1228,692,136,61,'물품 목록',16);cell(1377,692,153,61,'사진 썸네일',16)
line(1154,718,1214,718);label(1154,681,60,'등록',15)
cell(1214,789,330,60,'미발견 신고 · 접수번호')
cell(36,906,1528,65,'실선은 같은 페이지에서의 동작입니다. 새로고침하거나 언어별 HTML을 새로 열면 입력한 데이터가 초기화됩니다.',19,white,False)
svg.append('</svg>')
out.with_suffix('.svg').write_text(''.join(svg))
out.with_suffix('.drawio').write_bytes(tostring(doc,encoding='utf-8',xml_declaration=True))
