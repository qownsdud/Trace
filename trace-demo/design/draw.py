# 실행: trace-demo에서 node design/extract.cjs && /usr/bin/python3 design/draw.py
from pathlib import Path
import cairo,gi,json,re
from html import escape
gi.require_version('Rsvg','2.0')
from gi.repository import Rsvg
a=json.loads(Path('design/assets.json').read_text())
out=Path('dist')
blue='#205af3'; navy='#122540';slate='#52647d';edge='#d6e0ec';bg='#f2f6fb';white='#fff';mint='#077d71';pale='#e8f0ff';green='#e0f6ef';gold='#915011';cream='#fff1db'
pdf=cairo.PDFSurface(str(out/'TRACE_UI_Design.pdf'),1152,720)
pdf.set_metadata(cairo.PDF_METADATA_TITLE,'TRACE · 공항 유실물 탐색 UI와 시스템 설계')
def put(v):s.append(v)
def box(x,y,w,h,f=white,r=14,b='none'):
 put(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{f}" rx="{r}" stroke="{b}" stroke-width="1.5"/>')
def text(x,y,t,z=21,c=navy,b=0,m='start'):
 put(f'<text x="{x}" y="{y}" font-size="{z}" fill="{c}" font-weight="{700 if b else 400}" text-anchor="{m}">{escape(t)}</text>')
def center(x,y,t,z=20,c=navy,b=1):text(x,y,t,z,c,b,'middle')
def btn(x,y,w,t,f=blue,c=white,h=50,z=20):
 box(x,y,w,h,f,11,edge if f==white else 'none');center(x+w/2,y+h/2+z*.34,t,z,c)
def field(x,y,w,t,h=50):
 box(x,y,w,h,white,10,edge);text(x+17,y+32,t,19)
def tag(x,y,w,t,f=pale,c=blue):btn(x,y,w,t,f,c,34,16)
def dot(x,y,c):put(f'<circle cx="{x}" cy="{y}" r="7" fill="{c}"/>')
def begin(num,title,sub):
 global s
 s=['<svg xmlns="http://www.w3.org/2000/svg" width="1600" height="1000" viewBox="0 0 1600 1000" font-family="Noto Sans CJK KR,Malgun Gothic,sans-serif"><title>'+title+'</title>']
 box(0,0,1600,1000,bg,0)
 box(0,0,1600,8,blue,0)
 put('<g transform="translate(60 37)"><rect width="35" height="35" rx="10" fill="#205af3"/><path fill="white" d="M5 17 30 6 19 31l-3-10 8-9-10 7z"/></g>')
 text(106,65,'TRACE',27,blue,1);text(228,63,'공항 유실물 탐색     /     '+sub,18,slate,1)
 text(60,127,title,39,navy,1);text(1540,66,'UI DESIGN     /     0'+str(num+1)+'   OF   09',17,slate,1,'end')
def finish(name,note):
 box(60,940,1480,1,edge,0);text(60,976,note,18,slate);text(1540,976,'TRACE   ·   42030bb',16,slate,1,'end')
 put('</svg>')
 raw=''.join(s);(out/(name+'.svg')).write_text(raw)
 doc=Rsvg.Handle.new_from_data(raw.encode())
 viewport=Rsvg.Rectangle();viewport.width=1600;viewport.height=1000
 ctx=cairo.Context(pdf);ctx.scale(.72,.72);doc.render_document(ctx,viewport);pdf.show_page()
def icon(i,x,y,w):
 box(x,y,w,w,bg,10)
 put(f'<g transform="translate({x} {y}) scale({w/50})">'+a['icons'][i].split('>',1)[1].split('</svg>')[0]+'</g>')
def floor(key,x,y,w):
 h=w*380/820;box(x,y,w,h,'#edf2f8',10)
 put(f'<svg x="{x}" y="{y}" width="{w}" height="{h}" viewBox="0 0 820 380" overflow="hidden">'+a[key]+'</svg>')
def panel(x,y,w,h):box(x,y,w,h,white,19,edge)
# 첫 페이지는 별도 편집 가능한 흑백 화면 연결도입니다.
import wire
doc=Rsvg.Handle.new_from_file(str(out/'TRACE_00_Wireframe.svg'))
view=Rsvg.Rectangle();view.width=1600;view.height=1000
ctx=cairo.Context(pdf);ctx.scale(.72,.72);doc.render_document(ctx,view);pdf.show_page()
begin(1,'고객이 물건을 신고하고 발견 위치를 확인하는 과정','UI MOCK-UP    ·    고객용')
tag(60,158,139,'분실 신고');tag(760,158,168,'발견 후보 팝업')
panel(60,206,652,710);panel(760,206,780,710)
text(98,264,'분실물 찾기',30,navy,1);text(98,301,'물건의 특징과 마지막으로 본 장소를 알려주세요.',19,slate)
text(98,356,'어떤 물건을 잃어버리셨나요?',20,navy,1);tag(359,331,32,'?')
field(98,372,576,'검은색 백팩',98);text(653,454,'6 / 50자',16,slate,0,'end')
text(98,515,'분실 장소',19,navy,1);field(98,530,576,'A구역 대기실')
for x,w,t in [(98,154,'중앙 안내 데스크'),(261,137,'A구역 대기실'),(407,137,'B구역 대기실'),(553,89,'출입구')]:tag(x,592,w,t,pale if x==261 else bg,blue if x==261 else slate)
for x,t,v in [(98,'분실 날짜','2026 년 12 월 29 일'),(394,'분실 시간  (대략)','오후  02 : 10')]:
 text(x,670,t,19,navy,1);field(x,683,280,v)
text(98,774,'연락처  (선택)',19,navy,1);field(98,787,208,'대한민국  +82  ▾');field(318,787,356,'010-1234-5678')
btn(98,852,576,'분실물 찾기',h=48)
text(792,256,'비슷한 물건을 발견했어요',27,navy,1)
icon(0,792,278,74);text(888,305,'검은색 백팩',22,navy,1);text(888,338,'A구역 대기실  ·  2026-12-29 14:32',18,slate);tag(1374,282,130,'후보 1 / 1')
floor('route',792,365,716)
for x,c,t in [(803,blue,'내 위치'),(923,'#ed3928','목적지')]:dot(x,726,c);text(x+16,732,t,17,slate)
text(1505,732,'제1터미널 1F  ·  예시 지도',17,slate,0,'end')
text(792,776,'현재 위치',18,navy,1);field(902,744,451,'출입구');btn(1363,744,145,'길 안내')
text(792,825,'찾으시는 물건이 맞나요?',19,navy,1);text(1506,825,'입력 내용 수정',17,blue,1,'end')
btn(792,846,345,'아니요',white,slate);btn(1151,846,357,'맞아요')
finish('TRACE_01_Customer','출발지는 직접 입력하거나 지도를 눌러 지정합니다. 고객용 화면은 한국어·영어·중국어·일본어·프랑스어·스페인어를 지원합니다.')
begin(2,'직원이 습득물을 등록하고 탐색 현황을 확인하는 화면','UI MOCK-UP    ·    직원용')
tag(1305,100,235,'예시 DB 언어     한국어  ▾')
panel(60,164,465,752);panel(550,164,990,437)
text(89,212,'습득물 수동 등록',25,navy,1)
for i,(t,v) in enumerate([('물품명 및 특징','빨간색 접이식 우산'),('습득 장소','B구역 카페 앞'),('습득 일시','2026-12-29   14:45'),('등록자 소속','제1터미널 카페 B'),('보관 및 수령 장소','중앙 안내 데스크')]):
 y=260+i*97;text(90,y,t,18,navy,1);field(90,y+12,405,v)
text(90,751,'습득물 사진  (선택)',18,navy,1);btn(90,765,144,'파일 선택',white,slate,42,17);text(250,792,'JPEG, PNG, WebP ≤ 10 MB',15,slate)
btn(90,836,405,'습득물 등록',h=55)
text(581,209,'공항 지도',25,navy,1);tag(1367,181,145,'제1터미널 · 1F')
floor('staff',695,221,700)
for x,c,t in [(792,blue,'로봇 1'),(939,'#00a58b','로봇 2'),(1086,'#8496b2','탐색 경로')]:dot(x,570,c);text(x+16,576,t,18,slate)
panel(550,618,990,298)
text(580,663,'유실물 현황',24,navy,1);text(733,662,'5건',19,blue,1);tag(1370,635,140,'전체 상태   ▾')
box(551,679,988,40,bg,0)
xs=[578,813,1003,1150,1280,1390]
for x,t in zip(xs,['물품명','발견 위치','발견 주체','발견 시간','보관 장소','상태']):text(x,706,t,16,slate,1)
for i,v in enumerate([['검은색 백팩','A구역 대기실','로봇 1','14:32','현장'],['흰색 무선 이어폰','중앙 안내 데스크','로봇 2','14:18','현장'],['갈색 지갑','B구역 대기실','로봇 2','13:54','현장']]):
 y=755+i*60;icon(i,578,y-27,40)
 for j,t in enumerate(v):text(xs[j]+(50 if not j else 0),y,t,17,navy,j==0)
 tag(1390,y-23,110,'일치 확인' if i==1 else '확인 대기',green if i==1 else cream,mint if i==1 else gold)
finish('TRACE_02_Staff','직원용 화면은 한국어와 영어를 지원합니다. 표는 예시 5건 중 3건을 발췌했으며 실제 화면 하단에서 미발견 신고도 확인할 수 있습니다.')
def arrow(points,c='#637993',dash=False):
 x,y=points[-1];u,v=points[-2];angle=0 if x>u else 180 if x<u else 90 if y>v else -90
 d=' stroke-dasharray="9 7"' if dash else ''
 put('<polyline points="'+' '.join(f'{i},{j}' for i,j in points)+f'" stroke="{c}" stroke-width="3" fill="none" stroke-linejoin="round"{d}/>')
 put(f'<path d="M0 0L-12 -6V6Z" transform="translate({x} {y}) rotate({angle})" fill="{c}"/>')
def node(x,y,w,t,ds,f=white,c=navy,h=104):
 box(x,y,w,h,f,14,edge if f==white else 'none')
 center(x+w/2,y+39,t,22,c)
 for j,d in enumerate(ds.split('|')):center(x+w/2,y+74+29*j,d,18,slate if f==white else c,0)
begin(3,'분실 신고부터 후보 확인까지의 화면 흐름','WEBPAGE    ·    화면 흐름')
tag(60,161,155,'신고서 검사');tag(612,161,155,'후보 검색');tag(1160,161,164,'사용자 선택')
for x in [60,612,1160]:box(x,208,380,2,edge,0)
node(60,240,380,'분실 정보 입력','설명 · 장소 · 시각 · 선택 연락처')
node(60,425,380,'입력값이 유효한가요?','공백 · 미래 시각 · 전화번호 등 검사',pale,blue)
node(60,624,380,'해당 항목 수정','입력값을 유지하고 오류 사유 표시',cream,gold)
arrow([(250,344),(250,425)]);arrow([(250,529),(250,624)]);text(266,583,'아니요',17,slate,1)
arrow([(60,676),(30,676),(30,292),(60,292)])
arrow([(440,477),(526,477),(526,292),(612,292)]);tag(500,357,53,'예')
node(612,240,380,'물품 특징을 인식했나요?','종류 · 색상 · 브랜드 · 세부 유형',pale,blue)
node(1160,240,380,'설명 보완 또는 신규 신고','보완하면 신고서로 복귀합니다.',cream,gold)
arrow([(992,292),(1160,292)]);center(1076,277,'아니요',17,slate)
arrow([(802,344),(802,425)]);text(818,391,'예',17,blue,1)
node(612,425,380,'미확인 물품 비교','속성이 충돌하면 제외합니다.|동점이면 장소와 시각을 반영합니다.',h=132)
node(1160,425,380,'미발견 신고 접수','중복 검사 후 접수번호 표시|현재 페이지에서만 유지됩니다.',green,mint,132)
arrow([(1350,344),(1350,425)]);text(1365,391,'검색 없이 신고',17,slate,1)
arrow([(802,557),(802,624)])
node(612,624,380,'남은 후보가 있나요?','거절한 물건은 이번 검색에서 제외',pale,blue)
arrow([(992,676),(1042,676),(1042,490),(1160,490)]);center(1100,475,'없음',17,slate)
node(1160,624,380,'사진과 위치 확인','후보 전환 · 출발지 선택 · 길 안내')
arrow([(992,704),(1160,704)]);center(1076,730,'있음',17,blue)
arrow([(1270,624),(1270,588),(940,588),(940,624)])
box(1031,581,22,14,white,0);box(1031,586.5,22,3,'#637993',0);box(1080,573,119,30,bg,4);center(1140,595,'아니요',17,slate)
arrow([(1350,728),(1350,812)],mint);text(1366,778,'맞아요',17,mint,1)
node(1160,812,380,'일치 확인 처리','확인한 물품을 이후 검색에서 제외',green,mint)
box(60,812,932,104,navy,14)
text(90,852,'확인 팝업에서 ESC 또는 ‘입력 내용 수정’을 선택하면',21,white,1)
text(90,889,'후보를 거절하거나 신고를 접수하지 않고 기존 입력 화면으로 돌아갑니다.',19,'#dae7ff')
finish('TRACE_03_Flow','현재 시안에서는 고객의 응답으로 일치 상태가 바뀝니다. 소유권 확인과 실제 인계 완료 절차는 구현되지 않았습니다.')
begin(4,'웹 UI의 데이터 처리 구조와 향후 연동 범위','WEBPAGE    ·    시스템 구조')
tag(60,158,240,'현재 구현   /   브라우저 내부')
tag(1138,158,402,'저장소 설계   /   아직 연결되지 않은 기능',cream,gold)
box(60,212,953,692,white,22,edge)
box(1138,212,402,692,'#fffaf3',22,'#eddcc2')
text(95,261,'HTML 화면',22,navy,1);text(974,259,'index · en · zh · ja · fr · es',18,slate,0,'end')
node(94,286,417,'고객 화면  ·  6개 언어','분실 신고 · 후보 선택 · 길 안내',pale,blue)
node(559,286,417,'직원 화면  ·  2개 언어','습득물 등록 · 사진 첨부 · 현황 조회',green,mint)
arrow([(302,390),(302,451)],blue);arrow([(767,390),(767,451)],mint);box(302,419,465,3,'#637993',0)
node(94,451,417,'규칙 기반 검색','다국어 속성 사전과 설명 비교|후보 정렬 및 중복 신고 검사',bg,navy,132)
node(559,451,417,'예시 지도와 보행 경로','SVG 평면도와 고정 통로 사용|출발지에서 목적지까지 최단 경로 계산',bg,navy,132)
arrow([(302,583),(302,648)]);arrow([(767,648),(767,583)])
box(94,648,882,146,navy,15)
text(122,690,'현재 페이지의 메모리',23,white,1)
text(122,730,'items     예시 물품 5건 · 직원 등록 물품 · 사진 · 발견 위치 · 확인 상태',19,'#d9e7ff')
text(122,765,'reports   미발견 신고 · 연락처 · 임시 접수번호',19,'#d9e7ff')
text(98,843,'새로고침하거나 다른 언어의 HTML로 이동하면 등록 내역이 초기화됩니다.',19,navy,1)
text(98,875,'페이지 안에서 고객용과 직원용 탭을 바꾸면 입력한 데이터가 유지됩니다.',18,slate)
node(1159,273,360,'Gateway','REST 요청 및 WebSocket|/trace_gateway_node',white,navy,133)
arrow([(1013,340),(1159,340)],gold,True);center(1085,321,'미연동',16,gold)
arrow([(1339,406),(1339,477)],gold,True)
node(1159,477,360,'ROS 2 중앙 노드','미션 관리 · 물품 탐지|주행 제어 · 상태 감시',white,navy,133)
arrow([(1339,610),(1339,680)],gold,True)
node(1159,680,360,'TurtleBot 4 두 대','카메라 영상 · 위치 추정|공통 map 좌표계',white,navy,133)
center(1339,860,'설정 예시   ·   ROS Domain ID 6',17,gold)
finish('TRACE_04_Architecture','추가 검토 항목   /   직원 로그인 · 소유자 인증 · 영구 DB · 문자 알림 · 실제 인계 관리')
begin(5,'웹페이지 시연과 검토 순서','WEBPAGE    ·    실행 가이드')
for i,(title,url,steps) in enumerate([
 ('고객용','index.html',[('분실물 찾기','검은색 백팩을 입력하고 A구역 대기실을 선택합니다.','현재 또는 과거 시각을 넣고 검색합니다.'),('후보와 경로 확인','후보 팝업에서 출입구를 선택해 파란 경로를 확인합니다.','ESC로 돌아가면 접수 없이 설명을 수정할 수 있습니다.'),('검색어 미인식','!!야 를 입력하면 후보 대신 설명 보완 창이 열립니다.','검색 없이 신고하면 임시 접수번호가 표시됩니다.')]),
 ('직원용','index.html#staff',[('습득물 수동 등록','빨간색 우산, B구역 카페 앞, 습득 일시, 소속과','수령지인 중앙 안내 데스크를 입력합니다.'),('목록과 미발견 신고 확인','등록한 우산과 미발견 신고를 확인합니다.','같은 페이지에서 고객용 탭을 눌러 우산을 검색합니다.'),('다국어 비교','예시 DB 언어를 영어로 바꾸고 고객용 탭을 누릅니다.','검은색 지갑을 검색해 Black wallet과의 매칭을 확인합니다.')])]):
 x=60+752*i;panel(x,176,728,565)
 tag(x+30,204,122,title,green if i else pale,mint if i else blue)
 text(x+698,229,url,20,slate,1,'end')
 for j,(h,l,k) in enumerate(steps):
  y=300+j*145
  box(x+30,y-33,668,1,edge,0)
  center(x+56,y+18,str(j+1).zfill(2),24,mint if i else blue)
  text(x+105,y+18,h,23,navy,1);text(x+105,y+56,l,19,slate);text(x+105,y+87,k,19,slate)
box(60,766,1480,145,navy,18)
text(92,812,'시연할 때는 한 탭에서 고객용과 직원용을 전환하세요.',24,white,1)
text(92,855,'별도 HTML을 열거나 새로고침하면 메모리가 초기화됩니다. 사용자 정보는 예시만 입력하세요.',20,'#dbe6ff')
text(92,888,'한국어 index.html     /     영어 en.html     /     중국어 zh.html     /     일본어 ja.html     /     프랑스어 fr.html     /     스페인어 es.html',17,'#dbe6ff')
finish('TRACE_05_Webpage','시연 시작 파일   ·   TRACE_Review.html        /        브라우저에서 열 수 있는 오프라인 시안입니다.')
begin(6,'화면 동작과 Gateway 통신 규격','WEBPAGE    ·    P3-05 / 06 / 07')
tag(1270,99,270,'저장소 규격  ·  실제 연결 전',cream,gold)
panel(60,174,1480,580)
xs=[88,330,785,1210]
for x,v in zip(xs,['화면 동작','웹 인터페이스','요청 또는 수신 데이터','Gateway 연결 대상']):text(x,215,v,19,blue,1)
for i,values in enumerate([
 ('대기 지점 조회','GET   /api/zones','zones · user_wait_zones','zones.yaml'),
 ('검색어 정규화','POST   /api/prompts/normalize','query_text → normalized_prompt','/trace/normalize_prompt'),
 ('미션 시작','POST   /api/missions','query_text · search_prompt|user_wait_zone_id → mission_id','/trace/start_mission'),
 ('후보 사진','GET   /snapshots/{mission_id}/{filename}','image_uri → JPEG','runtime/snapshots/'),
 ('수락 또는 거절','POST   /api/candidates/{id}/decision','mission_id · decision · staff_approved','/trace/submit_decision'),
 ('출발 확인 및 직원 제어','POST   /api/missions/{id}/control','CONFIRM_DEPARTURE · STAFF_APPROVE|RESUME · ABORT · CLOSE','/trace/control_mission'),
 ('미션 및 건전성 수신','WS   /ws/status','MissionStatus · system_health[]','/trace/mission_status|/trace/system_health')]):
 y=238+72*i
 box(82,y,1436,1,edge,0)
 for j,(x,v) in enumerate(zip(xs,values)):
  lines=v.split('|')
  for n,line in enumerate(lines):text(x,y+43-13*(len(lines)-1)+n*26,line,17 if j else 18,navy if j!=2 else slate,j==0)
box(60,783,1480,128,pale,15)
text(91,826,'통합 시점의 기준',22,blue,1)
text(91,865,'화면은 명령을 보내고 Coordinator가 발행한 최신 상태를 표시합니다. 요청 성공만으로 다음 미션 상태를 결정하지 않습니다.',20)
text(91,895,'현재 HTML의 후보 결정과 지도 경로는 로컬 시연용입니다. 직원 수동 등록과 연락처 저장 API는 별도 합의가 필요합니다.',18,slate)
finish('TRACE_06_Mapping','근거   ·   docs/03_high_level_design.md  §6–7    /    docs/04_detailed_design.md    /    trace_ui/README.md')
begin(7,'신고·탐색 미션·습득물의 관계','DB TABLES    ·    SQLite 논리 설계')
tag(1260,98,280,'설계안  ·  웹페이지 미연동',cream,gold)
def table(x,y,w,title,ko,fields,col=blue):
 box(x,y,w,72+len(fields)*30,white,14,edge)
 box(x,y,w,56,col,12)
 text(x+18,y+36,title,22,white,1);text(x+w-17,y+36,ko,16,white,1,'end')
 for i,(k,f,t) in enumerate(fields):
  yy=y+84+i*30
  text(x+17,yy,k,15,col,1);text(x+80,yy,f,18,navy,k!='');text(x+w-17,yy,t,15,slate,0,'end')
table(60,175,402,'reports','분실 신고',[('PK','report_id','TEXT'),('UQ','receipt_no','TEXT'),('','query_text','TEXT'),('','locale','TEXT'),('','lost_place','TEXT'),('','lost_at','TEXT'),('','created_at','TEXT')])
table(60,603,402,'report_contacts','선택 연락처',[('PK·FK','report_id','TEXT'),('','contact_ref','TEXT'),('','expires_at','TEXT')],mint)
table(581,175,418,'missions','미션 기록',[('PK','mission_id','TEXT'),('FK','report_id','TEXT'),('','search_prompt','TEXT'),('','user_wait_zone_id','TEXT'),('','state','TEXT'),('','guard_robot','TEXT'),('','guide_robot','TEXT'),('','updated_at','TEXT')])
table(581,547,418,'found_items','습득물',[('PK','item_id','TEXT'),('','source','TEXT'),('','description','TEXT'),('','found_place','TEXT'),('','found_at','TEXT'),('','staff_team','TEXT'),('','pickup_place','TEXT'),('','photo_uri','TEXT'),('FK','class_key','TEXT'),('','raw_label','TEXT')],mint)
table(1118,175,422,'candidates','미션별 확인 후보',[('PK','candidate_id','TEXT'),('FK','mission_id','TEXT'),('FK','item_id','TEXT'),('','robot_ns','TEXT'),('','zone_id','TEXT'),('','map_x, map_y, map_theta','REAL'),('','bbox_json','TEXT'),('','score','REAL'),('','image_uri','TEXT'),('','status','TEXT'),('','decided_at','TEXT')])
for x,y in [(462,290),(999,290)]:
 arrow([(x,y),(x+119,y)],blue);center(x+59,y-14,'1 : 0..N',16,blue)
arrow([(262,457),(262,603)],mint);text(277,551,'1 : 0..1',17,mint,1)
arrow([(999,665),(1055,665),(1055,330),(1118,330)],mint);center(1055,693,'1 : 0..N',16,mint)
text(60,834,'PK  기본 키     FK  외래 키     UQ  고유값',18,slate,1)
text(60,869,'연락처가 없으면 별도 행을 만들지 않습니다.',17,slate)
text(60,902,'시간은 UTC, 좌표는 map 기준입니다.',17,slate)
box(1118,645,422,275,navy,14)
text(1142,688,'무결성 규칙',22,white,1)
for i,v in enumerate(['같은 미션과 물품 조합은 한 번만 등록합니다.','한 미션에 수락된 후보는 최대 한 건입니다.','다른 미션에서는 같은 물품을 비교할 수 있습니다.','직원 등록 시 소속과 수령 장소가 필요합니다.','후보 수락은 소유권이나 인계 완료를 뜻하지','않습니다.']):text(1142,730+i*31,v,16,'#e4eeff')
finish('TRACE_07_Tables','운영 데이터 5개 테이블   /   found_items.class_key는 다음 쪽의 item_classes를 참조합니다. 미분류 물품은 원본 라벨만 보존할 수 있습니다.')

begin(8,'물품 한 개를 여섯 언어로 검색하고 표시하는 구조','DB TABLES    ·    번역 키워드 매핑')
tag(1262,99,278,'시연용 사전  ·  웹 미연동',cream,gold)
table(60,190,407,'item_classes','공통 분류',[('PK','class_key','TEXT'),('UQ','english_name','TEXT'),('','category','TEXT'),('','is_lost_item','INTEGER')])
table(595,190,410,'class_translations','표시명',[('PK·FK','class_key','TEXT'),('PK','language_code','TEXT'),('','translated_name','TEXT')])
table(1133,190,407,'class_synonyms','검색 동의어',[('PK·FK','class_key','TEXT'),('PK·FK','language_code','TEXT'),('PK','synonym','TEXT')])
for x in [467,1005]:
 arrow([(x,272),(x+128,272)],blue);center(x+64,252,'1 : 0..N',16,blue)
table(60,488,407,'found_items','관련 열 발췌',[('PK','item_id','TEXT'),('FK','class_key','TEXT'),('','raw_label','TEXT'),('','description','TEXT')],mint)
arrow([(260,382),(260,488)],mint);text(281,441,'1 : 0..N',17,mint,1)
box(595,392,945,288,white,15,edge)
text(621,439,'조회 예시',23,navy,1)
for x,label1,value in [(622,'한국어 동의어','배낭'),(948,'공통 분류 키','backpack'),(1272,'스페인어 표시명','Mochila')]:
 center(x+120,488,label1,18,slate);btn(x,504,240,value,pale,blue,62,23)
for x in [869,1195]:arrow([(x,535),(x+46,535)],blue)
text(622,609,'동의어는 class_key와 language_code의 조합으로 번역 행을 참조합니다.',19,navy)
text(622,648,'미등록 라벨은 raw_label에 남기고, 표시할 언어가 없으면 영어 대표명을 사용합니다.',19,slate)
box(60,724,1480,176,navy,16)
text(92,771,'시연용 21개 클래스     /     번역 126행     /     검색 동의어 30행',25,white,1)
text(92,819,'영어 모델 라벨과 사용자 입력을 같은 키로 연결합니다. 예를 들어 backpack의 한국어 표시명은 백팩이며 배낭도 같은 키로 검색됩니다.',19,'#e2ebfa')
text(92,858,'의자처럼 탐지되어도 유실물 후보로 쓰지 않는 항목은 is_lost_item을 0으로 설정합니다.',19,'#e2ebfa')
finish('TRACE_08_Keywords','추가 테이블 3개   /   실제 모델의 class 목록은 미확정입니다. 예시 데이터는 TRACE_seed.sql, 조회 예시는 TRACE_lookup.sql에 있습니다.')
pdf.finish()
