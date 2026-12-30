from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from html import escape
from bs4 import BeautifulSoup
import sqlite3
d=Path('dist')
sql=(d/'TRACE_schema.sql').read_text()
db=sqlite3.connect(':memory:')
db.executescript(sql)
notes={
 'item_classes':'영구 분류 키 (모델 숫자 ID와 별도),영어 대표명,상위 분류,유실물 후보 허용 여부 (0 또는 1)',
 'class_translations':'공통 분류 키,언어 코드,화면 표시용 물품명',
 'class_synonyms':'분류 키와 언어 코드를 함께 참조,표시명과 같은 언어,추가 검색 표현',
 'reports':'신고 ID,접수번호,물품 설명 원문,입력 언어,분실 추정 장소,분실 시각,접수 시각',
 'report_contacts':'신고당 최대 한 행,보호 저장소의 연락처 참조값,만료 예정 시각',
 'missions':'탐색 요청 ID,원본 신고,정규화한 검색 문구,사용자 대기 구역 ID,Coordinator가 발행한 상태,관찰 로봇,안내 로봇,마지막 상태 변경 시각',
 'found_items':'물품 ID,직원 또는 로봇,물품 특징,발견 위치 설명,발견 시각,등록 소속 (직원 필수),수령 장소 (직원 필수),등록 사진 경로,공통 분류 키 (미분류 시 NULL),모델이 출력한 원본 라벨',
 'candidates':'후보 ID,탐색 미션,비교할 물품,발견 로봇,관측 구역,X 좌표 (m),Y 좌표 (m),방향 (rad),원본 이미지 경계 상자 [x1 y1 x2 y2],탐지 점수 (소유 확률 아님),후보 사진 URI,대기·수락·거절,사용자 응답 시각'}
page=(d/'TRACE_Review.html').read_text().split('<header>')[0].replace('UI 코드 리뷰','DB 테이블 명세')
page+='<style>td,th{padding:10px;text-align:left;border-bottom:1px solid #ddd}table{border-collapse:collapse;width:100%}section,pre{overflow:auto}</style><main><a href="TRACE_Review.html#db">검토 페이지로 돌아가기</a><h1>DB 테이블 명세</h1><p>SQLite 제안 규격입니다. ID는 UUID 문자열, 시각은 UTC ISO 8601 형식을 사용합니다. 조건부 필수값과 고유 제약은 아래 SQL에 명시했습니다.</p>'
for table,fields in notes.items():
 refs={f[3]:f[2]+'.'+f[4] for f in db.execute(f'pragma foreign_key_list({table})')}
 page+=f'<section><h2>{table}</h2><table><tr><th>열</th><th>타입</th><th>NOT NULL</th><th>키</th><th>의미</th></tr>'
 for (_,name,t,required,default,pk),note in zip(db.execute(f'pragma table_info({table})'),fields.split(','),strict=True):
  key=('PK ' if pk else '')+('FK → '+refs[name] if name in refs else 'UNIQUE' if name in ('receipt_no','english_name') else '')
  page+=f'<tr><td><code>{name}</code></td><td>{t}</td><td>{"예" if required else "—"}</td><td>{key}</td><td>{note}</td></tr>'
 page+='</table></section>'
db.executescript((d/'TRACE_seed.sql').read_text())
page+='<section><h2>다국어 사전 예시</h2><p>실제 YOLOE 전체 목록과 구분한 시연용 표제어 21개입니다. 마지막 의자는 제외 정책 테스트용입니다. 분류 키와 언어 코드가 복합 기본 키이며, 동의어는 같은 키에 여러 개를 등록할 수 있습니다.</p><table><tr><th>키</th><th>한국어</th><th>English</th><th>中文</th><th>日本語</th><th>Français</th><th>Español</th></tr>'
for key, in db.execute('SELECT class_key FROM item_classes'):
 names=dict(db.execute('SELECT language_code,translated_name FROM class_translations WHERE class_key=?',(key,)))
 page+='<tr><td>'+escape(key)+'</td>'+''.join('<td>'+escape(names[l])+'</td>' for l in 'ko en zh ja fr es'.split())+'</tr>'
page+='</table></section>'
page+='<section><h2>실행 SQL</h2><pre>'+escape(sql)+'</pre></section></main></html>'
(d/'TRACE_database.html').write_text(page)
files=sorted([f for f in d.iterdir() if f.suffix in ('.html','.svg','.pdf','.sql','.drawio','.png','.csv')])
for f in files:
 if f.suffix=='.html':
  for tag in BeautifulSoup(f.read_text(),'html.parser').select('[href],[src]'):
   link=tag.get('href',tag.get('src')).split('#')[0]
   if link:assert (d/link).exists(),link
with ZipFile(d/'TRACE_Code_Review.zip','w',ZIP_DEFLATED) as z:
 for f in files:z.write(f,f.name)
 z.write('design/check_sql.py','design/check_sql.py')
 z.writestr('README.txt','TRACE_Review.html을 압축 해제 후 여세요.\nSQLite 테스트: python3 design/check_sql.py\n')
with ZipFile(d/'TRACE_Code_Review.zip') as z:assert z.testzip() is None
print(len(files),'files checked')
