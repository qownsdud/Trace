# 테스트 데이터는 메모리에만 생성합니다.
from pathlib import Path
import sqlite3
db=sqlite3.connect(':memory:')
folder=Path(__file__).resolve().parents[1]
base=folder/'dist' if (folder/'dist').is_dir() else folder
db.executescript((base/'TRACE_schema.sql').read_text())
def run(table,*values):
 db.execute('INSERT INTO '+table+' VALUES ('+','.join('?'*len(values))+')',values)
def reject(sql):
 try:db.execute(sql)
 except sqlite3.IntegrityError:return
 raise AssertionError(sql)
t='2026-12-29T05:10:00Z'
run('reports','r','TR-001','검은색 백팩','ko','A구역',t,t)
run('report_contacts','r','vault/demo','2027-01-01T00:00:00Z')
run('missions','m','r','black backpack .','wait_desk','WAITING_USER_CONFIRM',None,None,t)
run('found_items','i','ROBOT','검은색 백팩','A',t,None,None,None,None,None)
run('found_items','j','STAFF','백팩','B',t,'매장','안내 데스크',None,None,None)
run('candidates','c','m','i','robot1','zone_a',1,2,0,'[1,2,3,4]',0.7,'/snapshots/m/c.jpg','ACCEPTED',t)
run('candidates','d','m','j',*([None]*8),'PENDING',None)
reject("UPDATE candidates SET item_id='missing' WHERE candidate_id='d'")
reject("UPDATE candidates SET status='ACCEPTED',decided_at='2026-12-29T05:12:00Z' WHERE candidate_id='d'")
reject("UPDATE candidates SET item_id='i' WHERE candidate_id='d'")
reject("UPDATE found_items SET pickup_place=NULL WHERE item_id='j'")
reject("UPDATE missions SET state='BAD'")
reject("UPDATE reports SET query_text=''")
assert not db.execute('PRAGMA foreign_key_check').fetchall()
assert db.execute('select count(*) from reports join missions using(report_id) join candidates using(mission_id) join found_items using(item_id)').fetchone()[0]==2
db.executescript((base/'TRACE_seed.sql').read_text())
assert [db.execute('SELECT COUNT(*) FROM '+k).fetchone()[0] for k in ['item_classes','class_translations','class_synonyms']]==[21,126,30]
lookup=(base/'TRACE_lookup.sql').read_text()
assert db.execute(lookup).fetchall()==[('backpack','Mochila')]
assert not db.execute(lookup.replace('배낭','의자')).fetchall()
db.execute("UPDATE found_items SET class_key='backpack',raw_label='backpack' WHERE item_id='i'")
reject("UPDATE found_items SET class_key='bad'")
reject("INSERT INTO class_translations VALUES ('backpack','ko','중복')")
reject("INSERT INTO class_synonyms VALUES ('bad','ko','무효')")
assert not db.execute('PRAGMA foreign_key_check').fetchall()
print('PASS: 8 tables, 21 classes, 126 translations, 30 aliases, 9 rejected changes')
