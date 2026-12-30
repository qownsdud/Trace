from pathlib import Path
import csv,sqlite3
d=Path('dist')
old=Path('design/backup/pre_i18n/TRACE_schema.sql').read_text()
upgrade=(d/'TRACE_upgrade_5_to_8.sql').read_text()
schema=old.rsplit('COMMIT;',1)[0]+upgrade.split('BEGIN;',1)[1]
(d/'TRACE_schema.sql').write_text(schema)
# 공항 데모용 명칭입니다. 실제 모델 클래스 ID나 전체 어휘가 아닙니다.
rows="""backpack|bag|백팩|Backpack|双肩包|リュック|Sac à dos|Mochila
handbag|bag|핸드백|Handbag|手提包|ハンドバッグ|Sac à main|Bolso de mano
wallet|wallet|지갑|Wallet|钱包|財布|Portefeuille|Cartera
long_wallet|wallet|장지갑|Long wallet|长款钱包|長財布|Portefeuille long|Cartera larga
suitcase|luggage|캐리어|Suitcase|行李箱|スーツケース|Valise|Maleta
umbrella|umbrella|우산|Umbrella|雨伞|傘|Parapluie|Paraguas
smartphone|phone|휴대폰|Smartphone|手机|スマートフォン|Téléphone portable|Teléfono móvil
earbuds|audio|이어폰|Earbuds|耳机|イヤホン|Écouteurs|Auriculares
wireless_earbuds|audio|무선 이어폰|Wireless earbuds|无线耳机|ワイヤレスイヤホン|Écouteurs sans fil|Auriculares inalámbricos
passport|document|여권|Passport|护照|パスポート|Passeport|Pasaporte
laptop|computer|노트북|Laptop|笔记本电脑|ノートパソコン|Ordinateur portable|Ordenador portátil
tablet|computer|태블릿|Tablet|平板电脑|タブレット|Tablette|Tableta
watch|accessory|시계|Watch|手表|腕時計|Montre|Reloj
glasses|eyewear|안경|Glasses|眼镜|眼鏡|Lunettes|Gafas
key|key|열쇠|Key|钥匙|鍵|Clé|Llave
hat|clothing|모자|Hat|帽子|帽子|Chapeau|Sombrero
charger|electronics|충전기|Charger|充电器|充電器|Chargeur|Cargador
power_bank|electronics|보조배터리|Power bank|充电宝|モバイルバッテリー|Batterie externe|Batería externa
camera|electronics|카메라|Camera|相机|カメラ|Appareil photo|Cámara
pouch|bag|파우치|Pouch|收纳包|ポーチ|Pochette|Estuche
chair|furniture|의자|Chair|椅子|椅子|Chaise|Silla"""
syn="""backpack ko 배낭
backpack ko 책가방
backpack en rucksack
backpack zh 背包
backpack ja リュックサック
backpack fr sac a dos
backpack es morral
wallet es billetera
wallet zh 錢包
wallet ja さいふ
smartphone ko 핸드폰
smartphone ko 스마트폰
smartphone en cell phone
smartphone zh 手機
smartphone ja スマホ
smartphone fr portable
smartphone es celular
suitcase ko 여행가방
suitcase zh 拉杆箱
suitcase ja キャリーケース
earbuds en earphones
earbuds ja イヤフォン
laptop en notebook computer
laptop ja ノートPC
laptop es portátil
glasses ja メガネ
glasses es anteojos
key fr clef
camera ko 사진기
power_bank ko 보조 배터리"""
langs='ko en zh ja fr es'.split()
con=sqlite3.connect(':memory:')
con.executescript(schema)
sql=['-- 선택 실행: 시연용 21개 표제어(시설물 예시 1개 포함). 모델 공식 목록이 아닙니다.','PRAGMA foreign_keys=ON;','BEGIN;']
def insert(table,*values):
 vals=','.join(con.execute('select quote(?)',(v,)).fetchone()[0] for v in values)
 sql.append('INSERT INTO '+table+' VALUES ('+vals+');')
with (d/'TRACE_keywords.csv').open('w',encoding='utf-8-sig') as f:
 w=csv.writer(f);w.writerow(['class_key','category','is_lost_item',*langs])
 for row in rows.splitlines():
  key,cat,*names=row.split('|')
  flag=int(key!='chair')
  w.writerow([key,cat,flag,*names])
  insert('item_classes',key,names[1].lower(),cat,flag)
  for code,name in zip(langs,names,strict=True):insert('class_translations',key,code,name)
for row in syn.splitlines():insert('class_synonyms',*row.split(' ',2))
sql.append('COMMIT;')
(d/'TRACE_seed.sql').write_text('\n'.join(sql)+'\n')
con.executescript('\n'.join(sql))
