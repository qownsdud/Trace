"""한국어 원본에서 오프라인으로 열 수 있는 독립 HTML을 생성합니다."""
import re
from pathlib import Path
root=Path(__file__).resolve().parent
out=root/'dist'
source=(out/'index.html').read_text()
languages=['ko','en','zh','ja','fr','es']
titles=['한국어','English','简体中文','日本語','Français','Español']
files=['index.html','en.html','zh.html','ja.html','fr.html','es.html']
countries=[
 'South Korea,US / Canada,Japan,China,Taiwan,Hong Kong,Singapore,Vietnam,Thailand,Philippines,Indonesia,Malaysia,India,UK,France,Germany,Italy,Spain,Australia,New Zealand,Russia,UAE,Other (enter code)',
 '韩国,美国 / 加拿大,日本,中国,台湾,香港,新加坡,越南,泰国,菲律宾,印度尼西亚,马来西亚,印度,英国,法国,德国,意大利,西班牙,澳大利亚,新西兰,俄罗斯,阿联酋,其他（手动输入）',
 '韓国,米国 / カナダ,日本,中国,台湾,香港,シンガポール,ベトナム,タイ,フィリピン,インドネシア,マレーシア,インド,英国,フランス,ドイツ,イタリア,スペイン,オーストラリア,ニュージーランド,ロシア,アラブ首長国連邦,その他（直接入力）',
 'Corée du Sud,États-Unis / Canada,Japon,Chine,Taïwan,Hong Kong,Singapour,Vietnam,Thaïlande,Philippines,Indonésie,Malaisie,Inde,Royaume-Uni,France,Allemagne,Italie,Espagne,Australie,Nouvelle-Zélande,Russie,Émirats arabes unis,Autre (saisie libre)',
 'Corea del Sur,EE. UU. / Canadá,Japón,China,Taiwán,Hong Kong,Singapur,Vietnam,Tailandia,Filipinas,Indonesia,Malasia,India,Reino Unido,Francia,Alemania,Italia,España,Australia,Nueva Zelanda,Rusia,Emiratos Árabes Unidos,Otro (manual)']
rows=[line.split('|') for line in (root/'locales.txt').read_text().splitlines()]
assert all(len(r)==len(languages) for r in rows)
# 속성 사전은 모든 언어에서 똑같은 키를 사용하므로 UI 번역 대상에서 제외합니다.
def generate(i):
 lang=languages[i]
 page=source.replace('lang=ko','lang='+('zh-Hans' if lang=='zh' else lang))
 for id,values in [('language',files),('dbLanguage',languages)]:
  options=''.join(f'<option value="{v}"{" selected" if j==i else ""}>{titles[j]}</option>' for j,v in enumerate(values))
  page=re.sub(f'(<select id={id} [^>]+>).*?</select>',lambda m:m[1]+options+'</select>',page)
 page=page.replace("const uiLang='ko'",f"const uiLang='{lang}'")
 if i:
  tr={r[0]:r[i] for r in rows}
  tr.update(dict(zip(re.findall(r'<option value="[^"]*">([^<+]*?)(?: [+]\d+)?</option>',page.split('id=dial')[1].split('</select>')[0]),countries[i-1].split(','))))
  pattern=re.compile('|'.join(map(re.escape,sorted(tr,key=len,reverse=True))))
  def translate(s):return pattern.sub(lambda m:tr[m[0]],s)
  start=page.index('const norm=')
  end=page.index('req.onsubmit=',start)
  page=translate(page[:start])+page[start:end]+translate(page[end:])
  page=page.replace("const aliases={'안내데스크'", "const aliases={'infodesk':placesName,'服务台':placesName,'案内所':placesName,'안내데스크'")
  page=page.replace('function locate(text){','function locate(text){const placesName=Object.keys(places)[0];')
  if lang in ('fr','es'):
   room='Salle' if lang=='fr' else 'Sala'
   for side in 'AB':
    page=page.replace(side+' · '+room,room+' '+side)
   page=page.replace("(i?'B':'A')+' · "+room+"'", "'"+room+" '+(i?'B':'A')")
   page=page.replace("side+' · '+name", "name+' '+side")
 # 한국어 이외의 고객 페이지에는 영어 직원용 양식과 지도만 삽입합니다.
 if i>=2:
  en=(out/'en.html').read_text()
  def block(text,a,b):
   start=text.index(a)
   return text[start:text.index(b,start)]
  def use_en(a,b):
   nonlocal page
   page=page.replace(block(page,a,b),block(en,a,b))
  use_en('<select id=staffLocale','</header>')
  use_en('<div id=staff hidden>','<footer>')
  page=page.replace('<div id=staff hidden>','<div id=staff lang=en hidden>').replace('id=desk list=locations','id=desk list=staffPlaces')
  page=page.replace('<datalist id=locations>','<datalist id=staffPlaces></datalist><datalist id=locations>')
  use_en('const bot=', 'plan.innerHTML=')
  # 고객의 길 안내용 평면도는 원래 언어 그대로 캡처한 후 직원 지도만 교체합니다.
  page=page.replace('const floor=plan.innerHTML','const floor=plan.innerHTML\n'+block(en,'plan.innerHTML=','const floor='))
  use_en('function render()', 'function warn(')
  use_en('let photoVersion=', 'let candidates,report,current')
  page=page.replace("for(const v of [a.zone,a.by,a.time,", """for(const v of [a.point?staffZones[a.i]:a.zone,a.point?'Robot '+a.by.slice(-1):a.by,a.time,""")
  page=page.replace('function render()',"""const staffZones=['A lounge','Information desk','B lounge','A lounge','A lounge']
function render()""")
  # 영문 수령지 선택 결과도 고객 지도에서 같은 위치로 연결합니다.
  staff_places=block(en,'const places =','const quickPlaces=').replace('places','staffPlacesMap').replace("el('locations')","el('staffPlaces')")
  page=page.replace('const places =',staff_places+'const places =')
  page=page.replace(' return places[aliases[key]',""" const english=Object.keys(staffPlacesMap).find(n=>norm(n)===key)
 if(english)return staffPlacesMap[english]
 return places[aliases[key]""")
  page=page.replace("el('dbLanguage').value=uiLang","el('dbLanguage').value='en'").replace('({name,zone,by:', '({name:sampleNames.en[i],zone,by:')
  page=page.replace('>工作人员</button>','>Staff (EN)</button>').replace('>スタッフ</button>','>Staff (EN)</button>')
 (out/files[i]).write_text(page)
for i in range(len(languages)):generate(i)
