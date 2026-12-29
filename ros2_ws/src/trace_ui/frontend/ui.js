// 화면은 WebSocket이 보낸 상태만 표시한다.
const staffView=location.pathname==='/staff'
const lang=document.documentElement.lang.slice(0,2)
const ko=lang==='ko'
const copy={
 ko:'대기 지점|지원 물품|탐색 중|이 물건이 맞나요?|맞아요|아니요|직원 승인 대기|로봇 이동 중|출발 확인|안내 중|도착 · 수령 안내|찾지 못했습니다|일시 정지|중단됨|다시 시작|입력 및 미션 상태를 확인하세요|연결 끊김|연결됨',
 en:'Waiting point|Supported items|Searching|Is this yours?|Yes|No|Awaiting approval|Robot approaching|Confirm departure|Guiding|Pickup|Not found|Paused|Aborted|Start over|Check input and mission status|Offline|Online',
 zh:'等候点|支持的物品|搜索中|这是您的吗？|是|否|等待批准|机器人前往中|确认出发|引导中|领取|未找到|暂停|已中止|重新开始|请检查输入和任务状态|离线|在线',
 ja:'待機地点|対象品目|検索中|お探しの物ですか？|はい|いいえ|承認待ち|ロボット移動中|出発確認|案内中|受け取り|見つかりません|一時停止|中止|最初から|入力と状態を確認してください|切断|接続中',
 fr:'Point d’attente|Objets pris en charge|Recherche en cours|Est-ce votre objet ?|Oui|Non|En attente d’approbation|Robot en route|Confirmer le départ|Guidage|Retrait|Introuvable|En pause|Annulé|Recommencer|Vérifiez les données et la mission|Hors ligne|En ligne',
 es:'Punto de espera|Objetos admitidos|Buscando|¿Es suyo?|Sí|No|Esperando aprobación|Robot en camino|Confirmar salida|Guiando|Recogida|No encontrado|En pausa|Cancelado|Reiniciar|Revise los datos y la misión|Sin conexión|En línea'
}[lang].split('|')
const labels={SEARCHING:2,WAITING_USER_CONFIRM:3,ROLE_SWITCHING:7,GUIDING_AND_GUARDING:9,ARRIVED_HANDOFF:10,NOT_FOUND:11,PAUSED_FAULT:12,ABORTED:13}
const value=id=>el(id).value.trim()
const set=(id,text)=>el(id).textContent=text
let live=false, busy=false, zones, meta, mapImage, socket

// 사용자 입력은 HTML로 해석하지 않는다.
function append(parent,tag,text){
 const n=document.createElement(tag)
 n.textContent=text
 parent.append(n)
 return n
}
async function api(url,data){
 const res=await fetch(url,data?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}:{})
 if(!res.ok)throw Error(copy[15]+' ('+res.status+')')
 return res.json()
}
async function action(fn){
 if(busy||!live)return
 busy=true
 try{await fn()}catch(e){alert(e.message)}finally{busy=false}
}
function button(parent,label,fn){
 const b=append(parent,'button',label)
 b.type='button'
 b.onclick=()=>action(fn)
 return b
}
function switchMode(staff){
 location.href=(staff?'/staff':'/user')+'?lang='+lang
}
for(const id of ['language','staffLocale']){
 el(id).hidden=staffView!==(id==='staffLocale')
 el(id).value=(lang==='ko'?'index':lang)+'.html'
 el(id).onchange=()=>location.search='?lang='+value(id).split('.')[0].replace('index','ko')
}
el('guest').setAttribute('aria-pressed',String(!staffView))
el('worker').setAttribute('aria-pressed',String(staffView))
el('staff').hidden=!staffView
el('customer').hidden=staffView
set('monitor',ko?'로봇 관제':'Fleet monitor')
set('dbTitle',ko?'습득물 목록':'Found items')
set('waitLabel',copy[0])
set('supported',copy[1])
updateDial()
const localTime=()=>new Date(Date.now()-new Date().getTimezoneOffset()*60000).toISOString().slice(0,16)
el('when').value=localTime()
el('day').max=el('day').value=localTime().slice(0,10)
el('hour').value=localTime().slice(11)
el('q').oninput=()=>set('charCount',el('q').value.length+' / 50')
for(const evt of ['mouseenter','focus','mouseleave','blur']){
 el('helpButton').addEventListener(evt,()=>el('descriptionHelp').hidden=['mouseleave','blur'].includes(evt))
}

// 요청마다 서버에서 인식 가능한 품목과 구역을 읽는다.
async function init(){
 zones=await api('/api/zones')
 for(const z of zones.user_wait_zones)el('wait').add(new Option(ko?z.name:z.zone_id,z.zone_id))
 for(const z of [...zones.zones,...zones.user_wait_zones]){
  const label=ko?z.name:z.zone_id
  el('locations').append(new Option(label,label))
  const b=append(el('quickPlaces'),'button',label)
  b.type='button'
  b.onclick=()=>el('lostAt').value=label
 }
 const names=(await api('/api/classes?lang='+lang)).map(x=>x.translated_name)
 set('words',names.join(' · '))
 const examples=(await api('/api/items?lang='+lang)).map(i=>i.translated_name||i.description).sort(()=>Math.random()-.5)
 el('q').placeholder=[...new Set([...examples,...names])].slice(0,3).join(' · ')
 set('exampleText',el('q').placeholder)
 {
  meta=await api('/api/map')
  mapImage=new Image()
  mapImage.src='/map.png'
  try{await mapImage.decode()}catch{mapImage=null}
 }
 connect()
}

// 제출 전 날짜와 선택 연락처를 확인한다.
el('req').onsubmit=e=>{
 e.preventDefault()
 action(async()=>{
  const query_text=value('q')
  const lost=new Date(value('day')+'T'+value('hour'))
  if(lost>new Date()||phone.value&&!validContact(phone.value,dial.value))throw Error(copy[15])
  const normalized=await api('/api/prompts/normalize',{query_text})
  await api('/api/missions',{query_text,search_prompt:normalized.normalized_prompt,locale:lang,
   lost_at:lost.toISOString(),lost_place:value('lostAt'),user_wait_zone_id:value('wait'),
   contact:contactNumber(phone.value,dial.value).replaceAll(' ','')})
  phone.value=''
 })
}
async function photoData(file){
 if(!file)return ''
 if(file.size>10485760)throw Error('10 MB')
 return new Promise((resolve,reject)=>{
  const reader=new FileReader()
  reader.onload=()=>resolve(reader.result.split(',')[1])
  reader.onerror=()=>reject(Error(copy[15]))
  reader.readAsDataURL(file)
 })
}
//  사진을 전송하기 전에 선택한 파일을 확인할 수 있다.
function preview(){
 const img=el('photoPreview')
 if(img.src)URL.revokeObjectURL(img.src)
 const file=el('photo').files[0]
 el('photoTools').hidden=!file
 if(file)img.src=URL.createObjectURL(file)
}
el('photo').onchange=preview
el('clearPhoto').onclick=()=>{
 el('photo').value=''
 preview()
}
el('add').onsubmit=e=>{
 e.preventDefault()
 action(async()=>{
  await api('/api/items',{description:value('objectName'),found_place:value('locationText'),
    found_at:new Date(value('when')).toISOString(),staff_team:value('team'),pickup_place:value('desk'),
    photo:await photoData(el('photo').files[0])})
  el('add').reset()
  preview()
  el('when').value=localTime()
  set('msg',ko?'등록 완료':'Saved')
 })
}
let refresh=0
async function inventory(){
 const request=++refresh
 const rows=await api('/api/items?lang='+value('dbLanguage'))
 if(request!==refresh)return
 set('items','')
 for(const i of rows){
  const box=append(el('items'),'div','')
  if(i.photo_uri)append(box,'img','').src=i.photo_uri
  append(box,'strong',i.translated_name||i.raw_label||i.description)
  append(box,'p',[i.source,i.description,i.found_place,i.pickup_place,i.staff_team,new Date(i.found_at).toLocaleString()].filter(Boolean).join(' · '))
 }
}
el('dbLanguage').onchange=inventory

// map 원점과 해상도로 투영하고, 지도 외부 지점도 별도 여백에 표시한다.
function draw(robots,target=el('map')){
 if(!mapImage)return
 const [ox,oy]=meta.origin
 const w=mapImage.width*meta.resolution,h=mapImage.height*meta.resolution
 const svg=document.createElementNS('http://www.w3.org/2000/svg','svg')
 function shape(tag,attrs){
  const n=document.createElementNS(svg.namespaceURI,tag)
  for(const [k,v] of Object.entries(attrs))n.setAttribute(k,v)
  svg.append(n)
  return n
 }
 const xs=[ox,ox+w],ys=[oy,oy+h]
 shape('image',{x:ox,y:-oy-h,width:w,height:h,href:'/map.png'})
 let outside=false
 robots.forEach((r,i)=>{
  const {x,y}=r.map_pose
  xs.push(x)
  ys.push(y)
  outside ||= x<ox||x>ox+w||y<oy||y>oy+h
  shape('circle',{cx:x,cy:-y,r:.22,fill:i?'#d35315':'#205af3'})
  shape('text',{x,y:-y+.1,'font-size':.3,'text-anchor':'middle',fill:'white'}).textContent=i+1
 })
 svg.setAttribute('viewBox',[Math.min(...xs)-.4,-Math.max(...ys)-.4,Math.max(...xs)-Math.min(...xs)+.8,Math.max(...ys)-Math.min(...ys)+.8].join(' '))
 target.replaceChildren(svg)
 if(outside)append(target,'p',staffView?(ko?'지도 밖 좌표입니다. 예시 구역 설정을 확인하세요.':'Mock coordinates outside map.'):'MOCK · '+robots[0].map_pose.x+', '+robots[0].map_pose.y+' m')
}

// 명령은 현재 화면에 표시된 미션과 후보 ID를 그대로 사용한다.
function render(s){
 const state=s.mission_state,c=s.active_candidate,mid=s.mission_id
 const end=['NOT_FOUND','ARRIVED_HANDOFF','ABORTED'].includes(state)
 const control=command=>api('/api/missions/'+mid+'/control',{command})
 if(staffView){
  set('status',state+' · '+s.query_text+' '+s.active_error_code)
  append(el('status'),'p',mid+' '+s.search_prompt+' '+s.user_wait_zone_id)
  if(c){
   append(el('status'),'p',[c.message,c.found_place,s.candidate_decision_status].join(' · '))
   if(c.image_uri)append(el('status'),'img','').src=c.image_uri
  }
  for(const [cmd,enabled] of Object.entries({STAFF_APPROVE:s.awaiting_staff_approval,RESUME:state==='PAUSED_FAULT'&&!s.active_error_code,ABORT:mid&&!end,CLOSE:end})){
   button(el('status'),cmd,()=>control(cmd)).disabled=!enabled
  }
  set('robots','')
  for(const r of s.robot_statuses){
   const h=s.system_health.find(x=>x.robot_ns===r.robot_ns)
   const role=r.robot_ns===s.guard_robot?'GUARD':r.robot_ns===s.guide_robot?'GUIDE':''
   append(el('robots'),'div',[r.robot_ns+' · '+role+' '+r.robot_state,r.current_zone_id+' ('+r.map_pose.x+', '+r.map_pose.y+') m',
    'COM '+h.comm_ok+' / LOC '+h.loc_ok+' / CAM '+h.camera_ok,r.error_code].join('\n'))
  }
  draw(s.robot_statuses)
  inventory().catch(e=>set('items',e.message))
  return
 }
 el('candidate').close()
 el('req').hidden=!!mid
 el('result').hidden=!mid
 if(!mid)return
 const box=el('result')
 box.replaceChildren()
 append(box,'h1',copy[s.awaiting_staff_approval?6:labels[state]]||state)
 append(box,'p',s.query_text+' · '+el('wait').querySelector('option[value="'+CSS.escape(s.user_wait_zone_id)+'"]')?.textContent)
 if(c&&state!=='ABORTED'){
  if(c.image_uri)append(box,'img','').src=c.image_uri
  if(c.map_pose){
   const pin=append(box,'div','')
   pin.className='pin'
   draw([c],pin)
  }
  append(box,'p',[c.message,c.found_place,c.pickup_place].filter(Boolean).join(' · '))
 }
 if(state==='WAITING_USER_CONFIRM'&&s.candidate_decision_status==='PENDING'){
  const offer=el('offer')
  offer.replaceChildren(...Array.from(box.children,n=>n.cloneNode(true)))
  for(const [i,decision] of [[4,'ACCEPT'],[5,'REJECT']]){
   button(offer,copy[i],()=>api('/api/candidates/'+c.candidate_id+'/decision',{mission_id:mid,decision,staff_approved:false}))
  }
  button(box,copy[3],()=>el('candidate').showModal())
  el('candidate').showModal()
 }
 if(s.awaiting_departure_confirm)button(box,copy[8],()=>control('CONFIRM_DEPARTURE'))
 if(end)button(box,copy[14],()=>control('CLOSE'))
}

// 연결 해제 시 마지막 화면을 유지하고 새 상태를 받을 때까지 요청을 막는다.
function connect(){
 socket=new WebSocket('ws://'+location.host+'/ws/status')
 socket.onmessage=e=>{
  live=true
  set('connection',copy[17])
  render(JSON.parse(e.data))
 }
 socket.onclose=()=>{
  live=false
  set('connection',copy[16])
  setTimeout(connect,1500)
 }
}
init().catch(e=>set('connection',e.message))
