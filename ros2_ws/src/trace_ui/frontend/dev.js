const get=id=>document.getElementById(id)
// 현재 구역과 지원 클래스는 운영 화면과 같은 설정을 사용한다.
fetch('/api/zones').then(r=>r.json()).then(z=>{
 for(const item of z.zones)get('zone').add(new Option(item.name,item.zone_id))
})
fetch('/api/classes').then(r=>r.json()).then(rows=>{
 for(const item of rows)get('classes').append(new Option(item.translated_name,item.english_name))
})
function connect(){
 const ws=new WebSocket('ws://'+location.host+'/ws/status')
 ws.onmessage=e=>{
  const s=JSON.parse(e.data)
  get('state').textContent=[s.mission_state,s.search_prompt,s.active_error_code].join(' · ')
 }
 ws.onclose=()=>{
  get('state').textContent='재연결 중'
  setTimeout(connect,1500)
 }
}
connect()
// 가짜 데이터도 실제 API 검증과 저장 과정을 통과시킨다.
for(const b of document.querySelectorAll('[data-kind]'))b.onclick=async()=>{
 b.disabled=true
 try{
  const data={kind:b.dataset.kind,robot_ns:get('robot').value,error_code:get('error').value}
  if(data.kind==='detect'){
   Object.assign(data,{class_name:get('label').value,color:get('color').value,zone_id:get('zone').value})
   const file=get('file').files[0]
   if(file){
    if(file.size>10485760)throw Error('사진은 10 MB 이하여야 합니다.')
    data.photo=await new Promise((resolve,reject)=>{
     const reader=new FileReader()
     reader.onload=()=>resolve(reader.result.split(',')[1])
     reader.onerror=()=>reject(Error('사진 읽기 실패'))
     reader.readAsDataURL(file)
    })
   }
  }
  const res=await fetch('/api/mock/events',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)})
  get('log').textContent=res.ok?'반영 완료':'현재 상태와 입력값을 확인하세요. HTTP '+res.status
 }catch(e){get('log').textContent=e.message}finally{b.disabled=false}
}
