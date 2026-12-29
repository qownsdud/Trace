const el=id=>document.getElementById(id),phone=el('phone')
const dial=el('dial')
const domesticPattern=phone.pattern
const globalPattern='[+][1-9][0-9]{7,14}'
function updateDial(){
 const code=dial.value
 phone.placeholder=code==='82'?'010-1234-5678':code==='1'?'212-555-1234':code?'Local number':'+Country code'
 const local=code==='82'?domesticPattern:code==='1'?'[0-9]{3}-[0-9]{3}-[0-9]{4}':'[0-9]{7,'+(15-code.length)+'}'
 phone.pattern=code?'(?:'+local+')|'+globalPattern:globalPattern
 phone.title=code?'Invalid phone number':'+358401234567'
}
dial.onchange=()=>{
 updateDial()
 // 직접 국가를 바꿀 때 이전 국제번호가 새 국가로 오인되지 않게 합니다.
 if(phone.value.startsWith('+')&&dial.value&&!phone.value.startsWith('+'+dial.value)){
   phone.value=''
 }
 phone.value=formatPhone(phone.value,dial.value)
}
// 이미 국제번호를 붙여넣은 경우 국가번호를 다시 붙이지 않습니다.
function contactNumber(value,code){
 if(!value||value.startsWith('+'))return value
 const local=value.replace(/-/g,'')
 return '+'+code+' '+(['82','81','44','33','49','61','84','66','886'].includes(code)?local.replace(/^0/,''):local)
}

// 가입 여부는 확인하지 않습니다. 형식상 명백한 더미 번호만 차단합니다.
function validContact(raw,code){
 const number=contactNumber(raw,code).replace(/\s/g,'')
 if(!/^\+[1-9]\d{7,14}$/.test(number))return false
 if(/^\+8210/.test(number)&&!/^\+8210\d{8}$/.test(number))return false
 if(/^\+1/.test(number)&&number.length!==12)return false
 return !/0{7,}$/.test(number)
}
function formatPhone(raw,code='82'){
 const value=raw.trim().replace(/[\s()-]/g,'')
 if(!/^\d*$/.test(value))return /^\+\d*$/.test(value)?value:raw
 if(code==='1')return [value.slice(0,3),value.slice(3,6),value.slice(6)].filter(Boolean).join('-')
 if(code!=='82')return value
 const prefix=value.startsWith('02')?2:3
 const tail=value.slice(prefix)
 if(!tail)return value
 const middle=tail.length>7||value.startsWith('010')?4:3
 return [value.slice(0,prefix),tail.slice(0,middle),tail.slice(middle)].filter(Boolean).join('-')
}
// 번호 중간을 고칠 때도 커서 앞 숫자의 개수를 유지합니다.
phone.oninput=e=>{
 if(e.isComposing)return
 const raw=phone.value
 const formatted=formatPhone(raw,dial.value)
 if(formatted.startsWith('+')&&formatted.length>1){
   const option=Array.from(dial.options).find(o=>o.value&&formatted.startsWith('+'+o.value))
   dial.value=option?.value||''
   updateDial()
 }
 if(raw===formatted)return
 const digits=raw.slice(0,phone.selectionStart).replace(/[^0-9+]/g,'').length
 phone.value=formatted
 let pos=0,seen=0
 while(pos<formatted.length&&seen<digits){
   if(/[0-9+]/.test(formatted[pos++]))seen++
 }
 phone.setSelectionRange(pos,pos)
}

