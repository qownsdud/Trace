// 브라우저 없이 네 언어의 실제 페이지 코드를 동일 조건에서 검사합니다.
const fs=require('node:fs'),assert=require('node:assert/strict')
function element(){
 return {value:'',hidden:false,children:[],selectedIndex:0,open:false,
   append(...children){this.children.push(...children)},
   setAttribute(){},removeAttribute(){},focus(){},reset(){},setSelectionRange(){},
   setCustomValidity(t){this.error=t},reportValidity(){this.warning=this.error},
   showModal(){assert(!this.open);this.open=true},close(){this.open=false},
   replaceChildren(){this.children=[];this.innerHTML=''},
   insertRow(){const row=element();this.append(row);return row},insertCell:element}
}
global.document={querySelectorAll:()=>[],getElementById:id=>global[id],createElement:element}
global.DOMPoint=class{constructor(x,y){this.x=x;this.y=y}matrixTransform(){return this}}
const event={preventDefault(){}}
async function check(){
for(const lang of ['index','en','zh','ja','fr','es']){
 const html=fs.readFileSync('dist/'+lang+'.html','utf8')
 for(const m of html.matchAll(/\bid="?([a-zA-Z]+)/g))global[m[1]]=element()
 await eval('(async()=>{'+html.split('<script>')[1].split('</script>')[0]+`
 lostAt.value=Object.keys(places)[2]
 dial.value='82'
 for(const bad of ['!!!','   ','ㅋㅋㅋㅋ','12345','🧡','검은색이 아닌 갈색 지갑','우산 지갑','not a red wallet']){
   q.value=bad;q.warning='';req.onsubmit(event)
   assert(q.warning,bad);assert(!found.open);assert.equal(reports.length,0)
 }
 q.value=sampleNames[uiLang][4];day.value='2099-12-31'
 req.onsubmit(event);assert(day.warning&&!found.open)
 day.value=localTime().slice(0,10)
 phone.value='010-0000-0000';req.onsubmit(event);assert(phone.warning&&!found.open)
 phone.value='';q.value='지갑';req.onsubmit(event)
 assert(found.open);assert.equal(current.i,4)
 req.onsubmit(event);assert.equal(current.i,4)
 assert.equal(choices.children.length,2)
 choices.children[1].onclick();assert.equal(current.i,2);assert.equal(candidates.length,1)
 found.oncancel(event);assert(!found.open);assert.equal(reports.length,0)
 req.onsubmit(event)
 mapView.getScreenCTM=()=>({inverse(){}})
 if(!guide.hidden){
   mapView.onclick({clientX:1,clientY:1})
   assert(!mapView.innerHTML.includes('polyline'))
 }
 decide(false);decide(false);assert.equal(reports.length,1);assert(reports[0].id)
 restart();req.onsubmit(event);decide(false);decide(false);assert.equal(reports.length,1)
 objectName.value='우산';desk.value='Information desk';team.value='T1';locationText.value='A01'
 when.value='2099-12-31T23:59';add.onsubmit(event);assert(when.warning)
 when.value=localTime();const before=items.length
 add.onsubmit(event);add.onsubmit(event);assert.equal(items.length,before+1)
 await photo.onchange({target:{files:[{type:'image/svg+xml',size:100}]}})
 assert(!photoData&&!registerItem.disabled&&msg.textContent)
 assert(validContact('010-1234-5678','82'));assert(!validContact('+8210123','82'))
 restart()
 const initial=reports.length
 for(const text of ['!!야','안녕하세요','asdfgh','こんにちは','你好']){
   q.value=text;req.onsubmit(event)
   assert(unknownItem.open&&!found.open&&!current&&candidates.length===0,text)
   refineItem.onclick();assert.equal(q.value,text);assert.equal(reports.length,initial)
 }
 req.onsubmit(event);unknownItem.oncancel(event);assert(!unknownItem.open)
 req.onsubmit(event);fileUnmatched.onclick();fileUnmatched.onclick()
 assert.equal(reports.length,initial+1);assert.equal(reports.at(-1).name,q.value)
 for(const known of ['ㅋㅋ가방ㅋㅋ','몽블랑','검은색','wallet','黒い財布','黑色钱包'])assert(recognized(known))
 console.log(uiLang,'edge cases OK')
 })()`)
}
}
check().catch(e=>{console.error(e);process.exitCode=1})
