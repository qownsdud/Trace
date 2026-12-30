const html=require('fs').readFileSync('dist/index.html','utf8'),assert=require('assert')
function element(){return {value:'x',children:[],selectedIndex:0,append(){},removeAttribute(){},setCustomValidity(text){this.error=text},reportValidity(){this.warned=this.error},setAttribute(){},focus(){},reset(){},showModal(){},close(){},replaceChildren(){this.innerHTML='';this.children=[]},insertRow(){let o=element();this.children.push(o);return o},insertCell:element}}
for(const m of html.matchAll(/\bid="?([a-zA-Z]+)/g))global[m[1]]=element()
global.document={querySelectorAll:()=>[],getElementById:id=>global[id],createElement:element}
const event={preventDefault(){}}
eval(html.split('<script>')[1].split('</script>')[0]+`
const previous=q.placeholder;refreshExample();assert.notEqual(previous,q.placeholder);assert(items.some(a=>!a.ok&&q.placeholder==="예) "+a.name));q.value="가".repeat(50);q.oninput();assert.equal(charCount.textContent,"50 / 50자");assert(html.includes("maxlength=50 id=q"));bubble.style={setProperty(){}};help.onmouseenter();assert(!bubble.hidden);help.onmouseleave();assert(bubble.hidden)
assert(!html.match(/<input type=tel[^>]*required/))
const telPattern=new RegExp("^(?:"+html.match(/type=tel[^>]*pattern="([^"]+)"/)[1]+")$")
for(const [input,expected] of [['01012345678','010-1234-5678'],['010-1234-5678','010-1234-5678'],['021234567','02-123-4567'],['03112345678','031-1234-5678'],['+1 212 555 1234','+12125551234']]){
 assert.equal(formatPhone(input),expected);assert(telPattern.test(expected))
}
assert(!telPattern.test(formatPhone('0101234567')))
quickPlaces.onclick({target:{tagName:'BUTTON',textContent:'출입구'}})
assert.equal(lostAt.value,'출입구')
lostAt.value='면세점 앞';lostAt.oninput();phone.value=''
for(const [a,b,ok] of [["검은색 지갑","검은색 몽블랑 지갑",true],["검은색 몽블랑 장지갑","검은색 지갑",true],["검정 몽블랑 지갑","갈색 지갑",false],["검은색 몽블랑 지갑","블랙 구찌 지갑",false],["검정 반지갑","검정 장지갑",false],["블랙 지갑","검은색 백팩",false]]){assert.equal(!!matchRank(a,b),ok);assert.equal(matchRank(a,b),matchRank(b,a))}
assert.equal(contactNumber("010-1234-5678","82"),"+82 1012345678");assert.equal(formatPhone("2125551234","1"),"212-555-1234");assert.equal(contactNumber("+819012345678","81"),"+819012345678");assert.equal(contactNumber("","82"),"")
let n=0
for(const a of Object.values(places))for(const b of Object.values(places)){
 const path=pathBetween(a,b)
 assert(path.length);assert.equal(path[0],a);assert.equal(path.at(-1),b);n++
}
assert.deepEqual(locate('대기 공간 A'),[153,218])
assert.deepEqual(locate('1층 안내 데스크'),[410,218])
q.value='검은색 백팩';req.onsubmit(event)
assert(mapView.innerHTML.includes('#ed3928'))
originBox.value='출입구';originBox.oninput()
assert(mapView.innerHTML.includes('<polyline'))
global.DOMPoint=class{constructor(x,y){this.x=x;this.y=y}matrixTransform(){return this}}
mapView.getScreenCTM=()=>({inverse(){}})
mapView.onclick({clientX:660,clientY:210})
assert(mapView.innerHTML.includes('656,210'))
decide(true);restart()
objectName.value='우산';desk.value='1층 안내 데스크';add.onsubmit(event)
q.value='우산';req.onsubmit(event);assert.deepEqual(target,[410,218])
decide(false);assert.equal(reports.length,1)
assert.equal(reports[0].phone,'');assert.equal(reports[0].zone,'면세점 앞');dial.options=[{value:"82"},{value:"81"}]
phone.value="+819012345678";phone.oninput({});assert.equal(dial.value,"81")
restart();phone.value="";q.value="검은색 몽블랑 지갑";req.onsubmit(event)
assert.equal(current.name,"검은색 지갑");assert(matchNote.textContent.includes("일부"))
assert.equal(report.phone,"")
assert(matchRank("검은색 지갑","검은색 지갑")>matchRank("검은색 지갑","검은색 몽블랑 장지갑"))
for(const [x,y] of [['검은색','검은색 몽블랑 장지갑'],['몽블랑','검은색 지갑'],['검은색 흰색 줄무늬 지갑','흰색 지갑'],['보라색 파우치','파우치'],['작은 소지품','갈색 지갑'],['파우치','분실품']]){assert(matchRank(x,y)>0);assert.equal(matchRank(x,y),matchRank(y,x))}
assert.equal(matchRank('블랙','갈색 지갑'),0);assert.equal(matchRank('검정 가방','검정 지갑'),0);assert(matchRank('보라색 파우치','파우치')>matchRank('보라색 파우치','미상'))
found.close();q.value='지갑';req.onsubmit(event);assert.equal(totalCandidates,2);assert(matchNote.textContent.includes('1 / 2'));decide(false);assert(matchNote.textContent.includes('2 / 2'))
console.log('PASS',n)
`)
