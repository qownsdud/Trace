const fs=require('fs')
const html=require('fs').readFileSync('dist/index.html','utf8'),assert=require('assert')
function element(){return {value:'x',children:[],selectedIndex:0,append(){},removeAttribute(){},setCustomValidity(text){this.error=text},reportValidity(){this.warned=this.error},setAttribute(){},focus(){},reset(){},showModal(){},close(){},replaceChildren(){this.innerHTML='';this.children=[]},insertRow(){let o=element();this.children.push(o);return o},insertCell:element}}
for(const m of html.matchAll(/\bid="?([a-zA-Z]+)/g))global[m[1]]=element()
global.document={querySelectorAll:()=>[],getElementById:id=>global[id],createElement:element}
const event={preventDefault(){}}
eval(html.split('<script>')[1].split('</script>')[0]+`
q.value='검은색 백팩';phone.value='';lostAt.value='A구역 대기실';req.onsubmit(event);originBox.value='출입구';originBox.oninput()
fs.writeFileSync('design/assets.json',JSON.stringify({staff:plan.innerHTML,route:mapView.innerHTML,icons:items.map(a=>art(a.i))}))
`)
