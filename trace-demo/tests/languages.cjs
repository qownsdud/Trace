const assert=require('assert')
function element(){return {value:'x',children:[],selectedIndex:0,append(){},removeAttribute(){},setCustomValidity(text){this.error=text},reportValidity(){this.warned=this.error},setAttribute(){},focus(){},reset(){},showModal(){},close(){},replaceChildren(){this.innerHTML='';this.children=[]},insertRow(){let o=element();this.children.push(o);return o},insertCell:element}}
global.document={querySelectorAll:()=>[],getElementById:id=>global[id],createElement:element}
const event={preventDefault(){}}
for(const file of ['index','en','zh','ja','fr','es']){
const html=require('fs').readFileSync('dist/'+file+'.html','utf8')
for(const m of html.matchAll(/\bid="?([a-zA-Z]+)/g))global[m[1]]=element()
assert(html.includes('selected>'))
eval(html.split('<script>')[1].split('</script>')[0]+`
assert.deepEqual(items.map(a=>a.name),sampleNames[uiLang==="ko"?"ko":"en"])
switchMode(true);assert.equal(staffLocale.value,uiLang==="ko"?"index.html":"en.html");assert(language.hidden);switchMode(false);assert(!language.hidden);if(!["ko","en"].includes(uiLang)){assert(html.includes("Register a found item"));assert.deepEqual(locate("Information desk"),[410,218])}
for(const db of Object.keys(sampleNames)){
 dbLanguage.value=db;dbLanguage.onchange()
 assert.deepEqual(items.map(a=>a.name),sampleNames[db])
 for(const names of Object.values(sampleNames)){
   for(let i=0;i<5;i++){
     assert(matchRank(names[i],items[i].name)>0)
     for(let j=0;j<5;j++)if(i!==j)assert.equal(matchRank(names[i],items[j].name),0,names[i]+' vs '+items[j].name)
   }
 }
 for(const input of ['검은색 몽블랑 장지갑','Black Montblanc long wallet','黑色万宝龙长款钱包','黒いモンブランの長財布','Portefeuille noir Montblanc','Cartera negra Montblanc']){
   q.value=input;phone.value='';req.onsubmit(event)
   assert.equal(totalCandidates,1,input)
   assert.equal(current.i,4);assert.equal(item.textContent,sampleNames[uiLang][4])
   for(const name in places)assert.deepEqual(locate(name),places[name])
   found.close()
 }
}
console.log(uiLang,'OK')
`)
}
