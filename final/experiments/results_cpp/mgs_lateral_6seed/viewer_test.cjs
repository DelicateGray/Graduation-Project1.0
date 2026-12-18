// Exercise selectors, target controls, jumps and redraws in a local synthetic DOM.
const vm=require("node:vm"), fs=require("node:fs"), assert=require("node:assert/strict");
const file=process.argv.includes('--test')?'audit/viewer_test.html':'三章逐帧轨迹对照.html';
let html=fs.readFileSync(file,'utf8');
const elements={}, requests=[];
const ctx=new Proxy({}, {get:(t,k)=>k in t?t[k]:(...a)=>{for(const v of a)if(typeof v==='number')assert(Number.isFinite(v));}});
class Element{
 constructor(){this.style={setProperty(){}};this.children=[];this.options=[];this.selectedIndex=-1;this.clientWidth=470;this.clientHeight=150;}
 get value(){return this.options.length?this.options[this.selectedIndex].value:this.v;}
 set value(v){this.v=v;}
 set innerHTML(text){this.children=[];for(const m of text.matchAll(/id="([^"]+)"/g)) elements[m[1]]=new Element();if(text.includes('<footer>'))this.append(new Element());}
 set length(n){this.options.length=n;this.selectedIndex=-1;}
 get lastChild(){return this.children.at(-1);}
 querySelector(){return new Element();}
 append(el){this.children.push(el);}
 add(o){this.options.push(o);if(this.selectedIndex<0)this.selectedIndex=0;}
 getContext(){return ctx;}
}
for(const m of html.split('<script>')[0].matchAll(/id="([^"]+)"/g))elements[m[1]]=new Element();
const box=vm.createContext({document:{getElementById(id){assert(id in elements,id);return elements[id]},createElement:()=>new Element()},Option:class{constructor(name,v){this.value=v;this.label=name}},window:{},requestAnimationFrame(f){requests.push(f);return 1;}});
try{
 vm.runInContext(html.split('<script>')[1].split('</script>')[0],box);
 const flush=()=>{while(requests.length)requests.shift()();};
 flush();let count=0;
 for(let s=0;s<elements.scene.options.length;s++){
  elements.scene.selectedIndex=s;elements.scene.onchange();flush();assert.equal(elements.seed.options.length,6);
  for(let i=0;i<6;i++){
   elements.seed.selectedIndex=i;elements.seed.onchange();flush();
   assert.equal(elements.key.children.length,3);assert.equal(elements.roads.children.length,3);
   for(const btn of elements.key.children){btn.onclick();flush();}
   if(elements.scene.value==='BR-02')for(const k of ['4','5','0']){elements.target.value=k;elements.target.onchange();flush();}
   for(const el of elements.roads.children)for(const btn of el.lastChild.children){btn.onclick();flush();}
   elements.next.onclick();flush();elements.prev.onclick();flush();
   elements.zoom.checked=!elements.zoom.checked;elements.zoom.onchange();flush();count++;
  }
 }
 assert.equal(count,process.argv.includes('--test')?12:60);console.log('Checked viewer logic for',count,'scene-seed groups');
}catch(e){console.error(e.message,e.stack.split('\n').filter(line=>line.length<160).slice(-9));process.exitCode=1;}
