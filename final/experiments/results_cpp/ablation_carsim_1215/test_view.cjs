const {chromium}=require("playwright");
const path=require("node:path"),{pathToFileURL}=require("node:url");
(async()=>{
const browser=await chromium.launch({channel:'chrome',headless:true,args:['--disable-background-networking']});
try {
const page=await browser.newPage({viewport:{width:1350,height:910}});
let errs=[];
page.on('pageerror', e=>errs.push(String(e)));
await page.goto(pathToFileURL(path.join(__dirname,'逐帧对比.html')).href);
await page.waitForSelector("tbody tr",{timeout:5000});
console.log(await page.locator('#note').textContent());
await page.screenshot({path:path.join(__dirname,'report_preview.png'),fullPage:true});
for(const sc of ['CI-7','BR-02','DN-01','LC-01','CO-01','CH-01','BS-01','CI-01']){
 await page.selectOption('#scene',sc);
 for(const id of (['CI-7','BR-02'].includes(sc)?['four','layer','main']:['main'])){
   await page.click('#'+id);
   const n=await page.locator('#body tr').count();
   if(n!==({four:8,layer:6,main:3})[id])throw Error(sc+' '+id+' row count '+n);
   await page.selectOption('#run','2'); await page.click('#one');
   await page.selectOption('#metric','2');
   await page.selectOption('#run','3');await page.click('#avg');
   await page.selectOption('#metric','1');
   const txt=await page.locator('body').innerText();
   if(/NaN|undefined|Infinity/.test(txt))throw Error(sc+' invalid data');
   await page.selectOption('#metric','0');
   await page.selectOption('#run','1');
 }
}
await page.setViewportSize({width:385,height:810});
await page.selectOption('#scene','BR-02');await page.click('#four');
await page.locator('#choices input').first().check();
await page.locator('#plot').hover();
if(await page.evaluate(()=>document.documentElement.scrollWidth>window.innerWidth+1))throw Error('mobile layout clipped');
if(errs.length)throw Error(errs.join('\n'));
console.log('all tabs, selectors, curves and layouts pass');
}finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
