const {chromium}=require("playwright"),assert=require("node:assert/strict"),path=require('node:path'),fs=require('node:fs');
(async()=>{
 const file=path.resolve('handoff/CalibStudio_Mono_Codex_v1.0/reference/CalibStudio_v2.0.html')
 assert(fs.existsSync(file),'Missing offline V2 workbench')
 const browser=await chromium.launch({channel:'msedge',headless:true})
 try{
 const ctx=await browser.newContext({viewport:{width:1440,height:900},offline:true}),p=await ctx.newPage(),errors=[];
 p.setDefaultTimeout(3000)
 p.on('pageerror',e=>{console.log(e);errors.push(e.message)})
 p.on('request',r=>{if(/^https?:/.test(r.url()))errors.push(r.url())})
 const url=require('node:url').pathToFileURL(file).href
 if(process.argv.includes('--gallery')){
   await p.goto(url.replace('.html','_gallery.html'))
   const photos=p.locator('figure img')
   assert.equal(await photos.count(),26)
   await photos.evaluateAll(items=>Promise.all(items.map(img=>{img.loading='eager';return img.decode()})))
   await photos.nth(5).click();await p.locator('dialog[open] img').click()
   await p.locator('header a').last().click();await p.waitForURL(url)
   await p.locator('#metrics').waitFor()
   assert.deepEqual(errors,[]);console.log('PASS gallery 26 screenshots, lightbox and local workbench link');return
 }
 await p.goto(url)
 const click=s=>p.locator(s+':visible').first().click(), act=async a=>click((await p.locator('dialog[open]').count()?'dialog[open] ':'')+'[data-a="'+a+'"]'),snap=async n=>{await p.waitForTimeout(200);await p.screenshot({path:'build/proto-test/'+n+'.png'})}
 await snap('mono')
 assert.equal(await p.locator('#metrics button').count(),5)
 assert.match(await p.locator('#metrics').innerText(),/0.299/)
 await p.keyboard.press('ArrowRight'); await act('view:1');await act('view:2');await act('view:3');await act('focus');await act('focus')
 for(let v of [4,5,6,7]){await act('view:'+v);await snap('mono'+v)}
 await act('view:0')
 for(const a of ['rig','vi','joint','lc','li','verify']){
   await act('module:'+a); await snap(a);
   assert.equal(await p.locator('#metrics button').count(),5)
   for(const b of await p.locator('#views [data-a^="view:"]').all()) await b.click()
 }
 for(const a of ['import','capture','target','device','batch','report','trust','history','export','help','time','allan','bridge','release','project']){
   if(['target','time','allan','bridge','release'].includes(a)){await act('help');await click('dialog [data-a="'+a+'"]')}else await act(a)
   await p.locator('dialog[open]').waitFor()
   await snap(a)
   await p.keyboard.press('Escape')
 }
 await act('module:joint');await p.selectOption('[data-key="mode"]','2')
 await act('run');assert.match(await p.locator('dialog').innerText(),/成对外参派生/);await act('close')
 await act('module:mono');await act('run');await act('cancel')
 await act('project');await click('dialog [data-a="new"]');await act('create')
 assert.doesNotMatch(await p.locator('#metrics').innerText(),/0.299/)
 await act('module:rig');assert.deepEqual(await p.locator('#metrics strong').allTextContents(),Array(5).fill('—'))
 await act('import')
 await p.locator('#files').setInputFiles(path.resolve('data/sample/left01.jpg'))
 for(let j=1;j<4;j++)await act('iw:'+j)
 await act('commit')
 assert.match(await p.locator('#samples').innerText(),/left01/)
 const saved=p.waitForEvent('download');await act('save');const project=await (await saved).path()
 await act('project');await click('dialog [data-a="demo"]')
 await p.locator('#open').setInputFiles(project);await p.locator('#samples').getByText('left01.jpg').waitFor()
 await act('project');await click('dialog [data-a="demo"]')
 await act('help');await click('dialog [data-a="index"]');assert.equal(await p.locator('dialog tbody tr').count(),62);await act('close')
 await act('keep');await act('view:4');await p.waitForTimeout(150);assert.match(await p.locator('#hud').innerText(),/对照 A/);await act('disable');await act('applyOff:18');assert.match(await p.locator('#right').innerText(),/已过期/);await act('undo')
 for(let i of [0,1,3,2]){await act('all');await act('model:'+i);await act('view:3');await p.waitForTimeout(200)};await act('unc');await act('close')
 await act('target');await p.selectOption('[data-key="targetType"]','2');await act('close')
 await act('module:rig');await act('toggleEdge');await click('dialog [data-a^="applyEdge"]');await act('toggleEdge');await click('dialog [data-a^="applyEdge"]')
 await act('module:vi');await act('axis:0');await act('view:1');await act('best')
 await act('batch');await act('enqueue');await act('queue');await p.waitForTimeout(450);await act('queue');await act('close')
 await act('capture');await act('record');await act('record');await act('stopCapture');await act('close')
 await act('export');await snap('export');await act('ex:1');await act('ex:2');await act('ex:3')
 const dl=p.waitForEvent('download');await act('download');const data=JSON.parse(fs.readFileSync(await (await dl).path()));assert(data.prototype&&!data.deployable);await act('close')
 await act('module:mono')
 for(let width of [1366,1920,1140,820,390]){
   await p.setViewportSize({width,height:width===1366?768:940});await snap('width'+width)
   assert(await p.evaluate(()=>document.body.scrollWidth<=innerWidth+1))
 }
 assert.deepEqual(errors,[]);console.log('PASS offline navigation, main surfaces, project isolation, cancellation and responsive layouts')
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
