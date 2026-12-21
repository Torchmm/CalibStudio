function closeBox(){if(box)P.board=box;if(D.open)D.close();box=null}
function saveFile(name,data,type='application/json'){
 let a=document.createElement('a');a.href=URL.createObjectURL(new Blob([typeof data=='string'?data:JSON.stringify(data,null,2)],{type}));a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500)
}
function saveProject(){
 const data=structuredClone(P);data.data.forEach(f=>delete f.url)
 saveFile('CalibStudio-V2-project.json',{prototype:'CalibStudio-2',state:data})
}
function stop(){clearInterval(play);play=null}
function switchTo(k,v){
 if(!mods[k])return
 stop();closeBox();P.k=k;S=P.pages[k];if(v!=null)S.v=v
 scope=sort=0;checked=[];focusMode=false;zoom=1;pan=[0,0];render()
}
function replace(p){
 clearInterval(run?.timer);run=null;stop();clearInterval(batchTimer);batchTimer=null;queue=[];undo=[];redo=[];capture={active:false,paused:false,n:0,segment:1};P=p;switchTo(p.k)
}
function changed(t){S.dirty=true;P.revision++;log(t+' · 已标为过期');render(false)}
function copy(s){if(!navigator.clipboard)return modal('手动复制','<textarea readonly>'+esc(s)+'</textarea>');navigator.clipboard.writeText(s).then(()=>notify('已复制 · 演示内容')).catch(()=>modal('手动复制','<textarea readonly>'+esc(s)+'</textarea>'))}
function launch(all=false){
 if(run||!P.demo)return
 if(derived())return modal('成对外参派生',pair('路径','相机 → IMU → 雷达')+pair('组合','T_LC = T_LI × T_IC')+hint('仅组合已有成对外参。没有联合优化或三传感器残差，需要单独验证。',true)+btn('module:verify','前往独立验证','ShieldCheck'))
 stop();closeBox();const task=m,version=P.revision
 let n=0,labels=['检查输入','冻结选择','初始化','联合精化','独立复核']
 let t=setInterval(()=>{
 if(!run)return
 if(version!=P.revision||task!=m){act('cancel');return}
 n+=4;run.label='流程预演 · '+labels[Math.min(4,Math.floor(n/20))]+'　'+n+'% · '+fx(n*.03,1)+' s'
 $('#status').textContent=run.label;$('#progress').style.width=n+'%'
 if(n>=100){clearInterval(t);run=null
 let text=S.dirty?'预演结束 · 输入已变更，需桌面后端重新求解':'流程预演结束 · 未执行新的标定计算'
 if(!S.dirty)P.versions.unshift({name:'V'+P.revision+' · '+mods[m][0],state:snapshot()})
 log(text);S.tab=all?2:1;render();notify(text)}
 },120)
 run={timer:t,label:'准备预演'};render(false)
}
function currentSnapshot(){return {name:'V'+P.revision+' · '+mods[m][0],state:snapshot(),metrics:structuredClone(metrics)}}
function historyPanel(){
 modal('版本与依赖',hint('对照 A 保存当前操作快照。恢复版本不生成新的实测数据。')+tbl(['版本','来源','操作'],P.versions.map((r,i)=>[esc(r.name),P.demo?'原型快照':'本地清单',btn('recover:'+i,'恢复')]))+row(btn('saveVersion','保存当前版本','Save')+btn('rollback','回滚 A','RotateCcw','','未保存对照 A',!P.a[m]))+block('依赖链',pair('相机档案','内参 → 机架 → 视惯 → LVI')+pair('点云时钟','逐点校正 → 雷达惯性 → LVI')+hint('变更相机档案时，只标记依赖该相机的结果。')+btn('invalidate','预演更换 CAM 2 档案','RefreshCw'),'GitBranch'),'','History')
}
function values(v){Object.assign(P,structuredClone(v));switchTo(v.k)}
function localImport(list){
 files=Array.from(list);preview.forEach(x=>URL.revokeObjectURL(x));preview=files.filter(f=>f.type.startsWith('image/')).slice(0,3).map(f=>URL.createObjectURL(f));wizard=0;imp()
}
function exportData(){
 let manifest=frames.map((f,i)=>({id:f.id,file:f.file,enabled:!S.off.includes(i),split:f.part}))
 const report={prototype:true,deployable:false,source:dataName(),version:P.revision,module:mods[m][0],stale:S.dirty,inputs:manifest}
 if(prefs.scopeOut!==2){
 report.metrics=metrics
 if(real())Object.assign(report,{recorded_run:B.run,recorded_parameters:B.K,uncertainty:B.unc})
 if(P.demo&&!mono())Object.assign(report,{direction:direction(),illustration:matrix()})
 if(prefs.scopeOut===1)report.modules=Object.values(mods).map(x=>x[0])
 }
 if(output==4)return act('print')
 if(output==3)return act('reportDownload')
 if(output==2)return saveFile('prototype.csv','\uFEFFprototype,id,file,enabled,split\n'+manifest.map(v=>['true',v.id,`"${String(v.file).replace(/^[=+@-]/,"'$&").replaceAll('"','""')}"`,v.enabled,v.split].join(',')).join('\n'),'text/csv')
 if(output<2)saveFile('preview.'+(output?'yaml':'json'),report)
}
function act(command){
 let [a,b,c]=command.split(':'),i=+b,frame=frames[S.idx]
 if(a=='close'){closeBox();return}
 if(a=='module')return switchTo(b)
 if(a=='jump')return switchTo(b,+c)
 if(a=='jointMode'){switchTo('joint',5);if(S.mode!=i){remember();S.mode=i;changed('联合模式变更')}return}
 if(a=='help')return help()
 if(a=='index'){
 let map={P:'project',M:'module:rig',D:'time',V:'module:vi',C:'module:lc',L:'module:li',J:'module:joint',U:'capture',X:'export',R:'release',T:'module:mono',P04:'import',P06:'target',P03:'batch',P05:'time',D02:'allan',D03:'cloudInfo',D04:'bridge',V04:'bridge',J07:'bridge',J08:'module:verify',X05:'batch',X02:'report',X04:'bridge',U03:'history',T07:'trust',T09:'export',
 M01:'jump:rig:1',M02:'jump:rig:2',M04:'jump:rig:3',M05:'jump:rig:2',M06:'jump:rig:3',
 D05:'jump:vi:1',D06:'jump:vi:2',V02:'jump:vi:2',V03:'jump:vi:0',V05:'jump:vi:1',
 C01:'jump:lc:1',C02:'jump:lc:2',C03:'jump:lc:3',L01:'jump:li:3',L02:'jump:li:2',L03:'jump:li:5',
 J02:'jointMode:0',J03:'jointMode:1',J04:'jump:joint:3',J05:'jump:joint:0',J06:'jump:joint:5',
 T01:'project',T02:'jump:mono:3',T03:'jump:mono:0',T06:'jump:mono:2',T08:'jump:mono:4',T11:'release'}
 return modal('V2.0 · 62 项任务索引',hint('按任务编号跳转到对应功能界面。此索引不代表实现或验收进度。')+tbl(['任务','名称','入口'],DB.tasks.map(([id,t])=>[id,esc(t),btn(map[id]||map[id[0]],'查看界面','ArrowUpRight')])),'','ListTree')
 }
 if(a=='classic'){
 modal('V0.5 经典原型','<iframe title="V0.5" sandbox="allow-scripts allow-downloads"></iframe>','classic')
 D.querySelector('iframe').srcdoc=new TextDecoder().decode(Uint8Array.from(atob(DB.classic),c=>c.charCodeAt(0)));return
 }
 if(a=='project')return modal('工程管理',grid2(card('new','FolderPlus','新建工程','空白工作台，不带示例值'),card('open','FolderOpen','打开工程','读取原型 JSON'),card('save','Save','保存工程','保存设置和清单，不拷贝原图'),card('demo','Aperture','演示工程','实拍回放与交互示例'))+btn('history','版本与依赖','History')+hint('重新载入或新建将替换当前视图。请先保存需要保留的操作。'),'','FolderOpen')
 if(a=='new')return modal('新建工程','<label>工程名称<input class="grow" maxlength="36" id="name" value="未命名工程"></label>'+hint('创建后清空当前演示视图。真实数据和示例分开保存。')+btn('create','新建空工程','Plus','primary'))
 if(a=='create'){let p=project(false,$('#name').value.trim()||'未命名工程');p.k=m;return replace(p)}
 if(a=='demo')return replace(project())
 if(a=='save')return saveProject()
 if(a=='open'||a=='browse'||a=='folder'){let el=$(a=='browse'?'#files':'#'+a);el.value='';el.click();return}
 if(a=='import'){files=[];wizard=0;sourceType=0;return imp()}
 if(a=='iw'){wizard=i;return imp()}
 if(a=='source'){sourceType=i;return imp()}
 if(a=='commit'){
 let p=project(false,'本地数据集');p.k=m;p.data=files.map((f,j)=>({id:'local-'+j,file:f.name,part:['fit','select','holdout'][prefs.purpose||0],desc:fx(f.size/1024,1)+' KB',url:f.type.startsWith('image/')?URL.createObjectURL(f):null}));p.pages[m].idx=0;return replace(p)}
 if(a=='device'){deviceType=0;return devices()}
 if(a=='devices'){deviceType=i;return devices()}
 if(a=='capture')return capturePanel()
 if(a=='record'){if(capture.active)capture.paused=!capture.paused;else{capture.active=true;capture.paused=false;capture.n=0}return capturePanel()}
 if(a=='stopCapture'){capture.active=false;capture.segment++;log('预演录制已停止，未写入设备文件');capturePanel();return notify('已关闭示例段 · 未生成真实文件')}
 if(a=='target'){box=structuredClone(P.board);return target()}
 if(a=='template')return saveFile('target-preview.json',{prototype:true,...P.board})
 if(a=='boardApply'){let b=structuredClone(P.board);P.board=box;remember();P.board=b;box=null;closeBox();return changed('靶标已调整')}
 if(['time','allan','cloudInfo','bridge','release'].includes(a))return diagnostics(a)
 if(a=='batch')return jobPanel()
 if(a=='enqueue'){queue.push({k:Object.keys(mods)[prefs.jobModule??Object.keys(mods).indexOf(m)],n:0,stop:false});return jobPanel()}
 if(a=='queue'){if(batchTimer){clearInterval(batchTimer);batchTimer=null}else batchTimer=setInterval(()=>{let j=queue.find(x=>!x.stop&&x.n<100);if(!j){clearInterval(batchTimer);batchTimer=null}else j.n+=10;if(D.open&&D.querySelector('[data-a="queue"]'))jobPanel()},350);return jobPanel()}
 if(a=='job'){let j=queue[i];if(j.stop||j.n==100){j.stop=false;j.n=0}else j.stop=true;return jobPanel()}
 if(a=='saveQueue')return saveFile('batch-preview.json',{prototype:true,queue})
 if(a=='report')return modal('报告中心',reportHTML()+row(btn('history','版本对比','History')+gap+btn('reportDownload','离线 HTML','Download')+btn('print','打印 / PDF','Printer','primary')),'','FileText')
 if(a=='reportDownload')return saveFile('CalibStudio-report.html','<!DOCTYPE html><meta charset="utf-8"><title>CalibStudio</title><style>body{font:15px/2 sans-serif;margin:6%}table{width:100%}th,td{text-align:left;border-bottom:1px solid #ccc}.between{display:flex;gap:20px}</style>'+reportHTML(),'text/html')
 if(a=='print'){if(D.querySelector('[data-a="download"]'))act('report');window.print();return}
 if(a=='export'){output=exportStep=0;return exportPanel()}
 if(a=='ex'){exportStep=i;return exportPanel()}
 if(a=='download')return exportData()
 if(a=='history')return historyPanel()
 if(a=='saveVersion'){P.versions.unshift(currentSnapshot());return historyPanel()}
 if(a=='invalidate'){remember();for(let k of ['rig','vi','joint','verify'])P.pages[k].dirty=true;P.revision++;log('CAM 2 档案变更 · 机架、视惯、LVI 结果已过期');closeBox();return render()}
 if(a=='recover'){remember();return values(P.versions[i].state)}
 if(a=='rollback'&&P.a[m]){remember();return values(P.a[m].state)}
 if(a=='trust')return trust()
 if(a=='run'||a=='previewRun')return launch(a=='previewRun')
 if(a=='cancel'){clearInterval(run?.timer);run=null;log('已取消 · 原有结果保持不变');render(false);return}
 if(a=='all'){S.tab=2;render(false);return modal('四模型 · 运行与对比',details()+hint('来自两组不同照片，不能按此表直接排名。点击查看可切到该模型的独立实拍记录。')+btn('previewRun','预演全部模型流程','Play','primary'),'','ChartColumn')}
 if(a=='unc'&&real()){
 let u=B.unc
 return modal('内参不确定度',hint('单坐标 σ ≈ '+fx(u.sigma_px,6)+' px　·　自由度 '+u.dof+'　·　局部秩 '+u.rank+'。拟合点独立同方差，假设板几何及锁定值精确。')+tbl(['参数','初始值','最终值','变化量','标准差 σ','最强相关'],u.order.map((k,j)=>{let [name,r]=u.order.map((t,i)=>[t,i==j?0:u.covariance[j][i]/(u.stddev[k]*u.stddev[t])]).sort((a,b)=>Math.abs(b[1])-Math.abs(a[1]))[0];return [k,fx(B.initial[k],6),fx(B.K[k],6),fx(B.K[k]-B.initial[k],6),fx(u.stddev[k],6),name+' · '+fx(r)]}))+hint('来源为原始单目实拍回放。手动试算和变更后的设置不参与这些数值。',true),'','ChartSpline')}
 if(a=='profile')return modal('相机档案',hint('匹配模型、分辨率、裁剪、对焦、变焦和机内校正。版本变更会标记下游结果。')+(P.demo?tbl(['相机','模型','分辨率','状态','操作'],models.map((x,i)=>['CAM '+i,x,i?'1280 × 800':'640 × 480','示例映射',btn('profileUse:'+i,'查看档案')])):hint('本地工程尚未绑定设备。'))+btn('history','版本与依赖','GitBranch'),'','Database')
 if(a=='profileUse'){switchTo('mono');return act('model:'+i)}
 if(a=='options')return modal('求解与筛选',field('求解器',select('engine',['原生 CPU','Kalibr · 外部对照','iKalibr · 外部对照'],prefs.engine))+field('最大迭代次数',num('iterations',prefs.iterations||100,1,500))+field('Huber 尺度 px',num('loss',prefs.loss||1.5,.1,20,.1))+field('独立验证',select('validation',['姿态组留出','独立采集段','仅拟合'],prefs.validation))+tick('fix','锁定上游相机内参',prefs.fix??true)+hint('此处只配置预演作业。已记录的求解值不会被改写。')+btn('close','完成','Check','primary'),'drawer','SlidersHorizontal')
 if(a=='toggleEdge'){
  const old=S.disabledEdges,restore=old.includes(S.edge)
  S.disabledEdges=restore?old.filter(i=>i!=S.edge):[...old,S.edge]
  const n=reachable().size,loops=edges().length-S.disabledEdges.length-cams()+components()
  S.disabledEdges=old
  return modal('共视边影响预览',pair('变更对象','CAM '+edges()[S.edge].join(' ↔ CAM '))+pair('变更后可达',n+' / '+cams())+pair('独立环',loops)+hint(n<cams()?'机架将断开，不能发布完整外参。':'此操作保留所有同步组。',n<cams())+btn('applyEdge:'+S.edge,restore?'确认恢复':'确认停用','Check','primary'))
 }
 if(a=='applyEdge'){
  remember();S.disabledEdges=S.disabledEdges.includes(i)?S.disabledEdges.filter(k=>k!=i):[...S.disabledEdges,i]
  closeBox();return changed('共视边变更')
 }
 if(a=='disable'){
  let picks=checked.length?checked:[S.idx];let off=picks.filter(x=>!S.off.includes(x)),old=S.off.slice(),before=coverage().filter(x=>x.length).length
  S.off=off.length?[...old,...off]:old.filter(x=>!picks.includes(x))
  let after=coverage().filter(x=>x.length).length,reached=reachable().size;S.off=old
  return modal('启停影响预览',pair('目标',picks.length+' 个 · '+(off.length?'停用':'恢复'))+hint(real()?'有效覆盖格 '+before+' → '+after+' / 60，原参数保留为历史结果。':m=='rig'?'变更后可达 '+reached+' / '+cams()+' 台。请检查连接和独立环。':'有效运动段和激励分布将发生变化，必须重新复核。',true)+'<label>原因<input class="grow" id="reason" value="质量复核"></label>'+row(btn('close','返回')+gap+btn('applyOff:'+picks.join(','),'确认变更','Check','primary')))
 }
 if(a=='applyOff'){let list=b.split(',').map(Number),off=list.some(x=>!S.off.includes(x)),reason=$('#reason').value;remember();S.off=off?[...new Set([...S.off,...list])]:S.off.filter(x=>!list.includes(x));checked=[];closeBox();return changed((off?'停用':'恢复')+'样本 · '+reason)}
 if(a=='roiGuide'){S.v=2;render();return notify('按住 Shift 并在原图上拖选矩形')}
 if(a=='rect'){let img=imageFor(frame);if(img.naturalWidth)mapped(img).toBlob(blob=>saveFile('rectified-preview.png',blob,'image/png'));return}
 if(a=='copy')return copy('PROTOTYPE '+direction()+' (m)\n'+matrix().map(r=>r.join(' ')).join('\n'))
 if(a=='metric'){if(!P.demo)return act('import');if(real()){if(i==0||i==4){scope=i?4:1;return render()}if(i==1)return act('tab:0');if(i==2)return act('frame:'+frames.indexOf(frames.filter((f,j)=>f.part=='fit'&&!S.off.includes(j)).sort((a,b)=>b.rms-a.rms)[0]));if(i==3)return act('view:5')}if(i==4)return act('tab:4');if(m=='rig')return act('view:0');if(i==1&&m=='vi')return act('view:1');return trust(i%4)}
 if(a=='play'){if(!frames.length)return;if(play)stop();else play=setInterval(()=>{if(!D.open)act('next')},700);return render(false)}
 if(a=='prev'||a=='next')return act('frame:'+((S.idx+(a=='next'?1:-1)+frames.length)%frames.length))
 if(a=='undo'||a=='redo'){let h=a=='undo'?undo:redo;if(!h.length)return notify('暂无可恢复操作');(a=='undo'?redo:undo).push(snapshot());return values(h.pop())}
 closeBox()
 if(a=='reset'){remember();P.pages[m]=startState(m);if(m=='mono')P.board={type:0,cols:P.model?8:9,rows:6,mm:30};log('已恢复模块');return switchTo(m)}
 if(a=='keep'){P.a[m]=currentSnapshot();P.versions.unshift(P.a[m]);S.tab=3;log('已保存对照 A')}
 if(a=='tab')S.tab=i
 if(a=='view'){S.v=i;zoom=1;pan=[0,0]}
 if(a=='frame'&&frames[i])S.idx=i
 if(a=='corner')S.corner=i
 if(a=='cell'){let g=coverage()[i];if(!g.length)return notify('该网格没有拟合观测，请在此位置补拍');S.idx=g[(g.indexOf(S.idx)+1)%g.length]}
 if(a=='focus')focusMode=!focusMode
 if(a=='fit'){zoom=1;spin=.52;pitch3=.32;pan=[0,0]}
 if(a=='zoomin'||a=='zoomout')zoom=clamp(zoom*(a=='zoomin'?1.2:1/1.2),.2,9)
 if(a=='one'&&imgBox){zoom/=imgBox.s;pan=[0,0]}
 if(a=='model'){remember();P.model=i;P.board={type:0,cols:i?8:9,rows:6,mm:30};P.pages.mono={...startState('mono'),idx:i?Math.min(33,S.idx):0};P.revision++;log('切换实拍记录 · '+models[i]);return switchTo('mono')}
 if(a=='restore'){remember();S.off=[];scope=0;return changed('恢复样本')}
 if(a=='edit'){S.init=!S.init;if(S.init)notify('手填数值只用于校正预览')}
 if(a=='lock'){remember();S.locks[b]=!S.locks[b];return changed('锁定设置改变')}
 if(a=='ref'){remember();S.ref=i;log('切换参考 CAM '+i)}
 if(a=='edge'){S.edge=i;S.v=1}
 if(a=='axis')S.axes[i]=!S.axes[i]
 if(a=='best'){remember();S.dt=m=='li'?-3:2;log('已应用候选偏移 · 预演')}
 if(a=='segment'){S.seg=!S.seg;S.v=1}
 if(a=='invert')S.dir=1-S.dir
 if(a=='clearPerturb'){S.rot=0;S.shift=0;S.dt=m=='li'?-3:2}
 if(a=='clearROI')S.roi=null
 render(['frame','cell','next','prev'].includes(a))
}

function update(el){
 let [k,z]=el.dataset.key.split(':'),x=el.type=='checkbox'?el.checked:+el.value
 if(el.type=='number'&&(!el.value||!Number.isFinite(x)||x<+el.min||x>+el.max)){notify('请输入有效范围内的数字');return}
 if(k=='pick'){let i=+z;if(x)checked.push(i);else checked=checked.filter(a=>a!=i);render(false);return}
 if(k=='scope')scope=x
 else if(k=='sort')sort=x
 else if(k=='model'||k=='ref'||k=='edge')return act(k+':'+x)
 else if(k=='index')S.idx=x
 else if(k=='gain')S.gain=[1,5,13,30][x]
 else if(k=='manual'){remember();S.manual[z]=x;return changed('手动试算 · 预览值已改变')}
 else if(k=='output'){output=x;return exportPanel()}
 else if(['targetType','cols','rows','mm'].includes(k)){P.board[k=='targetType'?'type':k]=k=='mm'?x:Math.round(x);return target()}
 else if(k=='count'){remember();S.count=Math.round(x)-2;S.ref=0;S.edge=0;S.disabledEdges=[];return changed('机架相机数已变更')}
 else if(k=='dt'){S.dt=x;draw();return}
 else if(D.open){prefs[k]=x;if(k=='task')capturePanel();if(k=='outDir'){S.dir=x}return}
 else{remember();S[k]=x;if(k=='mode'&&m=='joint')S.v=5;if(['mode','contrib','clock','group','profile','thick','plane','session'].includes(k))return changed('配置变更')}
 render(k=='index')
}
document.addEventListener('change',e=>{if(e.target.dataset.key)update(e.target)})
document.addEventListener('input',e=>{let el=e.target;if(el.type!='range')return
 if(el.dataset.key=='dt'){S.dt=+el.value;$('#dt').textContent=fx(S.dt,2)+' ms';draw()}
 if(el.dataset.key=='index'){S.idx=+el.value;draw();$('.timeline code').textContent=pad(S.idx+1)+' / '+frames.length}})
document.addEventListener('click',e=>{if(e.target.matches('input,select,option'))return
 let b=e.target.closest('[data-a]');if(b)act(b.dataset.a)
 else if(e.target===D){let r=D.getBoundingClientRect();if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)closeBox()}
})
document.addEventListener('keydown',e=>{
 if(D.open||e.target.matches('input,select,textarea'))return
 let action=({'ArrowLeft':'prev','ArrowRight':'next',' ':'play','f':'focus','F':'focus','?':'help','Escape':focusMode?'focus':''})[e.key]
 if(e.ctrlKey||e.metaKey)action=({z:e.shiftKey?'redo':'undo',y:'redo',s:'save',o:'open'})[e.key]
 if(e.key=='Enter'&&e.target.matches('.listrow'))action=e.target.dataset.a
 if(action){e.preventDefault();act(action)}
})
for(let k of ['files','folder'])$('#'+k).onchange=e=>localImport(e.target.files)
document.ondragover=e=>e.preventDefault()
document.ondrop=e=>{e.preventDefault();if(e.dataTransfer.files.length)localImport(e.dataTransfer.files)}
$('#open').onchange=async e=>{
 const file=e.target.files[0];if(!file)return
 try{
 let {prototype,state:p}=JSON.parse(await file.text())
 if(prototype!='CalibStudio-2'||!Object.hasOwn(mods,p.k)||!p.pages||!Array.isArray(p.data)||!ids[p.model])throw Error()
 function validate(o){if(typeof o=='string'&&/[<>"\u0000]/.test(o))throw Error();if(o&&typeof o=='object')for(let [k,v] of Object.entries(o)){if(['__proto__','constructor','prototype','url'].includes(k)||/[<>"']/.test(k))throw Error();validate(v)}}
 validate(p);replace(p);notify('已恢复原型工程 · 本地图片需要重新连接')
 }catch{notify('无法读取此工程，请选择 V2.0 原型 JSON')}
}
D.addEventListener('cancel',()=>{if(box)P.board=box;box=null})
setInterval(()=>{if(capture.active&&!capture.paused){capture.n++;updateCapture()}},1000)
window.addEventListener('resize',()=>requestAnimationFrame(draw))
for(const name of ['wide','sample'])for(let key of Object.keys(DB[name])){
 const b=atob(DB[name][key]),bytes=Uint8Array.from(b,c=>c.charCodeAt(0));DB[name][key]=URL.createObjectURL(new Blob([bytes],{type:'image/jpeg'}))
}
render()
