const DB=JSON.parse(document.querySelector('#payload').textContent),$=s=>document.querySelector(s),D=$('#dialog'),app=$('#app')
const esc=x=>String(x??'').replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;').replaceAll('"','&quot;').replaceAll("'","&#39;")
const icons=k=>k?`<svg class="ico" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${DB.icons[k]||DB.icons.CircleDot}</svg>`:''
const btn=(a,t='',i='',c='',tip='',dis=false)=>`<button data-a="${a}" class="${c}" title="${esc(tip||t)}" aria-label="${esc(t||tip)}" ${dis?'disabled':''}>${icons(i)}${t}</button>`
const ib=(a,i,t,c='')=>btn(a,'',i,'sq plain '+c,t)
const badge=(t,c='teal')=>`<span class="tag ${c}">${t}</span>`,gap='<div class="grow"></div>',sep='<div class="sep"></div>'
const row=(html,c='')=>`<div class="row ${c}">${html}</div>`,pair=(t,v)=>`<div class="between"><small>${t}</small><span>${v}</span></div>`
const block=(t,html,i='Settings2',b='')=>`<div class="group"><div class="between"><h4>${icons(i)}${t}</h4>${b}</div>${html}</div>`
const seq=(n,f)=>Array.from({length:n},(_,i)=>f(i)),many=(n,f)=>seq(n,f).join(''),fx=(n,d=3)=>Number.isFinite(n)?n.toFixed(d):'—',pad=(n,l=2)=>String(n).padStart(l,'0'),clamp=(x,a,b)=>Math.max(a,Math.min(b,x))
const tbl=(keys,rows)=>`<div class="scroll"><table><thead><tr>${keys.map(x=>'<th>'+x+'</th>').join('')}</tr></thead><tbody>${rows.map(r=>typeof r=='string'?r:'<tr>'+r.map(x=>'<td>'+x+'</td>').join('')+'</tr>').join('')}</tbody></table></div>`
const select=(name,opts,k=0,c='')=>`<select data-key="${name}" aria-label="${name}" class="${c}">${opts.map((x,i)=>`<option value="${i}" ${i==k?'selected':''}>${esc(x)}</option>`).join('')}</select>`
const field=(n,el)=>`<label class="formline">${n}${el}</label>`,num=(k,v,min,max,step=1)=>`<input data-key="${k}" type="number" value="${v}" min="${min}" max="${max}" step="${step}">`
const tick=(k,label,on=true)=>`<label><input type="checkbox" data-key="${k}" ${on?'checked':''}>${label}</label>`,range=(k,v,min,max,step=1)=>`<input type="range" aria-label="${k}" data-key="${k}" min="${min}" max="${max}" step="${step}" value="${v}">`
const meter=n=>`<div class="meter"><i style="width:${clamp(n,0,100)}%"></i></div>`
const ids=['pinhole_radtan','opencv_fisheye','double_sphere','eucm'],models=['Pinhole · RadTan','OpenCV Fisheye','Double Sphere · 双球','EUCM · 扩展统一']
const mods={
 mono:['单目内参','Aperture',['角点','原图','残差','校正','分屏','覆盖','板位姿','径向误差'],['启用拟合图','全局 RMS','最大帧误差','空间覆盖','超限帧']],
 rig:['多目外参','Boxes',['共视拓扑','同步图像','极线校正','三维机架'],['可达相机','有效边','唯一同步组','独立环','留出预测 P95']],
 vi:['相机–IMU','Activity',['运动对齐','时差扫描','轨迹','静止分析','Allan 方差'],['共同时间','相机时差','三轴激励','陀螺残差','留出误差']],
 lc:['雷达–相机','ScanEye',['轮廓投影','点云选板','法向球','双视图'],['有效姿态','法向秩','平面距离','边界误差','留出误差']],
 li:['雷达–IMU','Radar',['去畸变对比','原始点云','补偿点云','轨迹','时差扫描','惯性'],['点时有效率','三轴激励','雷达时差','点面 P95','补偿厚度']],
 joint:['三传感器联合','Layers',['动态投影','补偿分屏','点云','共享轨迹','残差','因子图'],['有效运动段','视觉误差','点面误差','惯性残差','复核状态']],
 verify:['独立验证','ShieldCheck',['跨次对比','速度分组','法向分布','模态消融'],['留出运动段','跨次旋转差','杆臂差','时差变化','部署许可']]
}
const lens=['cam0','cam1','cam2','cam3'],part={fit:'拟合',select:'选模',holdout:'留出'},tints=['#62b5ff','#3ae1c0','#ffbf63','#ac9aff','#fc8084']
const startState=k=>({idx:k=='mono'?18:0,v:0,tab:0,off:[],disabledEdges:[],ref:0,edge:0,axes:[true,true,true],dt:k=='li'?-3:2,rot:0,shift:0,dir:0,color:0,profile:0,mode:0,group:0,session:0,fov:90,yaw:0,pitch:0,gain:13,threshold:.5,split:.5,roi:null,manual:{},locks:{},init:false,dirty:false,checked:false,seg:0,corner:0})
const project=(demo=true,name='广角实验台')=>({demo,name,model:3,k:'mono',data:[],board:{type:0,cols:8,rows:6,mm:30},pages:Object.fromEntries(Object.keys(mods).map(k=>[k,startState(k)])),a:{},versions:[],log:[],revision:1})
let P=project(),m,S,B,frames=[],metrics=[],scope=0,sort=0,checked=[],undo=[],redo=[],focusMode=false,zoom=1,pan=[0,0],spin=.52,pitch3=.32,play,run=null,toastTimer,box=null,files=[],images={},queue=[],timer,batchTimer,selection=null
const mono=()=>m=='mono',lvi=()=>['joint','lc','li','verify'].includes(m),real=()=>P.demo&&mono(),empty=()=>!P.demo&&!P.data.length
const derived=()=>m=='joint'&&S.mode==2
const dataName=()=>!P.demo?'本地工程':mono()?'实拍回放':'交互演示'
const src=f=>f.url||DB[B.data][f.file]
const log=t=>P.log.unshift([new Date().toLocaleTimeString('zh-CN'),mods[m][0],t])
const snapshot=()=>structuredClone({k:P.k,model:P.model,pages:P.pages,board:P.board,revision:P.revision})
function remember(){undo.push(snapshot());if(undo.length>50)undo.shift();redo=[]}
const selectionName=()=>frames[S.idx]?.file||'未选择'
const waves=(n,a=0)=>seq(n,i=>Math.sin(i*.6+a)*.4+Math.cos(i*.27+a)*.3+1)
function refresh(){
 m=P.k;S=P.pages[m];B=DB[ids[P.model]]
 frames=!P.demo?P.data:mono()?B.frames:seq(m=='rig'?18:12,i=>({id:m+'-'+pad(i+1),part:i>9?'holdout':'fit',file:(m=='rig'?'同步组 ':m=='lc'?'板姿态 ':m=='verify'?'复核段 ':'运动段 ')+pad(i+1),rms:.13+Math.abs(Math.sin(i*1.8+.3))*.23+(i==5?.24:0),desc:m=='rig'?'C'+edges()[S.edge][0]+' ↔ C'+edges()[S.edge][1]:m=='lc'?'法向偏角 '+(12+i*4)+'°':(['静止','正向','左转','俯仰','右转','加速','减速','横滚','正向','回环','反向','静止'][i])+'  ·  '+(i*5)+'–'+(i*5+5)+' s'}))
 S.idx=clamp(S.idx,0,Math.max(0,frames.length-1))
 const fit=frames.filter((x,i)=>x.part=='fit'&&!S.off.includes(i)),n=fit.length,max=Math.max(...fit.map(f=>f.rms)),e=edges().length-S.disabledEdges.length
 const vals={mono:[[n,'/ '+frames.length],[fx(B.fit),'px'],[fx(max),'px'],[fx(coverage().filter(x=>x.length).length/60*100,1),'%'],[fit.filter(f=>f.rms>S.threshold).length,'帧']],rig:[[reachable().size,'/ '+cams()],[e,'条'],[18-S.off.length,'组'],[e-cams()+components(),'个'],['0.482','px']],vi:[[60-S.off.length*5,'s'],['+2.00','ms'],['3 / 3','轴'],['0.017','rad/s'],['0.364','px']],lc:[[12-S.off.length,'/ 12'],[3,'/ 3'],['4.28','mm'],['1.26','px'],['5.07','mm']],li:[['99.8','%'],['3 / 3','轴'],['−3.00','ms'],['8.41','mm'],['6.2','← 19.5 mm']],joint:[[12-S.off.length,'/ 12'],['0.318','px'],['5.63','mm'],['0.018','rad/s'],['待复核','']],verify:[[3,'段'],['0.12','°'],['2.84','mm'],['0.27','ms'],['未放行','']]}
 if(derived())vals.joint=[['—',''],['—',''],['—',''],['—',''],['仅派生','']]
 metrics=mods[m][3].map((name,i)=>[name,...(!P.demo||!derived()&&S.dirty&&[1,4].includes(i)&&m!='rig'?['—','']:vals[m][i])])
}
const cams=()=>2+(P.pages.rig?.count??2)
function edges(){let n=cams();return n==2?[[0,1]]:seq(n,i=>[i,(i+1)%n]).concat(n>3?[[0,2]]:[])}
function reachable(ref=P.pages.rig.ref){let z=new Set([ref]);for(let i=0;i<cams();i++)edges().forEach(([a,b],j)=>{if(!P.pages.rig.disabledEdges.includes(j)&&(z.has(a)||z.has(b))){z.add(a);z.add(b)}});return z}
function components(){let all=new Set(),n=0;for(let i=0;i<cams();i++)if(!all.has(i)){n++;reachable(i).forEach(x=>all.add(x))}return n}
function coverage(){let cells=seq(60,()=>[]);if(!real())return cells;frames.forEach((f,i)=>{if(f.part!='fit'||S.off.includes(i))return;for(let [,x,y] of f.points){let c=Math.floor(x/(P.model?128:64))+10*Math.floor(y/(P.model?800:480)*6);if(cells[c]&&!cells[c].includes(i))cells[c].push(i)}});return cells}
function spark(values,color){
 if(values.length<2)return ""
 let lo=Math.min(...values),h=Math.max(...values)-lo||1,p=values.map((v,i)=>[i*82/(values.length-1),24-(v-lo)/h*21].join(',')).join(' ')
 return `<svg class="spark" viewBox="-1 0 84 30"><polygon points="0,29 ${p} 82,29" fill="${color}" opacity=".09"/><polyline points="${p}" fill="none" stroke="${color}" stroke-width="1.6" stroke-linejoin="round"/></svg>`
}
function trends(){
 const cells=coverage(),result=seq(5,()=>[])
 let n=0,ss=0,count=0,max=0,bad=0,covered=0
 frames.forEach((f,i)=>{
  if(f.part!='fit'||S.off.includes(i))return
  n++;count+=f.points.length;ss+=f.rms**2*f.points.length
  max=Math.max(max,f.rms);covered+=cells.filter(c=>c[0]==i).length
  if(f.rms>S.threshold)bad++
  ;[n,Math.sqrt(ss/count),max,covered,bad].forEach((v,j)=>result[j].push(v))
 })
 return result
}
function toolbar(){
 const trend=real()?trends():null
 const nav=(k,t=mods[k][0])=>btn('module:'+k,t,mods[k][1],m==k||k=='joint'&&lvi()?'active':'')
 return `<header><div class="row brand">${icons('Aperture')}CalibStudio <sup>2.0</sup></div>${sep}<nav>${nav('mono')+nav('rig')+nav('vi')+nav('joint','LVI 联合')}</nav>${gap}${btn('project',esc(P.name).slice(0,18),'FolderOpen','plain','工程 · 新建 / 打开 / 保存')+badge(dataName(),real()?'teal':'warn')+btn('help','功能导航','Menu','plain')}</header>
 <div class="tools">${btn('import','导入数据','FolderInput','link')+btn('capture','在线采集','Radio')+sep+ib('new','FolderPlus','新建工程')+ib('open','FolderOpen','打开工程')+ib('save','Save','保存工程')+sep+ib('undo','Undo2','撤销 Ctrl+Z')+ib('redo','Redo2','重做 Ctrl+Y')+ib('reset','RotateCcw','恢复当前模块')+btn('keep','保存 A','SquareSplitHorizontal','plain')+btn('history','版本','History','plain')+btn('trust','可信度','ShieldCheck','plain')+gap+btn('device','设备','Cpu','plain')+btn('batch','批量','Workflow','plain')+btn('report','报告','FileText','plain')+sep+btn('run',run?'运行中':mono()?'自动标定':m=='verify'?'运行复核':derived()?'查看派生链':'开始标定','Play','primary',P.demo?'查看流程预演':'未连接桌面求解器',!!run||!P.demo)+btn('cancel','','Square','sq','取消作业',!run)+btn('export','导出标定结果','Download','link')}</div>
 ${lvi()?row(['lc','li','joint','verify'].map(k=>btn('module:'+k,mods[k][0],mods[k][1],k==m?'on':'plain')).join('')+gap+btn('module:vi','带入相机–IMU','ArrowUpRight','plain'),'sub'):''}
 <div id="metrics">${metrics.map(([t,v,u],i)=>`<button data-a="metric:${i}" title="查看${t}证据"><div><small><i class="dot" style="color:${tints[i]}"></i>${t}</small><strong style="color:${i==1||i==4?tints[i]:'var(--fg)'}">${v}</strong><em>${u}</em></div>${v=='—'?'':spark(real()?trend[i]:waves(22,i),tints[i])}</button>`).join('')}</div>`
}
function listing(){
 let seqs=frames.map((f,i)=>i).filter(i=>[true,frames[i].part=='fit',frames[i].part=='select',frames[i].part=='holdout',frames[i].rms>S.threshold,S.off.includes(i)][scope])
 if(sort)seqs.sort((a,b)=>sort==1?frames[b].rms-frames[a].rms:(frames[b].sharp||0)-(frames[a].sharp||0))
 return `<div class="bar">${icons('Images')}<h3>${mono()?'图像序列':m=='rig'?'同步组':m=='lc'?'板观测':'运动片段'}</h3>${badge(seqs.length,'blue')+gap+ib('device','ListTree','设备树')}</div>
 ${row(select('scope',['全部样本','仅拟合','仅选模','仅留出','超限','已停用'],scope)+select('sort',['采集序','误差 ↓','清晰度 ↓'],sort),'filter')}
 <div id="samples" class="scroll">${seqs.map(i=>{let f=frames[i];return `<div role="button" tabindex="0" class="listrow ${S.idx==i?'active':''} ${S.off.includes(i)?'off':''}" data-a="frame:${i}" title="${esc(f.file)}"><input aria-label="选择第${i+1}项" type="checkbox" data-key="pick:${i}" ${checked.includes(i)?'checked':''}>${(real()||f.url)?`<img src="${src(f)}" alt="">`:`<div class="thumb">${icons(m=='rig'?'Boxes':mono()?'FileText':m=='lc'?'ScanEye':'Activity')}</div>`}<div class="grow"><b class="cut" style="display:block">${esc(f.file)}</b><small class="cut">${S.off.includes(i)?'已停用':part[f.part]||'本地'} · ${esc(f.desc||f.points?.length+' 点')} ${real()?`<span class="${f.rms>S.threshold?'warn':''}">${fx(f.rms)} px</span>`:''}</small></div></div>`}).join('')||'<div class="pad muted">暂无匹配项</div>'}</div>
 ${row(btn('disable',checked.length?'启停所选 '+checked.length:'启停当前','EyeOff','', '查看影响',!frames.length)+btn('restore','恢复全部','RotateCcw'),'rail')}`
}
const titles=()=>[mono()?'逐帧误差':m=='rig'?'跨机预测':'残差分布','求解过程',mono()?'模型对比':'参数对比','A/B 对照','独立验证','日志']
function render(scroll=true){
 const y=$('#right .scroll')?.scrollTop||0,l=$('#samples')?.scrollTop||0
 refresh()
 app.innerHTML=toolbar()+`<main class="${focusMode?'focus':''}"><aside id="left">${listing()}</aside><article><section id="viewer"><div class="bar"><div class="views" id="views">${mods[m][2].map((n,i)=>btn('view:'+i,n,'',S.v==i?'on':'plain')).join('')}</div>${gap+ib('zoomout','Minus','缩小')+ib('zoomin','Plus','放大')+ib('fit','Scan','适应视图')+ib('focus',focusMode?'Minimize2':'Maximize2','聚焦 F')}</div><div id="stage"><canvas id="scene"></canvas><div class="overlay"><span>${real()?'CAM 0 · '+(P.model?'1280 × 800':'640 × 480'):P.demo?'DEMO  /  '+mods[m][0]:'LOCAL'}</span><span class="${S.dirty?'warn':'teal'}">${S.dirty?'输入已变更':esc(selectionName())}</span></div><div class="hud" id="hud">—</div></div>
 ${row(ib('prev','SkipBack','上一帧')+ib('play',play?'Pause':'Play','播放 / 暂停')+ib('next','SkipForward','下一帧')+`<code>${pad(frames.length?S.idx+1:0)} / ${frames.length}</code>`+range('index',S.idx,0,Math.max(1,frames.length-1))+(mono()?btn('one','1:1','','tiny plain'):'')+btn('focus',focusMode?'退出聚焦':'聚焦','Focus','tiny plain'),'timeline')}</section><section id="bottom"><div class="tabs">${titles().map((n,i)=>btn('tab:'+i,n,'',S.tab==i?'active':'')).join('')}</div><div class="scroll" id="detail">${details()}</div></section></article>
 <aside id="right"><div class="bar">${icons('SlidersHorizontal')}<h3>参数与配置</h3>${gap+badge(S.dirty?'已过期':P.demo?real()?'待复核':'演示':'未计算','warn')+ib('options','Settings2','求解设置')}</div><div class="scroll">${inspector()}</div></aside></main><footer>${icons('Database')}<span>${esc(P.name)} · V${P.revision}</span>${sep}<span class="teal">${mods[m][0]}</span><span class="cut grow" id="status">${esc(run?run.label:P.log[0]?.[2]||(P.demo?'交互原型 · 本地离线运行':'请导入数据'))}</span><span class="compact">← → 切帧　空格 播放　F 聚焦　? 导航</span>${btn('help','原型说明','CircleHelp','plain tiny')}</footer><div class="progress" id="progress"></div>`
 $('#right .scroll').scrollTop=y;$('#samples').scrollTop=l
 if(scroll){
  const el=$('#samples'),row=el?.querySelector('.active')
  if(row){let a=row.getBoundingClientRect(),r=el.getBoundingClientRect()
    if(a.top<r.top||a.bottom>r.bottom)el.scrollTop+=a.top-r.top-(r.height-a.height)/2}
 }
 if(!frames.length)$('#stage').innerHTML=`<div class="empty"><div>${icons('FolderInput')}<h3>等待导入数据</h3><p>导入本地文件，或进入离线演示工程。</p><br>${btn('import','导入数据','','primary')+' '+btn('demo','载入演示工程')}</div></div>`
 bindCanvas();draw()
}
