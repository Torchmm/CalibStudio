const hint=(s,w=false)=>`<div class="hint ${w?'warn':''}">${s}</div>`, grid2=(...a)=>'<div class="grid2">'+a.join('')+'</div>'
const explain={mono:'外圈留出点不足，请在四角和边缘增加倾斜视图。',rig:'补拍连接薄弱相机对的同步组，至少保留一条独立闭环。',vi:'补录正反向平移和多轴变速转动，检查曝光中点。',lc:'补充不同距离、法向和高度的完整板面，保留独立姿态。',li:'检查逐点时刻，在多面环境中增加横移、俯仰与转弯。',joint:'核对共同时段，补采多向运动及有纹理、多平面的环境。',verify:'固定当前版本，在独立采集和实物基线上复核。'}
function matrix(){
 let c=Math.cos((S.rot+5)*rad),s=Math.sin((S.rot+5)*rad),x=(S.shift+120+(m=='rig'?S.edge*3:0))/1000
 return S.dir?[[c,s,0,-x*c],[-s,c,0,x*s],[0,0,1,0],[0,0,0,1]]:[[c,-s,0,x],[s,c,0,0],[0,0,1,0],[0,0,0,1]]
}
function direction(){let [u,v]=edges()[S.edge];let [a,b]=m=='rig'?['C'+u,'C'+v]:m=='vi'?['I','R']:m=='li'?['I','L']:['C0','L'];return 'T_'+(S.dir?b+'_'+a:a+'_'+b)}
function roiStats(){
 if(!S.roi)return ''
 let [x,y,w,h]=S.roi
 return block('测量区',pair('XY · 宽高',S.roi.join(' / '))+(real()?Object.entries(part).map(([k,t])=>{let pts=frames.flatMap((f,i)=>f.part==k&&!S.off.includes(i)?f.points:[]).filter(([,u,v])=>u>=x&&v>=y&&u<x+w&&v<y+h);return pair(t,pts.length?pts.length+' 点 · '+fx(Math.sqrt(pts.reduce((a,p)=>a+p[5]**2,0)/pts.length))+' px':'未验证')}).join(''):pair('显示抽样',cloudHit.filter(([u,v])=>u>=x&&v>=y&&u<x+w&&v<y+h).length+' 个可选点'))+btn('clearROI','清除选区'),'Scan')}
function inspector(){
 if(!P.demo)return block('数据来源',pair('源文件',P.data.length+' 项')+btn('import','导入或重连','FolderInput')+btn('device','设备与通道','Cpu'),'Database')+block('标定设置',btn('target','管理标定板','Grid3X3')+btn('options','求解配置','SlidersHorizontal')+hint('离线原型只预览本地文件。真实求解请使用桌面程序。',true)+btn('demo','切换到演示工程','Play'),'Settings2')
 let html=roiStats()
 if(real()){
 let grid=coverage(),f=frames[S.idx],params=Object.entries(B.K).sort(([a],[b])=>['fx','fy','cx','cy','k1','k2','p1','p2','k3','k4','xi','alpha','beta'].indexOf(a)-['fx','fy','cx','cy','k1','k2','p1','p2','k3','k4','xi','alpha','beta'].indexOf(b))
 html+=block('相机模型',select('model',models,P.model)+pair('标定板',btn('target',(P.board.type?targets[P.board.type]:'棋盘格')+'　'+P.board.cols+' × '+P.board.rows+'　'+P.board.mm+' mm','Grid3X3','tiny plain')),'Aperture',btn('all','四模型对比','ChartColumn','tiny plain'))
 if([3,4].includes(S.v))html+=block('虚拟针孔',field('视场 °',num('fov',S.fov,15,160))+field('偏航 °',num('yaw',S.yaw,-120,120))+field('俯仰 °',num('pitch',S.pitch,-90,90))+btn('rect','保存校正预览','Download'),'ScanEye')
 html+=block('内参估计',`<div class="kfield"><small>参数</small><small>${S.init?'手填值':'初始值'}</small><small>回放值</small><small>锁</small></div>`+params.map(([k,v])=>`<div class="kfield"><span>${k}</span>${S.init?num('manual:'+k,S.manual[k]??v,k=='alpha'?0:k=='beta'||k[0]=='f'?.00001:-50000,k=='alpha'?1:50000,.001):'<span>'+fx(B.initial[k],4)+'</span>'}<span class="teal" title="σ ${fx(B.unc.stddev[k],6)}">${fx(v,4)}</span>${ib('lock:'+k,S.locks[k]?'Lock':'LockOpen','锁定 '+k,S.locks[k]?'warn':'muted')}</div>`).join('')+row(btn('unc','标准差与相关性','ChartSpline','tiny plain')+gap+btn('profile','相机档案','Database','tiny plain')),'SlidersHorizontal',btn('edit',S.init?'结束编辑':'辅助编辑','Pencil',S.init?'tiny on':'tiny plain'))
 html+=block('空间覆盖',`<div class="heat">${grid.map((g,i)=>`<button data-a="cell:${i}" title="区域 ${i+1} · ${g.length} 帧" class="${g.includes(S.idx)?'hit':''}" style="background:${g.length?'rgba(21,194,160,'+Math.min(1,.17+g.length*.085)+')':'#273447'}">${g.length||'·'}</button>`).join('')}</div>`+pair('10 × 6 · 不同拟合帧数',grid.filter(x=>x.length).length+' / 60 格'),'Grid3X3',btn('view:6','三维板位姿','Box','tiny plain'))
 html+=block('角点检查',field('角点 ID',num('corner',S.corner,0,f.points.length-1))+field('箭头放大',select('gain',['1 ×','5 ×','13 ×','30 ×'],[1,5,13,30].indexOf(S.gain)))+field('超限提示 px',num('threshold',S.threshold,.01,10,.01))+pair('清晰度',fx(f.sharp,1))+pair('当前样本',part[f.part])+btn('roiGuide','框选测量区','Scan'),'Crosshair')
 }else{
 html+=block('上游版本',field('输入档案',select('profile',['机架 R · v03','单目 CAM 0 · v02','历史档案 · v01'],S.profile))+row(btn('profile','档案管理','Database','tiny')+btn('time','时钟质检','Clock3','tiny')),'GitBranch')
 if(m=='rig')html+=block('共视连接',field('相机数量',num('count',cams(),2,12))+field('配对方式',select('group',['触发序号','停稳姿态号','修正时间窗'],S.group))+field('参考相机',select('ref',seq(cams(),i=>'CAM '+i),S.ref))+field('当前边',select('edge',edges().map(([a,b])=>'C'+a+' ↔ C'+b),S.edge))+pair('基线',(120+S.edge*3)+' mm')+btn('toggleEdge',S.disabledEdges.includes(S.edge)?'恢复当前边':'停用当前边','Network')+hint(reachable().size<cams()?'图已断开，无法发布完整机架。':'点击节点切换参考系。边标签为组数及基线 mm。',reachable().size<cams()),'Network')
 if(['vi','li','joint'].includes(m))html+=block('时间对齐',pair(m=='li'?'δL · 雷达 → IMU':'δC · 相机 → IMU',`<b class="teal" id="dt">${fx(S.dt,2)} ms</b>`)+range('dt',S.dt,-20,20,.1)+row(['X','Y','Z'].map((x,i)=>btn('axis:'+i,x,'',S.axes[i]?'on':'')).join('')+gap+btn('best','应用候选峰','Check','tiny'))+field('偏移模式',select('clock',['自由估计','锁定当前值','共同触发'],S.clock))+row(btn('allan','噪声分析','Waves','tiny')+btn('time','候选峰','Activity','tiny')),'Clock3')
 if(m=='lc')html+=block('板面提取',field('板厚 mm',num('thick',S.thick||6,1,100))+field('距离阈值 mm',num('plane',S.plane||12,1,250))+btn('segment',S.seg?'恢复全部点':'自动分割预览','ScanSearch')+btn('target','标定板规格','Grid3X3')+hint('切至点云选板，按 Shift 框选。'),'Target')
 if(lvi()&&m!='verify')html+=block('点云显示',field('着色',select('color',['深度','逐点时间','线号','残差'],S.color))+field('采集段',select('session',['室内 · 01','室外 · 02','跨次对照'],S.session))+(m=='joint'?field('联合模式',select('mode',['有靶 · 共享轨迹','无靶 · 自然特征','仅成对变换派生'],S.mode))+field('相机贡献',select('contrib',['单路直接','四路直接','一路直接 · 三路派生'],S.contrib))+btn('view:5',derived()?'查看派生路径':'查看因子与变量','Workflow')+(derived()?hint('成对外参组合 · 无联合求解结果',true):''):'')+btn('cloudInfo','点字段与去畸变','Layers'),'Radar')
 if(m=='verify')html+=block('独立复核',field('证据集',select('group',['保留板姿态','跨次独立采集','PA-LVIO 下游'],S.group))+btn('release','整机验收矩阵','ClipboardList')+btn('bridge','外部基准对照','GitCompareArrows'),'ShieldCheck')
 else html+=block('空间变换',row(`<code>${direction()}</code>`+gap+ib('invert','ArrowLeftRight','交换方向')+ib('copy','Copy','复制演示矩阵'))+`<div class="pre">${matrix().map(r=>r.map(x=>fx(x,3).padStart(6)).join(' ')).join('\n')}</div>`+field('偏航扰动 °',num('rot',S.rot,-30,30,.1))+field('平移扰动 mm',num('shift',S.shift,-50,50,1))+btn('clearPerturb','复位手动试算','RotateCcw','tiny'),'Axis3D',badge(S.rot||S.shift?'手动试算':'示例 · m','warn'))
 }
 return html+block('质量与复核',hint(explain[m],true)+btn('trust','查看逐项依据','ShieldCheck'),'CircleAlert')
}
function details(){
 if(!P.demo&&S.tab!=5)return '<div class="pad">'+hint('本地预览尚无求解记录。保留文件清单，不显示示例结果。')+'</div>'
 if(S.tab==0)return `<div class="chartbox"><div class="between"><span>RMS · px　<small>点击柱形定位</small></span><span class="teal">● 拟合　<span class="blue">● 选模</span>　<span style="color:#ac9aff">● 留出</span>　<span class="warn">● 当前</span>　<span class="red">超限 ${S.threshold}</span></span></div><div class="grow"><canvas id="chart"></canvas></div></div>`
 if(S.tab==1)return tbl(['阶段','输入点','初始代价','结束代价','迭代','耗时','状态'],real()?B.stages.map((s,i)=>[['板位姿','焦距与主点','联合精化'][i],s.points,fx(s.initial_cost,2),fx(s.cost,2),s.iterations_cost_seconds.length,fx(s.time_s)+' s','函数容差停止']):['初始化','关联与精化','独立重算'].map((t,i)=>[t,3200-i*20,1200/(i+1),fx(31/(i+1)),8-i,fx(.51+i)+' s','演示']))
 if(S.tab==2)return real()?tbl(['相机模型','数据集','拟合 RMS','选模 RMS','留出 RMS','操作'],ids.map((id,i)=>[models[i],i?'广角 34 张':'普通 13 张',fx(DB[id].fit,5),fx(DB[id].select,5),fx(DB[id].hold,5),btn('model:'+i,i==P.model?'当前':'查看','','tiny')])):tbl(['参数','初值','当前试算','来源'],[['偏航 °',5,5+S.rot,'演示'],['平移 mm',120,120+S.shift,'演示'],['偏移 ms',m=='li'?-3:2,S.dt,'演示']])
 if(S.tab==3)return P.a[m]?(compareA()?btn('view:4','A/B 校正分屏','SquareSplitHorizontal'):'')+tbl(['指标','对照 A','当前','单位'],metrics.map(([k,v,u],i)=>[k,P.a[m].metrics[i][1],v,u])):'<div class="pad">'+btn('keep','将当前状态保存为 A','SquareSplitHorizontal')+'</div>'
 if(S.tab==4)return '<div class="pad stack">'+row(badge(S.dirty?'历史数据':'待复核','warn')+(real()?'留出 RMS '+fx(B.hold,6)+' px · '+frames.filter(f=>f.part=='holdout').length+' 张，按交错角点两折评分':'独立姿态和动态片段 · 示例，未实测')+gap+btn('trust','查看依据','ShieldCheck','tiny'),'wrap')+hint(explain[m],true)+'</div>'
 return tbl(['时间','模块','事件'],P.log.length?P.log.map(r=>r.map(esc)):[['—',mods[m][0],'暂无操作']])
}
const targets=['棋盘格','AprilGrid','ChArUco','对称圆点','非对称圆点']
function modal(title,body,type='',icon='Layers'){
 if(box&&title!='标定板编辑器'){P.board=box;box=null}
 if($('#toast'))document.body.append($('#toast'));D.className=type
 D.innerHTML=`<div class="bar">${icons(icon)}<h2>${title}</h2>${gap+badge(dataName(),real()?'teal':'warn')+ib('close','X','关闭')}</div><div class="body"><div class="stack">${body}</div></div>`
 if(!D.open)D.showModal();D.querySelector('.body').scrollTop=0
}
function notify(t){clearTimeout(toastTimer);const el=$('#toast');(D.open?D:document.body).append(el);el.textContent=t;toastTimer=setTimeout(()=>el.textContent='',2600)}
const card=(a,i,t,d)=>btn(a,`<b>${t}</b><small>${d}</small>`,i,'card')
function help(){
 const tools=[['project','FolderOpen','工程管理','新建、打开、保存、恢复'],['device','Cpu','设备与通道','设备树、档案与时钟'],['target','Grid3X3','标定板编辑器','五种靶标、尺寸与打印'],['import','FolderInput','导入向导','文件、目录、数据包、结果'],['capture','Radio','在线采集','预览、录制与补采引导'],['time','Clock3','时间质检','偏移候选、漂移与缺口'],['allan','Waves','IMU 噪声','静止、温漂与 Allan 方差'],['cloudInfo','Radar','点云检查','点时、线号及补偿状态'],['batch','Workflow','批量作业','队列、重试与命令行'],['bridge','Cable','适配与对照','ROS、Kalibr、iKalibr'],['history','History','版本与依赖','历史记录及影响链'],['report','FileText','报告中心','证据、版本与打印'],['export','Download','导出向导','参数、方向、兼容性'],['release','ClipboardList','整机验收','E01—E10 与双平台'],['index','ListTree','任务书索引','62 项任务与界面入口'],['classic','ExternalLink','V0.5 经典原型','保留原有演示与本地工具']]
 modal('功能导航',hint('V2.0 离线交互原型。单目回放来自已有求解记录，其他工作台使用隔离示例。所有导入仅保留在本机，演示结果禁止部署。')+'<div class="cards">'+Object.entries(mods).map(([k,[t,i,v]])=>card('module:'+k,i,t,v.slice(0,3).join(' · '))).join('')+'</div><h3>工程与工具</h3><div class="cards">'+tools.map(x=>card(...x)).join('')+'</div><small>← → 切帧　Space 播放　F 聚焦　Shift 拖动框选　Ctrl+Z 撤销　Ctrl+Y 重做　Esc 返回</small>','wide','Menu')
}
function trust(i=0){
 let has=P.demo&&!S.dirty,rs=[
 ['求解状态',has?real()?'实拍回放':'流程预演':'不可发布',!P.demo?'本地文件尚未求解':S.dirty?'输入、锁定项或上游版本改变':real()?B.source+' · '+B.stages.length+' 个阶段 · 函数容差停止':'仅演示，不具备真实残差记录','tab:1'],
 ['几何可观测性',has?'待复核':'未验证',has?(real()?'自由内参秩 '+B.unc.rank+' / '+B.unc.order.length+' · 仅限局部':m=='rig'?'可达 '+reachable().size+' 台 · '+metrics[3][1]+' 个独立环':'需检查多轴激励、弱方向与时钟一致性'):'缺少当前版本数据',real()?'view:5':'view:0'],
 ['独立精度',has?'待复核':'未验证',has&&real()?'留出 RMS '+fx(B.hold,6)+' px · 外圈无样本，P95 未验证':'需要真实独立留出组，不能用拟合误差替代','tab:4'],
 ['设备部署','禁止发布','缺少正式设备策略、外圈与独立实物测量证据。','release']]
 modal('可信度检查',`<div class="between"><b>${mods[m][0]}</b>${badge('V'+P.revision+' · '+(P.demo?'未验证设备':'未求解'),'warn')}</div>`+hint(explain[m],true)+rs.map(([name,status,desc,a],j)=>block(name,`<p>${esc(desc)}</p>`+btn(a,'定位证据','ArrowUpRight','tiny'),j==i?'Target':'ShieldCheck',badge(status,'warn'))).join('')+btn('capture','查看补采引导','Radio','link'),'drawer','ShieldCheck')
}

let wizard=0,sourceType=0,kind=0,deviceType=0,output=0,exportStep=0,capture={active:false,paused:false,n:0,segment:1},preview=[],prefs={},options=['JSON','YAML','CSV','HTML 报告','PDF 打印','OpenCV','ROS CameraInfo','Kalibr','VINS-Fusion','ORB-SLAM3','PA-LVIO']
const menu=(k,arr,v=0)=>`<div class="tabs">${arr.map((t,i)=>btn(k+':'+i,t,'',i==v?'active':'')).join('')}</div>`
const steps=(names,i)=>'<div class="steps">'+names.map((n,j)=>`<span class="${i==j?'active':''}">${j+1}　${n}</span>`).join('')+'</div>'
function imp(){
 let f=files[0],desc=files.map(f=>[esc(f.webkitRelativePath||f.name),fx(f.size/1024,1)+' KB',/\.(png|jpe?g|webp|bmp)$/i.test(f.name)?'原图':/\.csv$/i.test(f.name)?'表格':'清单 · 需原生解码'])
 const first=menu('source',['文件','文件夹','数据包','已有标定'],sourceType)+`<div class="drop" id="drop">${icons('Upload')}<h3>拖放文件到此处</h3><p>${['JPG · PNG · WebP · 视频 · IMU CSV · PCD / XYZ','含 cam0、cam1、imu、lidar 子目录','ROS 1 bag · ROS 2 SQLite / MCAP · sbin 需 SDK','JSON · YAML · CameraInfo · Kalibr'][sourceType]}</p><br>${btn(sourceType==1?'folder':'browse','选择'+['文件','文件夹','数据包','参数文件'][sourceType],'FolderOpen','link')}</div>`+(files.length?tbl(['相对路径','大小','预览'],desc.slice(0,8)):'')+hint('原型可在浏览器内预览本地图片并保存输入清单。视频、点云、数据包与外部参数仅预演映射，解码和标定需原生后端。')
 let body=[first,grid2(block('通道映射',field('传感器',select('channel',['cam0','cam1','imu0','lidar0'],prefs.channel))+field('时刻来源',select('clockSrc',['header','触发 ID','文件名','主机到达'],prefs.clockSrc))+field('角速度',select('unit',['rad/s','deg/s'],prefs.unit))+field('加速度',select('acc',['m/s²','g'],prefs.acc)),'Cable'),block('样本预览',preview.length?preview.map(p=>`<img class="capture" style="height:75px" src="${p}">`).join(''):esc(f?.name||'无文件')+hint('缺少加速度时，仅可进入角速度对齐诊断。')+btn('bridge','数据桥能力'),'Scan')),block('采集属性',field('类型',select('acq',['静态板','动态整机','IMU 静止','无靶自然特征'],prefs.acq))+field('分组依据',select('split',['采集段','姿态号','触发计数'],prefs.split))+field('标定板',select('boardtype',targets,P.board.type))+field('用途',select('purpose',['拟合','选模','独立留出'],prefs.purpose)),'Settings2'),block('导入确认',pair('候选文件',files.length+' 项')+pair('可预览图像',files.filter(x=>x.type.startsWith('image/')).length+' 张')+pair('通道',['cam0','cam1','imu0','lidar0'][prefs.channel||0])+hint('确认后进入独立本地工程。未重新连接的照片仅显示清单，不会套用演示内参。',true),'FileCheck2')][wizard]
 modal('导入数据',steps(['选择来源','通道映射','分组与靶标','建立索引'],wizard)+body+row(btn('close','取消')+gap+(wizard?btn('iw:'+(wizard-1),'上一步','ChevronLeft'):'')+btn(wizard==3?'commit':'iw:'+(wizard+1),wizard==3?'确认导入':'下一步','ArrowRight','primary','选择文件后继续',!files.length)),'','FolderInput')
}
function target(){
 let b=P.board,i=b.type
 modal('标定板编辑器',grid2(block('靶标参数',field('类型',select('targetType',targets,i))+field(i?'横向数量':'内角点列',num('cols',b.cols,3,30))+field(i?'纵向数量':'内角点行',num('rows',b.rows,3,30))+field('间距 mm',num('mm',b.mm,1,200,.1))+pair('有效 ID','0 – '+(b.cols*b.rows-1))+hint('编号示意 · 编码图案不含真实字典。原型不提供可用于测量的打印靶。',true),'Ruler'),block('编号预览','<canvas id="board" style="width:100%;height:230px"></canvas>'+pair('图样',(b.cols+(i?0:1))+' × '+(b.rows+(i?0:1))),'Grid3X3'))+row(btn('template','保存模板','FileDown')+btn('print','打印示意','Printer')+gap+btn('boardApply','应用设置','Check','primary')),'','Grid3X3')
 const {a,w,h}=setup($('#board')),cols=b.cols+(!i?1:0),rows=b.rows+(!i?1:0),z=Math.min((w-18)/cols,(h-18)/rows)
 a.fillStyle='#eef4fa';a.fillRect(0,0,w,h)
 for(let y=0;y<rows;y++)for(let x=0;x<cols;x++){let X=(w-z*cols)*.5+x*z,Y=(h-z*rows)*.5+y*z;a.fillStyle='#122232'
 if(i>=3)dot(a,X+z*(i==4&&y%2?.78:.46),Y+z*.5,z*.24,'#142332')
 else if((x+y)%2==0||i==1)a.fillRect(X,Y,z*(i==1?.85:1),z*(i==1?.85:1))
 if(i||x*y)text(a,i?X+z*.45:X,(i?Y+z*.57:Y+2),String(i?y*cols+x:(y-1)*(cols-1)+x-1),'#fc813e',Math.min(11,z*.43),'center')}
}
function capturePanel(){
 modal('在线采集 · 录制预演',hint('使用内置样本回放采集流程。不会访问相机、连接设备或写入硬件。',true)+grid2(`<div class="stack"><img class="capture" id="live" src="${P.demo?src(B.frames[capture.n%B.frames.length]):''}" alt="无预览流">${row(badge(capture.active?capture.paused?'已暂停':'录制演示':'待机','warn')+'<code id="elapsed"></code>'+gap+'段 '+capture.segment)}${meter(capture.n%101)}</div>`,block('采集计划',field('任务',select('task',Object.values(mods).map(v=>v[0]),prefs.task??Object.keys(mods).indexOf(m)))+field('设备',select('sensor',['USB · CAM 0','RTSP · 预览','ROS 1','ROS 2','多路同步'],prefs.sensor))+field('时钟',select('stamp',['设备时间','PPS / 触发','主机接收'],prefs.stamp))+field('分辨率',select('resolution',['1280 × 800','1920 × 1080'],prefs.resolution))+field('帧率 Hz',num('fps',prefs.fps||30,1,120))+field('曝光 ms',num('exposure',prefs.exposure||6,1,100))+tick('retain','自动保留有覆盖增益的姿态',prefs.retain??true),'Radio'))+hint('采集引导 · '+explain[Object.keys(mods)[prefs.task]||m])+row(btn('device','设备设置','Cpu')+gap+btn('record',capture.active?capture.paused?'继续':'暂停':'开始预演',capture.active&&!capture.paused?'Pause':'Play','primary','需演示工程',!P.demo)+btn('stopCapture','停止并分段','Square','','',!capture.active)),'','Radio')
 updateCapture()
}
function updateCapture(){if($('#elapsed'))$('#elapsed').textContent=pad(Math.floor(capture.n/60))+':'+pad(capture.n%60)+' · '+capture.n+' 帧';if($('#live')&&P.demo)$('#live').src=src(B.frames[capture.n%B.frames.length])}
function devices(){
 let rows=['CAM 0','CAM 1','CAM 2','CAM 3','IMU 0','LiDAR 0'].map((x,i)=>[x,i<4?models[i]:i==4?'六轴 · 200 Hz':'32 线 · 10 Hz',i==0?'USB':i<4?'RTSP':'ROS 2',P.demo?'示例通道':'未连接',btn(i<4?'profile:'+i:i==4?'allan':'cloudInfo','查看')])
 modal('设备与通道',menu('devices',['设备树','时钟源','数据桥'],deviceType)+(deviceType==0?tbl(['设备','模型 / 频率','协议','状态','配置'],rows):deviceType==1?timeInfo():bridgeInfo())+row(btn('import','重连数据','Cable')+btn('time','时间质检','Clock3')+gap+btn('capture','在线采集','Radio','primary')),'','Cpu')
}
const timeInfo=()=>hint('t_I = t_s + δs　·　参考 IMU 的 δI 为 0。驱动补偿已生效时，只应用剩余偏移。')+(P.demo?tbl(['通道 · 演示','频率','已补偿','剩余偏移','间断'],[['cam0','30 Hz','0 ms','+2 ms','0'],['imu0','200 Hz','—','0 ms','1'],['lidar0','10 Hz','−1 ms','−2 ms','0']]):hint('无真实时间统计'))+pair('原始雷达 1.000 s','IMU 0.997 s　↔　相机 0.995 s · 符号示例')
const bridgeInfo=()=>tbl(['目标','接口与兼容性','运行状态'],[['ROS 1 / ROS 2','bag · SQLite3 · MCAP','需独立数据桥'],['Kalibr','T_cam_imu · δC 秒制','未运行'],['iKalibr','LVI 跨后端对照','未运行'],['Livox / .sbin','消息定义 / 指定版本 SDK','需原生驱动'],['VINS-Fusion / ORB-SLAM3','按锁定版本做目标加载','未验证'],['PA-LVIO','保持同包、同初始化，禁用在线标定','未验证']])
function diagnostics(a){
 const use=(k,v,t)=>btn('jump:'+k+':'+v,t,'ArrowUpRight','link')
 if(a=='time')modal('时间与通道质检',timeInfo()+block('分窗诊断',pair('时间语义','曝光中点 · 扫描起始 · 设备时刻')+pair('漂移','固定 0 ppm · 需真实分窗复核')+hint('设备重启、时间回跳或触发重新编号应切分为独立记录。')+row(use('vi',1,'相机时差扫描')+use('li',4,'雷达时差扫描')),'Clock3'),'','Clock3')
 if(a=='allan')modal('IMU 噪声与静止分析',block('惯性输入',field('角速度单位',select('unit',['rad/s','deg/s'],prefs.unit))+field('加速度单位',select('acc',['m/s²','g'],prefs.acc))+pair('静止检测','方差 · 重力幅值 · 饱和')+pair('诊断项','温漂 / 轴向 / 尺度 / 零偏随机游走'),'Activity')+hint('Allan 曲线为示意。真实噪声参数需足够长的静止记录。',true)+row(use('vi',3,'查看静止段')+use('vi',4,'Allan 方差')),'','Waves')
 if(a=='cloudInfo')modal('点云与逐点时刻',tbl(['字段','单位','说明'],[['scan_ns','ns','扫描时间戳'],['offset_ns','ns','点时相对扫描起始'],['x / y / z','m','原始传感器坐标'],['ring / intensity','—','线号与强度'],['source_index','—','显示抽样可回查原始点']])+field('扫描状态',select('comp',['原始扫描','已补偿 · 禁止二次补偿','未知 · 不可发布'],prefs.comp))+hint('PCD / XYZ / PointCloud2 / Livox。缺少点时只能做静态预览。')+row(use('lc',1,'静态选板')+use('li',0,'去畸变对比')),'','Radar')
 if(a=='bridge')modal('外部适配与对照',bridgeInfo()+hint('原生 CPU 后端与外部工具分离。此离线原型未连接 ROS、WSL、设备或外部进程。')+btn('batch','查看作业描述','Terminal'),'','Cable')
 if(a=='release')modal('整机验收 · E01–E10',hint('此页按 V2.0 验收矩阵展示设备证据缺口。仅单目公开照片具备实拍回归记录，其他实机流程尚未验收。',true)+tbl(['编号','验收场景','状态','查看'],DB.gates.map(([id,d,t],i)=>[id,`<div style="white-space:normal;min-width:260px">${esc(d)}</div>`,badge(i?'未验证':'部分记录','warn'),btn(['module:mono','module:rig','module:vi','module:lc','module:li','module:joint','capture','bridge','project','report'][i],'前往')]))+pair('平台能力','Windows x64 · 单目回归　/　Ubuntu · 未测')+btn('report','查看验收报告','FileText'),'wide','ClipboardList')
}
function jobPanel(){
 modal('批处理与作业队列',row(select('jobModule',Object.values(mods).map(x=>x[0]),prefs.jobModule??Object.keys(mods).indexOf(m))+btn('enqueue','加入队列','Plus')+gap+btn('queue',batchTimer?'暂停队列':'运行预演',batchTimer?'Pause':'Play','primary','',!queue.length),'wrap')+(queue.length?tbl(['作业','模块','状态','进度','操作'],queue.map((j,i)=>[pad(i+1),mods[j.k][0],j.stop?'已取消':j.n==100?'预演完成':batchTimer?'等待 / 执行':'暂停',j.n+'%',btn('job:'+i,j.stop||j.n==100?'重试':'取消')])):hint('选择任务加入队列。演示与真实作业隔离，暂停后可从当前进度继续。'))+block('作业描述预览',`<div class="pre">${esc(JSON.stringify({prototype:true,project:P.name,tasks:queue.map(t=>t.k)},null,2))}</div>`+btn('saveQueue','下载队列说明','FileDown'),'Terminal'),'','Workflow')
}
function reportHTML(){
 return `<h2>${esc(P.name)}　/　${mods[m][0]}</h2><small>CalibStudio V2.0 · ${dataName()} · 非设备发布文件</small>`+tbl(['指标','数值','单位'],metrics)+hint(explain[m],true)+(real()?pair('实拍来源','OpenCV 公开棋盘数据 · 假设格长 30 mm')+pair('模型',models[P.model])+pair('留出 RMS',fx(B.hold,6)+' px')+`<div class="pre">${B.run}</div>`:'')+pair('状态',S.dirty?'输入已变更，指标只供历史复核':'未获设备部署许可')
}
function exportPanel(){
 const unsupported=output>4
 modal('导出标定结果',steps(['选择范围','目标与方向','检查兼容性','保存预览'],exportStep)+[
 block('运行版本',pair('版本','V'+P.revision+'　'+dataName())+field('范围',select('scopeOut',['当前模块','整机清单','仅输入清单'],prefs.scopeOut))+pair('工作台',mods[m][0]),'History'),
 block('目标格式',field('文件类型',select('output',options,output))+field('方向',select('outDir',['当前方向','逆变换'],prefs.outDir))+tick('privacy','移除本地绝对路径',true),'FileDown'),
 block('发布前检查',pair('来源',dataName())+pair('格式',options[output])+pair('设备包','禁止发布')+hint(unsupported?'此目标需锁定原生适配器及版本回读。DS / EUCM 不可直接填入 OpenCV 畸变数组。已阻止不完整转换。':'仅导出带 prototype 标识的预览或输入清单。未验证、过期和手动试算均不可作为设备参数。',true),'ShieldCheck'),
 hint('文件仅供界面复核。结果预览会包含来源、当前模块、单位与限制。')+btn('download','保存 '+options[output],'Download','primary')][exportStep]+row(btn('close','取消')+gap+(exportStep?btn('ex:'+(exportStep-1),'上一步'):'')+(exportStep<3?btn('ex:'+(exportStep+1),'下一步','ArrowRight','link','目标格式需真实适配器',unsupported&&exportStep==2):'')),'','Download')
}
