const rad=Math.PI/180,teal=tints[1],gold=tints[2],blue=tints[0],muted='#8fa5be'
const cache=new Map()
function setup(c){
 const {width:w,height:h}=c.getBoundingClientRect(),r=Math.min(devicePixelRatio,2)
 if(!w||!h)return null
 c.width=w*r;c.height=h*r;const a=c.getContext('2d');a.scale(r,r);a.lineJoin='round';return {a,w,h}
}
function stroke(a,p,col=muted,l=1,fill=null){if(!p.length)return;a.beginPath();p.forEach(([x,y],i)=>i?a.lineTo(x,y):a.moveTo(x,y));if(fill){a.fillStyle=fill;a.fill()}if(col){a.lineWidth=l;a.strokeStyle=col;a.stroke()}}
function dot(a,x,y,r,c){a.fillStyle=c;a.beginPath();a.arc(x,y,r,0,Math.PI*2);a.fill()}
function text(a,x,y,t,c=muted,size=12,align='left'){a.font=size+'px "Segoe UI", "Microsoft YaHei UI"';a.textAlign=align;a.fillStyle=c;a.fillText(t,x,y)}
function grid(a,x,y,w,h,n=6){for(let i=0;i<=n;i++)stroke(a,[[x,y+i*h/n],[x+w,y+i*h/n]],'#263545');for(let i=0;i<=10;i++)stroke(a,[[x+w*i/10,y],[x+w*i/10,y+h]],'#1b2a39')}
let chartPos=[],hit=[],imgBox,drag,cloudHit=[]
function plot(){
 let c=$('#chart');if(!c)return
 const s=setup(c);if(!s)return;let {a,w,h}=s
 let n=frames.length,x=39,b=h-20,dx=(w-x-7)/n,v=frames.map(f=>f.rms),max=Math.ceil(Math.max(...v,S.threshold)*10)/10+.05
 chartPos=[];for(let j=0;j<4;j++){let y=b-(b-8)*j/3;stroke(a,[[x,y],[w-5,y]],'#2a3949');text(a,x-7,y+3,fx(max*j/3,2),muted,10,'right')}
 v.forEach((val,i)=>{let xx=x+(i+.5)*dx,y=b-(b-8)*val/max,co=S.off.includes(i)?'#35414d':i==S.idx?gold:val>S.threshold?tints[4]:frames[i].part=='holdout'?tints[3]:frames[i].part=='select'?blue:teal
 chartPos.push(xx);if(i==S.idx){a.fillStyle='#ffc86516';a.fillRect(xx-dx/2,0,dx,b);text(a,xx,10,fx(val),gold,10,'center')}
 a.fillStyle=co;a.beginPath();a.roundRect(xx-dx*.31,y,dx*.62,b-y,2);a.fill()
 if(i%Math.ceil(n*30/w)==0||i==S.idx)text(a,xx,h-5,pad(i),i==S.idx?gold:muted,10,'center')})
 let y=b-(b-8)*S.threshold/max;a.setLineDash([4,4]);stroke(a,[[x,y],[w,y]],'#ee8c72aa');a.setLineDash([])
}
function imageFor(f){
 const url=src(f)
 if(!images[url]){let img=images[url]=new Image;img.onload=()=>draw();img.src=url}
 return images[url]
}
function compareA(){return real()&&P.a[m]?.state.model===P.model?P.a[m].state.pages.mono:null}
function mapped(im,S){
 S=S||P.pages.mono
 const k={...B.K,...S.manual},key=JSON.stringify([im.src.slice(-45),S.idx,k,S.fov,S.yaw,S.pitch])
 if(cache.has(key))return cache.get(key)
 const c=document.createElement('canvas'),w=c.width=im.width,h=c.height=im.height,a=c.getContext('2d')
 a.drawImage(im,0,0);let p=a.getImageData(0,0,w,h).data,buf=a.createImageData(w,h),out=buf.data,f=w*.5/Math.tan(S.fov*rad*.5),cy=Math.cos(S.yaw*rad),sy=Math.sin(S.yaw*rad),cx=Math.cos(S.pitch*rad),sx=Math.sin(S.pitch*rad)
 for(let j=0;j<h;j++)for(let i=0;i<w;i++){
 let u=(i-(w-1)*.5)/f,v=(j-(h-1)*.5)/f,t=sx*v+cx,x=cy*u+sy*t,y=cx*v-sx,z=-sy*u+cy*t,r=x*x+y*y,d
 if(P.model==0){if(z<=0)continue;x/=z;y/=z;r=x*x+y*y;d=1+r*(k.k1+r*(k.k2+r*k.k3));let b=2*x*y;x=x*d+k.p1*b+k.p2*(r+2*x*x);y=y*d+k.p2*b+k.p1*(r+2*y*y)}
 else if(P.model==1){if(z<=0)continue;let theta=Math.atan2(Math.sqrt(r),z),q=theta*theta;if(theta>1.5615)continue;d=r?theta*(1+q*(k.k1+q*(k.k2+q*(k.k3+q*k.k4))))/Math.sqrt(r):1;x*=d;y*=d}
 else{let zz=z+(k.xi||0)*Math.sqrt(r+z*z);d=k.alpha*Math.sqrt((k.beta||1)*r+zz*zz)+(1-k.alpha)*zz;if(d<=0)continue;x/=d;y/=d}
 let X=k.fx*x+k.cx,Y=k.fy*y+k.cy;if(X<0||Y<0||X>=w-1||Y>=h-1)continue
 let xi=X|0,yi=Y|0,tx=X-xi,ty=Y-yi,idx=(j*w+i)*4,at=(yi*w+xi)*4
 for(let b=0;b<3;b++,at++)out[idx+b]=(p[at]*(1-tx)+p[at+4]*tx)*(1-ty)+(p[at+w*4]*(1-tx)+p[at+w*4+4]*tx)*ty
 out[idx+3]=255
 }
 a.putImageData(buf,0,0);if(cache.size>5)cache.delete(cache.keys().next().value);cache.set(key,c);return c
}
function divider(a,w,h){const x=S.split*w;stroke(a,[[x,0],[x,h]],'#fff',1.6);dot(a,x,h/2,14,'#edf5fc');text(a,x,h/2+4,'↔','#102837',16,'center')}
function photo(a,w,h,f){
 if(!f?.url&&!real()){text(a,w/2,h/2,'本地数据清单 · '+f.file,blue,14,'center');return}
 const img=imageFor(f);if(!img.naturalWidth)return
 const s=Math.min(w/img.width,h/img.height)*zoom,x=(w-img.width*s)*.5+pan[0],y=(h-img.height*s)*.5+pan[1]
 imgBox={x,y,s,w:img.width,h:img.height}
 let show=(img)=>a.drawImage(img,x,y,img.width*s,img.height*s)
 if(!P.demo||S.v!=3)show(img);if(!P.demo)return
 if(S.v==3||S.v==4){a.save();if(S.v==4){if(S.tab==3&&compareA())show(mapped(img,compareA()));a.beginPath();a.rect(w*S.split,0,w,h);a.clip()}show(mapped(img));a.restore();if(S.v==4)divider(a,w,h);return}
 if(S.v==5){
 let cells=coverage()
 cells.forEach((list,i)=>{let X=x+(i%10)*img.width*s/10,Y=y+Math.floor(i/10)*img.height*s/6,W=img.width*s/10,H=img.height*s/6;a.fillStyle=list.length?'rgba(34,210,175,'+(.14+list.length*.05)+')':'#182b40bb';a.fillRect(X+1,Y+1,W-2,H-2);text(a,X+W/2,Y+H/2+3,list.length||'·','#fff',12,'center');hit.push([X+W/2,Y+H/2,'cell:'+i,Math.min(W,H)/2])})
 } else if(S.v!=1){
 const pts=f.points.slice().sort((a,b)=>a[0]-b[0]),cols=P.model?8:9
 pts.forEach(([id,u,v,px,py,e],i)=>{
 let X=x+u*s,Y=y+v*s;hit.push([X,Y,'corner:'+id,12])
 if(S.v==0)for(let k of [1,cols]){if((k==1&&(id+1)%cols==0)||!pts[i+k])continue;stroke(a,[[X,Y],[x+pts[i+k][1]*s,y+pts[i+k][2]*s]],'#33efd68a',1.2)}
 dot(a,X,Y,4,'#00131a');dot(a,X,Y,2.5,e>.5?gold:teal);dot(a,X,Y,1,'#edfffb')
 if(S.v==2){let U=(px-u)*S.gain*s,V=(py-v)*S.gain*s,d=Math.atan2(V,U);stroke(a,[[X,Y],[X+U,Y+V]],gold,1.7);stroke(a,[[X+U-4*Math.cos(d+.5),Y+V-4*Math.sin(d+.5)],[X+U,Y+V],[X+U-4*Math.cos(d-.5),Y+V-4*Math.sin(d-.5)]],gold,1.5)}
 if(id==S.corner){a.beginPath();a.arc(X,Y,8,0,Math.PI*2);a.strokeStyle='#fff';a.stroke();a.fillStyle='#04131ded';a.fillRect(X+11,Y-22,88,19);text(a,X+16,Y-9,'#'+id+'  '+fx(e)+' px',gold,11)}
 })
 }
 if(S.roi){let [u,v,W,H]=S.roi;a.strokeStyle=gold;a.lineWidth=2;a.strokeRect(x+u*s,y+v*s,W*s,H*s)}
}
function board(a,x,y,w,h,offset=0){
 a.save();a.translate(x,y);a.beginPath();a.rect(0,0,w,h);a.clip()
 let bg=a.createLinearGradient(0,0,w,h);bg.addColorStop(0,'#647480');bg.addColorStop(1,'#202e38');a.fillStyle=bg;a.fillRect(0,0,w,h)
 for(let j=0;j<5;j++){a.fillStyle='#1c2c3577';a.fillRect(w*(.1+j*.23),.1*h,12,h*.63)}
 a.fillStyle='#30404b';a.fillRect(0,.73*h,w,h*.28)
 a.translate(w*(.5+Math.sin(S.idx)*.08+offset),h*.48);a.rotate((.09+S.idx*.025)*(S.v==2&&m=='rig'?0:1));let r=Math.min(w/12,h/9)
 a.fillStyle='#dfe4d9';a.fillRect(-4.8*r,-3.8*r,9.6*r,7.6*r)
 for(let i=0;i<9;i++)for(let j=0;j<7;j++){let X=(i-4.5)*r,Y=(j-3.5)*r;if((i+j)%2==0){a.fillStyle='#13212c';a.fillRect(X,Y,r+.3,r+.3)}if(i&&j)dot(a,X,Y,2,teal)}
 if(m=='lc'){a.strokeStyle=gold;a.lineWidth=2;a.strokeRect(-4.8*r+S.shift,-3.8*r+S.rot*2,9.6*r,7.6*r);many(13,j=>{for(let i=0;i<56;i++)dot(a,(i/56-.5)*9.5*r+S.shift,(j/13-.5)*7*r+S.rot*2,1,'#ffb548aa');return ''})}
 a.restore()
}
function rig(a,w,h){
 let n=cams(),e=edges(),[c,d]=e[S.edge],x=w*.5,y=h*.53,r=Math.min(w*.34,h*.34)
 if(S.v==1||S.v==2){
 for(let i=0;i<2;i++){board(a,i*w/2+2,h*.16,w*.5-4,h*.68,i?-.09:0);text(a,(.25+.5*i)*w,.12*h,'CAM '+(i?d:c)+'   /   '+models[(i?d:c)%4],teal,12,'center')}
 if(S.v==2)for(let i=0;i<10;i++)stroke(a,[[0,h*(.18+i*.07)],[w,h*(.18+i*.07)]],i%2?'#72e6ffcc':'#ffbe57cc')
 return
 }
 let pts=seq(n,i=>[x+r*1.5*Math.cos(2*Math.PI*i/n-2.36+spin*.4),y+r*Math.sin(2*Math.PI*i/n-2.36+spin*.4)])
 if(n==2)pts=[[w*.23,y],[w*.77,y]]
 if(S.v==3){floorGrid(a,w,h);pts=seq(n,i=>project3([1.5*Math.cos(2*Math.PI*i/n),0,1.5*Math.sin(2*Math.PI*i/n)],w,h))}
 e.forEach(([c,d],i)=>{
 let u=pts[c],v=pts[d],X=(u[0]+v[0])*.5,Y=(u[1]+v[1])*.5,co=S.disabledEdges.includes(i)?'#526171':S.edge==i?teal:i==2?gold:'#519bda'
 a.setLineDash(S.disabledEdges.includes(i)?[6,5]:[]);stroke(a,[u,v],co,2);a.setLineDash([]);a.fillStyle='#132336';a.fillRect(X-39,Y-11,78,22);text(a,X,Y+4,S.disabledEdges.includes(i)?'已停用':Math.max(1,18-i*2)+' 组 · '+(120+i*3),co,11,'center');hit.push([X,Y,'edge:'+i,39])
 })
 pts.forEach(([X,Y],i)=>{if(S.v==3){stroke(a,[[X-28,Y-45],[X,Y],[X+27,Y-54],[X-28,Y-45]],blue,1,'#60aaff28');axis(a,X,Y,38)}
 let co=S.ref==i?teal:reachable().has(i)?blue:'#ff8484';a.fillStyle='#132e41';a.fillRect(X-39,Y-21,78,42);a.strokeStyle=co;a.strokeRect(X-39,Y-21,78,42);text(a,X,Y-2,'CAM '+i+(S.ref==i?' · R':''),co,12,'center');text(a,X,Y+13,['RadTan','Fisheye','DS','EUCM'][i%4],muted,10,'center');hit.push([X,Y,'ref:'+i,38])})
}
function project3([x,y,z],w,h){let u=x*Math.cos(spin)-z*Math.sin(spin),q=z*Math.cos(spin)+x*Math.sin(spin),k=Math.min(w/6,h/4)*zoom;return [w*.5+pan[0]+k*u,h*.54+pan[1]+k*(Math.sin(pitch3)*q-Math.cos(pitch3)*y)]}
function axis(a,x,y,k){for(let [i,[u,v]] of [[1,.2],[.1,-1],[-.7,.55]].entries()){let c=['#ff7279',teal,blue][i];stroke(a,[[x,y],[x+u*k,y+v*k]],c,2);text(a,x+u*(k+8),y+v*(k+8),'XYZ'[i],c,11)}}
function floorGrid(a,w,h){for(let i=-8;i<=8;i++)for(let j=0;j<2;j++)stroke(a,[-4,4].map(k=>project3(j?[k,-.65,i/2]:[i/2,-.65,k],w,h)),i?'#23374a':'#435875');axis(a,44,h-55,25)}
function space(a,w,h){
 floorGrid(a,w,h)
 if(mono()){
 const boards=frames.map((f,i)=>{let [x,y,z,t,u,v,d]=f.pose
 let corners=[[0,0],[.21,0],[.21,.15],[0,.15]].map(([X,Y])=>project3([5*((1-2*(y*y+z*z))*X+2*(x*y-z*t)*Y+u),-5*(2*(x*y+z*t)*X+(1-2*(x*x+z*z))*Y+v),5*(2*(x*z-y*t)*X+2*(y*z+x*t)*Y+d)-1.8],w,h))
 return {corners,i}})
 for(let {corners,i} of boards.sort((a,b)=>(a.i==S.idx)-(b.i==S.idx))){let co=i==S.idx?gold:S.off.includes(i)?muted:teal;stroke(a,[...corners,corners[0]],co,i==S.idx?2:1,co+'20');let p=corners.reduce((r,x)=>r.map((a,j)=>a+x[j]/4),[0,0]);dot(a,...p,3,co);hit.push([...p,'frame:'+i,11])}
 axis(a,...project3([0,0,-1.8],w,h),50);return
 }
 let path=seq(280,i=>project3([2.5*Math.sin(i/45),.4*Math.sin(i/38),1.3*Math.sin(i/21)],w,h))
 stroke(a,path,teal,2.3)
 for(let i=0;i<12;i++){let [x,y]=path[i*23];let co=S.idx==i?gold:blue;dot(a,x,y,4,co);stroke(a,[[x,y],[x-13,y-16],[x+16,y-16],[x,y]],co,1,co+'22');text(a,x+5,y+15,pad(i+1),co,10);hit.push([x,y,'frame:'+i,14])}
}
function normals(a,w,h){
 let x=w/2,y=h/2,r=Math.min(w,h)*.38
 for(let i=0;i<8;i++){a.beginPath();a.ellipse(x,y,r,r*(i+1)/8,spin,0,Math.PI*2);a.strokeStyle='#31516d';a.stroke()}
 for(let j=0;j<12;j++){let d=j*.53+spin;let u=x+r*Math.cos(d)*(.5+.3*Math.sin(j)),v=y-r*Math.sin(d)*.75;let co=j==S.idx?gold:teal;stroke(a,[[x,y],[u,v]],co+'70');dot(a,u,v,4,co);text(a,u+7,v-4,pad(j+1),co);hit.push([u,v,'frame:'+j,13])}axis(a,x,y,48)
}
function signal(t,i){return (1-.09*i)*(Math.sin(t*2.6+i)+.36*Math.cos(t*4+i*2)+.24*Math.sin(7*t+i))*Math.min(1,Math.abs(t-2)/2)}
function graph(a,w,h,kind){
 let X=44,W=w-65
 if(kind=='时差扫描'||kind=='Allan 方差'){
 let scan=kind=='时差扫描',n=scan?1:3,base=m=='li'?-3:2
 grid(a,X,52,W,h-100)
 text(a,X,34,scan?'归一化代价 · 低值优先':'Allan 偏差  /  rad·s⁻¹',muted)
 for(let i=0;i<n;i++){const p=seq(301,j=>{let v=j/300,z=v*40-20-base,c=scan?.08+.72*(1-Math.exp(-z*z/35))+.05*Math.sin(z*.6)**2:.14+1.8*(v-.56+i*.05)**2+i*.07;return [X+W*v,h-48-(h-100)*c]});stroke(a,p,tints[i+1],2)}
 for(let j=0;j<=8;j++)text(a,X+j*W/8,h-30,scan?(-20+5*j)+' ms':'10^'+(j-3),muted,11,'center')
 if(scan){let x=X+W*(S.dt+20)/40;stroke(a,[[x,45],[x,h-48]],gold,1.5);text(a,x,35,fx(S.dt,2)+' ms',gold,12,'center')}
 return
 }
 for(let i=0;i<3;i++){
 let H=(h-56)/3,Y=28+i*H,mid=Y+H*.5
 grid(a,X,Y,W,H-4,3);text(a,15,mid,'XYZ'[i],tints[i],14)
 if(!S.axes[i])continue
 for(let j=0;j<2;j++){a.setLineDash(j?[5,3]:[]);let p=seq(420,k=>[X+W*k/419,mid-H*(kind=='静止分析'?.09:.24)*signal(k/21+(j?0:(S.dt-(m=='li'?-3:2))*.032),i)+j*2*Math.sin(k/3)]);stroke(a,p,j?'#e2ebff':tints[i],j?1:1.8);a.setLineDash([])}
 }
 let x=X+(S.idx+.5)/frames.length*W;stroke(a,[[x,26],[x,h-28]],gold,1.5)
 for(let i=0;i<12;i++){let xx=X+(i+.5)*W/12;text(a,xx,h-14,i*5+' s',muted,11,'center');hit.push([xx,h*.5,'frame:'+i,1])}
}

// Offline geometry for the explicitly labelled LiDAR walkthrough.
const cloud=[]
for(let i=0;i<115;i++)for(let j=0;j<92;j++){
 let x=i/14-4,y=j/28-1, z=j/10-4.6
 cloud.push([x,-1,z],[x,y,3.2],[-3.6,y,z]);if(j<45&&i<70)cloud.push([x,2,z])
 if(i<50&&j<45)cloud.push([-.6+i/27,y,-.65],[1.8,y,j/23])
 if(i<60&&j<80)cloud.push([1.9+.29*Math.cos(.11*i),y,.55+.29*Math.sin(.11*i)])
}
function clouds(a,w,h,raw=false){
 const size=cloud.length
 for(let i=0;i<size;i++){
 let [x,y,z]=cloud[i],t=(i%97)/97
 if(m=='lc'&&S.seg&&!(Math.abs(z+.65)<.01&&Math.abs(x)<1.3))continue
 let d=Math.hypot(x,y,z),k=(S.rot*.01745+(raw?.17:0)+(S.dt-(m=='li'?-3:2))*.008)*t
 let [u,v]=project3([x+z*k+S.shift/50,y+.04*Math.cos(i*2.2)+k,z-x*k],w,h)
 if(u<0||u>w||v<0||v>h)continue
 let c=S.color==1?t:S.color==2?(i%16)/16:S.color==3||S.v==4&&m=='joint'?Math.abs(Math.sin(i*.02)):(y+1)/4+.1*d
 a.fillStyle='hsla('+Math.floor(220-Math.min(c,1)*207)+',86%,62%,.77)';a.fillRect(u,v,1.6,1.6)
 if(i%11==0)cloudHit.push([u,v,i,d,t])
 }
 axis(a,56,h-62,30)
}
function radial(a,w,h){
 const x=48,y=58,W=w-x-24,H=h-y-60
 if(W<1||H<1)return
 let pts=frames.flatMap((f,i)=>S.off.includes(i)?[]:f.points.map(([,u,v,,,e])=>[Math.hypot(u-B.K.cx,v-B.K.cy),e,i]))
 let maxR=Math.max(1,...pts.map(p=>p[0])),maxE=Math.max(1,...pts.map(p=>p[1]))
 grid(a,x,y,W,H,4)
 for(let j=0;j<=4;j++){
  text(a,x-8,y+H*(1-j/4)+4,fx(maxE*j/4,2),muted,11,'right')
  text(a,x+W*j/4,y+H+17,Math.round(maxR*j/4),muted,11,'center')
 }
 text(a,x,y-9,'误差 px',blue);text(a,x+W,y-9,'到主点距离 px',muted,12,'right')
 for(let [r,e,i] of pts.sort((p,q)=>(p[2]==S.idx)-(q[2]==S.idx))){
  let X=x+W*r/maxR,Y=y+H*(1-e/maxE)
  dot(a,X,Y,i==S.idx?3:2,i==S.idx?gold:frames[i].part=='fit'?teal+'88':blue+'aa')
  hit.push([X,Y,'frame:'+i,5])
 }
 hit.reverse()
}
function draw(){
 plot()
 const c=$('#scene');if(!c||!frames.length)return
 const f=frames[S.idx],ctx=setup(c);if(!ctx)return
 const {a,w,h}=ctx,v=mods[m][2][S.v]
 hit=[];cloudHit=[];imgBox=null
 let hud='拖动旋转 · 滚轮缩放 · 双击复位'
 if(real()&&S.v==7){radial(a,w,h);hud='原始实拍残差 · 点击点位定位帧 · 金色为当前帧'}
 else if(mono()&&S.v==6&&P.demo)space(a,w,h)
 else if(mono()||!P.demo){photo(a,w,h,f);hud=!P.demo?'本地预览 · 未求解':S.v==5?'点击网格查看覆盖帧':S.v==4?(S.tab==3&&compareA()?'对照 A  /  拖动分隔条  /  当前校正':'原图  /  拖动分隔条  /  校正图'):S.v==3?'虚拟针孔 · HFOV '+S.fov+'°':S.v==2?'残差 × '+S.gain+' · Shift 框选测量区':f.points.length+' 个角点   ·   RMS '+fx(f.rms)+' px'}
 else if(m=='rig'){rig(a,w,h);hud='参考 CAM '+S.ref+' · 选节点切参考，选边看同步图'}
 else if(['时差扫描','Allan 方差','运动对齐','静止分析','惯性'].includes(v)){graph(a,w,h,v);hud=v=='时差扫描'?'点击曲线试算偏移':v=='Allan 方差'?'对数时间窗 τ / s':'实线 · IMU　虚线 · 预测'}
 else if(v.includes('轨迹'))space(a,w,h)
 else if(v.includes('法向'))normals(a,w,h)
 else if(derived()&&v=='因子图'){
 const names=['相机','IMU','雷达'],links=['module:vi','module:li','module:lc']
 stroke(a,[[w*.17,h/2],[w*.83,h/2]],teal,2)
 names.forEach((name,i)=>{let x=w*(.17+i*.33);dot(a,x,h/2,Math.min(w*.1,38),'#183f46');text(a,x,h/2+5,name,teal,14,'center');hit.push([x,h/2,links[i],36])})
 text(a,w/2,h/2-62,'T_LC = T_LI × T_IC',gold,16,'center')
 hud='仅组合已有外参 · 点击节点检查成对标定'
 }
 else if(m=='verify'||v=='因子图'){
 let arr=m=='verify'?[['前进','转向','后退','静止'],['低速','中速','高速','反向'],[],['全部因子','移除视觉','移除雷达','移除惯性']][S.v]:[S.mode==1?'自然特征':'靶标重投影','逐点平面','陀螺仪','比力','偏置演化']
 arr.forEach((name,i)=>{let x=w*.22,y=h*(i+1)/(arr.length+1),d=[.52,.68,.32,.57,.83][i]
 if(m=='verify'){a.fillStyle='#1b3142';a.fillRect(x,y-10,w*.63,22);a.fillStyle=tints[i];a.fillRect(x,y-10,d*w*.63,22);text(a,x-15,y+4,name,'#d2dfed',13,'right');text(a,x+w*.63+7,y+5,fx(d,2)+' px',tints[i])}
 else{stroke(a,[[x,y],[w*.66,h/2]],tints[i],2);a.fillStyle='#16293a';a.fillRect(x-60,y-18,120,36);text(a,x,y+5,name,tints[i],14,'center');dot(a,w*.66,h/2,64,'#183f46');text(a,w*.66,h/2+5,'共享轨迹',teal,15,'center')}
 hit.push([x,y,'frame:'+i,45])});hud='选中项目查看对应片段'
 }else if(m=='lc'&&(S.v==0||S.v==3)){board(a,0,0,S.v? w*.5:w,h);if(S.v){a.save();a.translate(w*.5,0);clouds(a,w*.5,h);a.restore()}hud='黄色 · 雷达边界　青色 · 图像角点'}
 else if(v.includes('对比')||v=='补偿分屏'){clouds(a,w,h,true);a.save();a.beginPath();a.rect(w*S.split,0,w,h);a.clip();a.fillStyle='#070d14';a.fillRect(0,0,w,h);clouds(a,w,h);a.restore();divider(a,w,h);hud='原始扫描  /  运动补偿 · 拖动分隔条'}
 else{if(v=='动态投影'){a.save();a.globalAlpha=.39;board(a,0,0,w,h);a.restore()}clouds(a,w,h,v=='原始点云');hud='显示抽样 · '+cloud.length.toLocaleString()+' 点　Shift 拖动框选'}
 if(!mono()&&S.roi){a.strokeStyle=gold;a.strokeRect(...S.roi)}
 $('#hud').textContent=hud
}
function mapXY(e){let r=e.currentTarget.getBoundingClientRect();return [e.clientX-r.left,e.clientY-r.top,r.width,r.height]}
function hover(e){
 const [x,y,w,h]=mapXY(e);let info=$('#hud')
 if(drag){
 let [u,v]=drag.from
 if(drag.mode=='split')S.split=clamp(x/w,.04,.96)
 else if(drag.mode=='roi'){
 let rect=[Math.min(x,u),Math.min(y,v),Math.abs(x-u),Math.abs(y-v)]
 if(imgBox){let g=imgBox,L=clamp((rect[0]-g.x)/g.s,0,g.w),T=clamp((rect[1]-g.y)/g.s,0,g.h);rect=[L,T,clamp((Math.max(u,x)-g.x)/g.s,0,g.w)-L,clamp((Math.max(v,y)-g.y)/g.s,0,g.h)-T]}
 S.roi=rect.map(Math.round)
 }else if(imgBox)pan=[drag.pan[0]+x-u,drag.pan[1]+y-v]
 else{spin=drag.spin+(x-u)*.012;pitch3=clamp(drag.pitch+(y-v)*.01,-1.45,1.45)}
 draw();return
 }
 if(imgBox){let g=imgBox,X=(x-g.x)/g.s,Y=(y-g.y)/g.s;if(X<0||Y<0||X>=g.w||Y>=g.h)return
 let pt=frames[S.idx].points?.find(([,u,v])=>Math.hypot(u-X,v-Y)*g.s<10)
 info.textContent=`u ${fx(X,1)}   v ${fx(Y,1)}${pt&&[0,2].includes(S.v)?'   #'+pt[0]+'  预测 ('+fx(pt[3],2)+', '+fx(pt[4],2)+')  Δ '+fx(pt[5])+' px':''}`
 }else if(cloudHit.length){
 let p=cloudHit.find(([u,v])=>Math.hypot(x-u,y-v)<6);if(p)info.textContent=`#${p[2]}   深度 ${fx(p[3],2)} m　线号 ${p[2]%16}　点时 +${fx(p[4]*100,1)} ms · 演示`
 }
}
function bindCanvas(){
 const c=$('#scene');if(!c)return
 c.onpointermove=hover
 c.onpointerdown=e=>{let [x,y,w]=mapXY(e);c.setPointerCapture(e.pointerId);drag={from:[x,y],pan,spin,pitch:pitch3,mode:e.shiftKey&&(cloudHit.length||real()&&[0,1,2].includes(S.v))?'roi':((mono()&&S.v==4)||(m=='li'&&S.v==0)||(m=='joint'&&S.v==1))?'split':'move'}}
 c.onpointercancel=()=>drag=null
 c.onpointerup=e=>{if(!drag)return;let [x,y,w]=mapXY(e),d=drag;drag=null
 if(d.mode=='roi'){if(!S.roi||S.roi[2]<=0||S.roi[3]<=0)S.roi=null;render(false);return}
 if(Math.hypot(x-d.from[0],y-d.from[1])>5)return
 let target=hit.find(([u,v,_,r])=>Math.hypot(x-u,y-v)<r)
 if(target)act(target[2]);else if(P.demo&&mods[m][2][S.v]=='时差扫描'){S.dt=+clamp((x-44)/(w-65)*40-20,-20,20).toFixed(2);render(false)}
 else if(P.demo&&['vi','li'].includes(m))act('frame:'+clamp(Math.floor((x-44)/(w-65)*12),0,11))
 else if(m=='lc')act('segment')}
 c.onwheel=e=>{e.preventDefault();zoom=clamp(zoom*(e.deltaY>0?.87:1.15),.2,9);draw()};c.ondblclick=()=>act('fit')
 let chart=$('#chart');if(chart){chart.onclick=e=>{let x=mapXY(e)[0];act('frame:'+chartPos.reduce((p,v,i)=>Math.abs(v-x)<Math.abs(chartPos[p]-x)?i:p,0))};chart.onmousemove=e=>{let x=mapXY(e)[0],i=chartPos.findIndex(v=>Math.abs(x-v)<(chartPos[1]-chartPos[0])/2);if(i>=0)chart.title=frames[i].file+' · '+fx(frames[i].rms)+' px'}}
}
