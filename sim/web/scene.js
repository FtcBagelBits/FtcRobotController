'use strict';
// Offline perspective renderer. All geometry is in the same inch frame as World.
// Project each vertex onto the camera plane, sort solid faces back to front,
// then draw the diagnostic curves as an X-ray overlay.
const scene=(()=>{
 const {cos,sin,min,max,PI}=Math,rad=PI/180;
 const clamp=(v,l,r)=>min(r,max(l,v));
 const point=(b,u,alt=false)=>{
   const t=b.flightSeconds*u;
   const [x,y]=alt&&b.alt?b.alt:[b.x,b.y];
   return [x+b.vx*t,y+b.vy*t,b.height+b.vz*t-b.gravity*.5*t*t]
 };
 function camera(el,refresh,active=()=>true,review=false){
   let drag;
   const cam={reset(yaw=review?62:22,tilt=review?23:43){
     this.yaw=yaw;this.tilt=tilt;this.zoom=1;refresh()
   }};
   Object.assign(cam,{yaw:review?62:22,tilt:review?23:43,zoom:1});
   el.onpointerdown=e=>{
     if(!active())return;
     el.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY,cam.yaw,cam.tilt]
   };
   el.onpointermove=e=>{
     if(!drag||!active())return;
     cam.yaw=drag[2]+(e.clientX-drag[0])*.43;
     cam.tilt=clamp(drag[3]+(e.clientY-drag[1])*.34,3,89.99);refresh()
   };
   el.onlostpointercapture=()=>drag=null;
   el.onwheel=e=>{if(active()){
     e.preventDefault();cam.zoom=clamp(cam.zoom*Math.exp(-e.deltaY*.001),.6,3);refresh()
   }};
   return cam
 }
 function draw(canvas,cam,s,side,frames,shot=null,u=1,ghost=true){
   if(!shot&&canvas.clientHeight){
     const w=clamp(Math.round(1200*canvas.clientWidth/canvas.clientHeight),500,2400);
     if(canvas.width!==w)canvas.width=w
   }
   const ctx=canvas.getContext('2d'),W=canvas.width,H=canvas.height;
   ctx.resetTransform();
   const a=cam.yaw*rad,e=cam.tilt*rad,ca=cos(a),sa=sin(a),ce=cos(e),se=sin(e);
   const hx=model.hiveX*side,ty=shot?shot.face*model.cellY:0;
   const curve=shot?Array.from({length:41},(_,i)=>point(shot,i/40)):[];
   const other=shot?.alt?curve.map((_,i)=>point(shot,i/40,true)):[];
   const extent=shot?[...curve,...other,[hx-10,ty-7,55],[hx+10,ty+7,55]]:
     [[-71,-71,0],[71,71,0],[-71,71,0],[71,-71,0],[0,0,68]];
   if(shot)for(const [x,y] of [[shot.x,shot.y],...(shot.alt?[shot.alt]:[])]){
     for(const dx of [-12,12])for(const dy of [-12,12])extent.push([x+dx,y+dy,0])
   }
   const center=[0,1,2].map(i=>(min(...extent.map(p=>p[i]))+max(...extent.map(p=>p[i])))/2);
   const dist=shot?260:360;
   function project([x,y,z]){
     x-=center[0];y-=center[1];z-=center[2];
     const r=x*sa+y*ca,d=dist-r*ce-z*se,k=dist/d;
     return [(x*ca-y*sa)*k,(r*se-z*ce)*k,d]
   }
   const projected=extent.map(project);
   const mid=i=>(max(...projected.map(p=>p[i]))+min(...projected.map(p=>p[i])))/2;
   const span=i=>max(...projected.map(p=>Math.abs(p[i]-mid(i))));
   const scale=min(.455*W/span(0),(shot ? .395 : .455)*H/span(1))*cam.zoom;
   const bg=ctx.createLinearGradient(0,0,0,H);bg.addColorStop(0,'#0c1d29');bg.addColorStop(1,'#294652');
   ctx.fillStyle=bg;ctx.fillRect(0,0,W,H);
   ctx.save();ctx.translate(W/2,H/2);ctx.scale(scale,scale);
   ctx.translate(-mid(0),-mid(1));
   ctx.lineJoin='round';ctx.lineCap='round';
   function path(pts,fill,stroke,width=.26,dash=[]){
     ctx.beginPath();for(const p of pts){let [x,y]=project(p);ctx.lineTo(x,y)}
     if(fill){ctx.closePath();ctx.fillStyle=fill;ctx.fill()}
     if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([])}
   }
   const line=(p,q,c,w,dash)=>path([p,q],null,c,w,dash);
   const ring=(x,y,z,w,d,h=0)=>[[-1,-1],[1,-1],[1,1],[-1,1]].map(([i,j])=>
     [x+(i*w*cos(h)-j*d*sin(h))/2,y+(i*w*sin(h)+j*d*cos(h))/2,z]);
   const faces=[];
   function face(pts,fill,edge='#15293390',width=.14){
     const z=pts.reduce((sum,p)=>sum+project(p)[2],0)/pts.length;
     faces.push([z,()=>path(pts,fill,edge,width)])
   }
   function box(x,y,z,w,d,h,top,front='#355165',rot=0){
     let base=ring(x,y,z,w,d,rot),cap=ring(x,y,z+h,w,d,rot);
     for(let i=0;i<4;i++){
       let j=(i+1)%4;
       let wall=[base[i],base[j],cap[j],cap[i]];
       face(wall,front);
       if(i%2)face(wall,'#08192835',null)
     }
     face(cap,top)
   }
   function circle(x,y,z,r,fill){
     let pts=Array.from({length:24},(_,i)=>[x+r*cos(i*PI/12),y+r*sin(i*PI/12),z]);
     path(pts,fill)
   }
   function ball([x,y,z],radius=1.55){
     let [cx,cy,d]=project([x,y,z]),r=radius*dist/d;
     const grad=ctx.createRadialGradient(cx-r*.32,cy-r*.4,.1,cx,cy,r);
     grad.addColorStop(0,'#fffed3');grad.addColorStop(.55,'#ffdc42');grad.addColorStop(1,'#c77e13');
     ctx.beginPath();ctx.arc(cx,cy,r,0,PI*2);ctx.fillStyle=grad;ctx.fill();
     ctx.lineWidth=.14;ctx.strokeStyle='#fff4b3';ctx.stroke()
   }
   for(let i=-3;i<3;i++)for(let j=-3;j<3;j++){
     path(ring((i+.5)*23.53,(j+.5)*23.53,0,23.53,23.53),(i+j)%2?'#314c5c':'#354f5e','#223a48',.27)
   }
   for(const k of [-1,1]){
     const c=k===1?'#599ff6':'#f46e6d';
     path([[0,-70,0],[70*k,-70,0],[70*k,70,0],[0,70,0]],null,c,.9);
     for(const zone of [model.loadingZone,model.garden]){
       const [l,r,t,b]=zone.map(v=>-k*v);
       path([[l,t,0],[r,t,0],[r,b,0],[l,b,0]],c+'30');
       path([[l,t,0],[r,t,0],[r,b,0],[l,b,0],[l,t,0]],null,c,.4)
     }
   }
   line([0,-70,0],[0,70,0],'#cedfe595',.35,[2,2]);
   if(!shot){
     for(let i=max(0,s.tick-230);i<s.tick;i+=3){
       const f=frames[i].pose;circle(f[0],f[1],.2,.5,'#5ee9cc90')
     }
     for(const p of s.floor){
       circle(...p,0,1.9,'#0e222d90');faces.push([project([...p,1.5])[2],()=>ball([...p,1.5])])
     }
   }
   const [bx,by,bh]=s.pose,angle=bh*rad,color=side===1?'#f56860':'#5099fa';
   const robot=(x,y,z,w,d,h,top,wall,rot=angle)=>box(bx+x*cos(angle)-y*sin(angle),by+x*sin(angle)+y*cos(angle),z,w,d,h,top,wall,rot);
   path(ring(bx+.8,by+1,0,20,20,angle),'#09192388');
   if(cad.active()){
     faces.push([project([bx,by,6.5])[2],()=>cad.place(ctx,s,cam,center,dist,scale,project,shot)]);
     // Alliance stripe and intake indicator are on the floor, outside the actual CAD.
     const outline=ring(bx,by,.08,18.7,18.9,angle);
     path([...outline,outline[0]],null,color,.32);
     if(s.intakeRequest??s.feeder.intake)line(outline[0],outline[1],'#6af9ce',.52)
   }else{
     robot(0,0,1.6,15,16,4,'#587383','#142736');
     for(const i of [-1,1]){
       for(const j of [-1,1]){
         robot(i*8,j*5,.2,2.7,6,5.3,'#1c303e','#0c1921');
         for(let k=-2;k<=2;k++)robot(i*8,j*5+k,5.6,2.45,.4,.18,'#91a5ae','#587182',angle+i*j*.38)
       }
       robot(i*6,0,5.8,1.5,16,4,color,color);
       robot(i*4,0,5.9,1.1,6,6,'#b9cbd1','#8199a7')
     }
     robot(0,-8.4,1.4,13,2,2.7,(s.intakeRequest??s.feeder.intake)?'#79fbd2':'#eee',(s.intakeRequest??s.feeder.intake)?'#26bb96':'#a9bac4');
     robot(0,7.9,3,11,.6,4,color,color);
     const theta=angle+s.aim.yaw*rad;
     robot(0,0,10,8,8,3,'#bcd0d8','#4e6571',theta);
     robot(0,0,13,6,6,2.7,'#ffcc47','#e9a51e',theta);
     box(bx+4*sin(theta),by-4*cos(theta),14,3,6,1.4,'#ffe184','#e2aa2a',theta);
   }
   for(const [l,r,t,b,height] of model.obstacles){
     box((l+r)/2,(b+t)/2,0,r-l,b-t,height,height<3?'#8599a7':'#f2b747','#697d90')
   }
   // Schematic supports and baskets. Highlight the actual scoring rectangle.
   for(const k of (shot?[1]:[1,-1])){
     const x=hx*k,col=k===1?color:(side===1?'#5099fa':'#f56860');
     circle(x,0,0,8,'#13283580');
     box(Math.sign(x)*23.74,0,2.15,1.8,2,41.8,'#91a8b4','#556e79');
     for(const j of [-1,1]){

       const up=j===s.hive.raised,f=s.hive.tippingTicks?1-s.hive.tippingTicks/Math.max(1,s.hive.tipTicks):0;
       const z=43+12*(up?1-f:f),y=j*model.cellY;
       box(x,y*.49,32,2.5,16,2,col,'#708a97');
       box(x,y,34,3,3,z-42,'#95acb6','#718892');
       box(x,0,34,9,2,2,'#bcd0d6','#93aaba');
       box(x,y,z-8,17,11,1.4,col,'#56717f');
       for(let i of [-1,1]){
         box(x+i*8.65,y,z-7,1,11.8,7,col,col);
         box(x,y+i*5.9,z-7,17,.8,7,col,col)
       }
       face(ring(x,y,z-.1,16.8,11),up?'#113c46':'#152c3990');
       for(let i=-1;i<=1;i+=2)box(x+4*i,y+j*6.35,z-6,3,.3,3,'#fff','#e1edf2')
     }
   }
   for(const [,run] of faces.sort((a,b)=>b[0]-a[0]))run();
   const raised=!s.hive.tippingTicks;
   const rim=ring(hx,model.cellY*s.hive.raised,55,16.8,11);
   if(raised)path(rim,'#43f0b629','#73f8d3',.55);
   if(!shot){
     for(const p of s.air){
       const base=[p[0],p[1],0];circle(...base,1.6,'#06131caa');
       line(base,p,'#f5d8646b',.24,[1,1]);ball(p)
     }
   }else{
     const mark=(p,c)=>{
       for(let i of [-1,1])line([p[0]-1.3,p[1]-i*1.3,p[2]],[p[0]+1.3,p[1]+i*1.3,p[2]],c,.48)
     };
     if(!raised||s.hive.raised!==shot.face)path(ring(hx,ty,55,16.8,11),'#ff866220','#ff9874',.3,[1,1]);
     if(ghost&&other.length){
       const [x,y]=shot.alt;
       path(ring(x+shot.cx-shot.x,y+shot.cy-shot.y,.3,18,18,shot.h*rad),'#59eac52b','#6afed5',.4,[1,1]);
       line([shot.x,shot.y,.4],[x,y,.4],'#76fad4',.55);
       line([x,y,0],[x,y,shot.height],'#70f8cf',.25,[1,1]);
       path(other,null,'#74f8ce',.46,[1.4,1]);mark(other.at(-1),'#6ffad6')
     }
     path(ring(shot.cx,shot.cy,.25,18,18,shot.h*rad),null,'#ffda55aa',.3,[1,1]);
     if(shot.reason)path(curve,null,'#ffdd6f91',.28,[.75,.85]);
     const p=point(shot,u);
     path([...curve.slice(0,Math.floor(u*40)+1),p],null,'#ffda55',.5);
     line([p[0],p[1],0],p,'#ffe89c83',.25,[.6,1]);
     circle(p[0],p[1],.2,1.6,'#101c26ba');
     if(shot.reason)mark(curve.at(-1),shot.reason==='Scored'?'#8affca':'#ff907c');
     ball(p,1.55)
   }
   ctx.restore()
 }
 // Smooth the chassis between recorded frames without changing the tape.
 function between(frames,tick){
   const i=Math.floor(tick),a=frames[i],b=frames[i+1],u=tick-i;
   if(!b||!u)return a;
   const mix=(x,y)=>x+u*(y-x);
   const angle=(x,y)=>x+u*((y-x+540)%360-180);
   const pose=[mix(a.pose[0],b.pose[0]),mix(a.pose[1],b.pose[1]),angle(a.pose[2],b.pose[2])];
   const aim={...a.aim,yaw:angle(a.aim.yaw,b.aim.yaw)};
   return {...a,pose,aim}
 }
 return {draw,point,camera,between}
})();
