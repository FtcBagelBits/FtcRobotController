'use strict';
// Canvas units are field inches. The camera inset illustrates received IDs, never camera pixels.
const fieldView=(()=>{
 const ctx=document.getElementById('pitch').getContext('2d'),tau=Math.PI*2;
 const view={auto:false,footprint:false,trail:true,aim:true,truth:false,id:true,camera:false};
 function box(x,y,w,h,color,r=0,stroke=''){
   ctx.beginPath();ctx.roundRect(x,y,w,h,r);ctx.fillStyle=color;ctx.fill();
   if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=.24;ctx.stroke()}
 }
 function dot(x,y,r,color,edge=''){
   ctx.beginPath();ctx.arc(x,y,r,0,tau);ctx.fillStyle=color;ctx.fill();
   if(edge){ctx.lineWidth=.2;ctx.strokeStyle=edge;ctx.stroke()}
 }
 function line(x,y,a,b,color,width=.2,dash=[]){
   ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(a,b);ctx.strokeStyle=color;ctx.lineWidth=width;
   ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([])
 }
 function label(t,x,y,color,size=2.6){
   ctx.fillStyle=color;ctx.textAlign='center';ctx.textBaseline='middle';
   ctx.font='bold '+size+'px Arial';ctx.fillText(t,x,y)
 }
 function ball(x,y,h=0){
   dot(x+.25,y+.45,1.65,'#11233190');
   const r=1.48+h/85;
   const g=ctx.createRadialGradient(x-.45,y-.6,.2,x,y,r);
   g.addColorStop(0,'#fff7b3');g.addColorStop(.4,'#ffdd44');g.addColorStop(1,'#e9aa17');
   dot(x,y,r,g,h?'white':'#c99622')
 }
 function deck(){
   box(-72,-72,144,144,'#82929b',1.8);
   box(-71.35,-71.35,142.7,142.7,'#172630',1);
   for(let i=-3;i<3;i++)for(let j=-3;j<3;j++){
     let x=i*23.53,y=j*23.53;
     box(x+.1,y+.1,23.33,23.33,(i+j)%2?'#354b58':'#344955',.35);
     for(let a of [1.2,22.33])for(let b of [1.2,22.33])dot(x+a,y+b,.13,'#61737c')
   }
   line(0,-70,0,70,'#81949b',.34,[1.8,1.6]);
   for(let side of [-1,1]){
      let color=side===-1?'#ef6465':'#4795ed';
      for(let end of [-1,1]){
        line(.8*side,end*70.25,70*side,70.25*end,color,.85);
        line(.8*side,end*64,.8*side,end*70,color,.7);
      }
      for(const zone of [model.loadingZone,model.garden]){
        // The model lists red's zones. Blue's are turned halfway around the field.
        const [l,r,t,b]=zone.map(v=>-side*v);
        box(Math.min(l,r),Math.min(t,b),Math.abs(r-l),Math.abs(b-t),color+'30',0,color)
      }
      const [l,r,t,b]=model.loadingZone;
      label('PARK',-side*(l+r)/2,-side*(t+b)/2,color,2.6);
      line(side*70.3,-70,side*70.3,70,color,.75)
   }
   label('S C O R I N G   S I D E',0,-74.8,'#acbdc5',2.2);
   label('A U D I E N C E',0,74.9,'#acbdc5',2.2)
 }
 function hive(x,side,s,active){
   const col=side===1?'#f06765':'#53a3ff';
   ctx.save();ctx.translate(x,0);
   if(!active)ctx.globalAlpha=.38;
   box(-11,-20,22,40,'#13273378',2);
   box(-1.8,-17,3.6,34,'#182c35',.5);
   for(let face of [-1,1]){
     ctx.save();if(face===-1)ctx.rotate(Math.PI);
     const up=active&&face===s.hive.raised&&!s.hive.tippingTicks;
     box(-9.85,4,19.7,15,col,1);
     box(-9,4.9,18,13.2,up?'#1a3540':'#293941',.55);
     if(up){
       box(-9,17.3,18,.8,'#60edc5',.2);
       label('UP',0,9,'#7deecf',3.25);
       for(let i=0;i<s.hive.needed;i++){
         dot((i-(s.hive.needed-1)/2)*1.95,14,.73,i<s.hive.inside?'#ffdb49':'#4a6470')
       }
     }else if(active&&s.hive.tippingTicks)label('TIP',0,11,'#ffc44c',3);
     else for(let j=0;j<4;j++){
       let x0=j*4-7.6;
       box(x0,9,3.2,3.2,'#b4c2c6',.12);
       box(x0+.32,9.32,2.56,2.56,'#182833');
       box(x0+.6,9.9,.75,.75,'#cbd8db');box(x0+1.8,10.7,.7,.7,'#cbd8db')
     }
     ctx.restore()
   }
   box(-11.25,-1.2,22.5,2.4,'#81929d',.55);
   dot(0,0,1.8,'#0e2129','#8f9da2');dot(0,0,.8,col);
   ctx.restore()
 }
 function bot(s,side){
   const [x,y,h]=s.pose;
   const color=side===1?'#fc655e':'#4c9ef9';
   ctx.save();ctx.translate(x,y);ctx.rotate(h*Math.PI/180);
   box(-9.1,-8.6,18.8,18.4,'#0a171f88',2);
   box(-8.65,-8.4,17.3,16.8,'#16282e',1,'#b2c3c7');
   for(let k of [-1,1]){
     for(let j of [-1,1]){
       box(k*8-1.2,j*5-3,2.4,6,'#101d27',.45,'#abb9be');
       for(let i=-2;i<=2;i++)line(k*8-.94,j*5+i-.35*k*j,k*8+.94,j*5+i+.35*k*j,'#677b83',.43)
     }
     box(k*6-.55,-7.5,1.1,15,color,.3)
   }
   box(-6.5,-9,13,2.3,(s.intakeRequest??s.feeder.intake)?'#60fcca':'#e1e8e5',.4);
   for(let i=-5;i<=5;i+=2)box(i-.38,-9,.76,2.3,'#445859',.15);
   box(-4.7,5.1,9.4,3,color,.45);
   label('31452',0,6.6,'#fff',2.4);
   dot(0,0,5.35,'#92a6ad','#0b161c');dot(0,0,4.65,'#13222b');
   ctx.rotate(s.aim.yaw*Math.PI/180);
   box(-2.4,-6.8,4.8,7.5,'#192c31',.55,'#fec94c');
   box(-1.5,-6.7,3,2.2,'#ffcc42',.25);
   dot(0,0,3.65,'#fcc84b');dot(0,0,1.8,'#233942');dot(0,-.3,.78,'#88ebda');
   ctx.restore()
 }
 function render(s,side,frames,trace){
   ctx.setTransform(1200/154,0,0,1200/154,600,600);
   ctx.clearRect(-77,-77,154,154);deck();
   if(view.trail){
      for(let i=Math.max(1,s.tick-420);i<s.tick;i+=3){
        const f=frames[i];if(f)dot(f.pose[0],f.pose[1],.46,'#74dac77a')
      }
   }
   hive((-model.hiveX)*side,-side,s,false);hive(-(-model.hiveX)*side,side,s,true);
   for(const [l,r,t,b,height] of model.obstacles)
     box(l,t,r-l,b-t,height<3?'#8599a7':'#f2b747',.45,'#192c38');
   if(view.auto){
     let previous;
     for(const [x,y] of cfg[START]===SECONDARY?model.secondaryPath:model.autoPath){
       const point=[side*x,side*y];
       if(previous)line(...previous,...point,'#fff4bb',.6,[1,1]);
       dot(...point,1.25,'#fff4bb','#4f4240');
       previous=point
     }
   }
   s.floor.forEach(([x,y])=>ball(x,y));
   if(isRobot())model.flowers.forEach(([x,y],i)=>label(s.flowers[i],x,y,'#192c38',4));
   const [x,y,h]=s.pose;
   let a=(h+s.aim.yaw)*Math.PI/180;
   if(view.aim){
     const locked=s.camera.state==='UP' || s.camera.state==='DOWN';
     const tx=s.camera.hiveX,ty=s.camera.hiveY+model.cellY*s.camera.side;
     const col=locked?'#64ecc1':'#d4dee6';
     line(x,y,tx,ty,col,.43,[1.8,1.3]);
     dot(tx,ty,2.15,'#0000',col);dot(tx,ty,.47,col);
     line(x,y,x+Math.sin(a)*Math.min(45,s.aim.range),y-Math.cos(a)*Math.min(45,s.aim.range),'#ffda6799',.47)
   }
   if(view.truth){
     let [ox,oy,oh]=s.odometry.pose;
     ctx.save();ctx.translate(ox,oy);ctx.rotate(oh*Math.PI/180);
     ctx.strokeStyle='#73e3f4';ctx.lineWidth=.6;ctx.setLineDash([1,1]);ctx.strokeRect(-9,-9,18,18);ctx.restore()
   }
   if(trace){
     const start=Math.max(1,s.tick-520);
     for(let i=start;i<=s.tick;i+=1){
       let before=trace.points[i-1],here=trace.points[i];
       if(before&&here)line(before[0],before[1],here[0],here[1],'#e5a7ff',.39)
     }
     let point=trace.points[s.tick];
     if(point){
       ctx.save();ctx.translate(point[0],point[1]);ctx.rotate(point[2]*Math.PI/180);
       ctx.strokeStyle='#edc0ff';ctx.lineWidth=.6;ctx.setLineDash([1.5,.65]);ctx.strokeRect(-9,-9,18,18);
       line(0,0,0,-10,'#edc0ff',.6);ctx.restore()
     }
   }
   bot(s,side);
   if(view.id){
     box(x-7,y-13.7,14,3.7,'#0e2129ed',.8);label('BOB LAB',x,y-11.8,'#fff',2.12)
   }
   for(let b of s.air){dot(b[0],b[1],1.6,'#07172699');ball(b[0],b[1]-b[2]/9,b[2])}
   if(view.footprint){
     const contour=cad.envelope(s);
     if(contour){
       const col=contour.gap<0?'#ff897e':'#75ffdb';
       contour.loops.forEach((points,j)=>{
         ctx.beginPath();
         for(let [px,py] of points)ctx.lineTo(px,py);
         ctx.closePath();ctx.strokeStyle=j?'#ffce4d':col;ctx.lineWidth=.38;ctx.stroke()
       });
       const amount=contour.gap*25.4;
       box(24,-67,44,9,'#102631ee',1);
       label('V4 · WALL GAP',46,-64.4,'#aec8d2',2.05);
       label(amount.toFixed(1)+' mm',46,-60.7,col,2.9)
     }
   }
   if(view.camera){
     box(-68,-66,42,15,'#0f232ffe',1,'#637681');
     label('RECEIVED TAGS',-47,-62.6,'#acc1c9',2.25);
     for(let i=0;i<4;i++){
       const ok=s.camera.tagMask&(1<<i);box(-65+i*9.3,-59.7,8,6,ok?'#a4f5d6':'#3a515c',.75);
       label(ok?String(i+s.camera.firstTag):'–',-61+i*9.3,-56.6,ok?'#113440':'#a0b4bb',3)
     }
   }
 }
 return {render,view}
})();
