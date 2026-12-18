'use strict';
// Only the numeric control tape is sent to the local JVM. Never transmit original notes.
function convertTeleOp(csv,profile,buildTag,model){
 const table=[];let row=[],val='',quoted=false;
 csv=csv.replace(/^\uFEFF/,'')+'\n';
 for(let i=0;i<csv.length;i++){
   const ch=csv[i];
   if(ch==='"'){
     if(quoted&&csv[i+1]==='"'){val+='"';i++}else quoted=!quoted
   }else if(!quoted&&(ch===','||ch==='\n')){
     row.push(val.trim());val='';
     if(ch==='\n'){if(row.length>1)table.push(row);row=[]}
   }else val+=ch
 }
 if(quoted||table.length<3)throw Error('Expected a complete TeleOp CSV with a header and at least two observations.');
 const header=table.shift(),required=['t_s','stick_forward','stick_strafe','stick_turn','trigger_in','trigger_out','r1','l1','kind'];
 for(let k of required)if(!header.includes(k))throw Error('Missing TeleOp column '+k+'. Use the raw TeleOp log.');
 const data=[],num=v=>v!==''&&Number.isFinite(+v)?+v:null;
 let last=-1;
 for(let r of table){
   const get=k=>r[header.indexOf(k)]??'', t=num(get('t_s'));
   if(t===null||t<last||t<0)throw Error('Timestamps must increase from zero.');
   last=t;
   if(t>120)break;
   let a=required.slice(1,6).map(k=>num(get(k)));
   if(a.some((x,i)=>x===null||Math.abs(x)>1||(i>2&&x<0)))throw Error('Missing or invalid gamepad values at '+t+' s.');
   const down=k=>['1','true','1.0'].includes(get(k).toLowerCase());
   const buttons=profile[0]==='R'?((down('l1')?512:0)|(down('r1')?8:0)):(a[3]>.1?1:0)|(a[4]>.1||down('l1')?2:0)|(down('r1')?8:0);
   const pose=['x_in','y_in','heading_deg'].map(k=>num(get(k)));
   const point=get('odom_status')==='READY'&&pose.every(x=>x!==null)?pose:null;
   data.push({t,point,cmd:get('kind')==='STOP'?'0,0,0,0':[...a.slice(0,3),buttons,...(profile[0]==='R'?[a[3]-a[4]]:[])].join(',')})
 }
 if(data.length<2||last<=0)throw Error('No usable samples in the first two minutes.');
 const anchor=data.find(x=>x.point)?.point;
 const tape=[buildTag,profile.join(',')],points=[],ticks=Math.min(model.limit,Math.ceil(last*model.hz));
 let j=0,missing=0,gaps=0;
 for(let i=0;i<=ticks;i++){
   const t=i/model.hz;
   while(j+1<data.length&&data[j+1].t<=t)j++;
   const prev=data[j],next=data[j+1];
   const active=t>=prev.t&&t-prev.t<=.25;
   if(i<ticks)tape.push(active?prev.cmd:'0,0,0,0');
   if(!active&&i<ticks)gaps++;
   let pos=null;
   if(active&&prev.point&&t-prev.t<=.001)pos=prev.point;
   else if(active&&prev.point&&next?.point&&next.t-prev.t<=.25){
     pos=prev.point.map((x,k)=>{
       let d=next.point[k]-x;
       if(k===2)d-=360*Math.floor((d+180)/360);
       return x+d*(t-prev.t)/(next.t-prev.t)
     })
   }
   if(!pos){points.push(null);missing++;continue}
   // Log frame is forward, left, CCW. Align first valid pose to the simulated start.
   const dx=pos[0]-anchor[0],dy=pos[1]-anchor[1],a=anchor[2]*Math.PI/180;
   const side=profile[1];
   points.push([side*(model.startX+dx*Math.sin(a)-dy*Math.cos(a)),
                side*(model.startY-dx*Math.cos(a)-dy*Math.sin(a)),(side===1?0:-180)+anchor[2]-pos[2]])
 }
 return {tape:tape.join('\n')+'\n',points,missing,gaps,ticks}
}
if(typeof module!=='undefined')module.exports=convertTeleOp;
