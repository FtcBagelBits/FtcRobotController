'use strict';
const $=id=>document.getElementById(id), all=sel=>Array.from(document.querySelectorAll(sel));
const token=location.hash.slice(1);
let model,standard=[],lostMs=0;
const isRobot=()=>cfg[0]==='R';
// Setup.java numbers the starts: 0 drill, 1 Primary AUTO, 2 Secondary AUTO, 4 to 7 endgame.
const START=16,PARTNER=12,SECONDARY=2,startsWithAuto=()=>cfg[START]===1||cfg[START]===SECONDARY;
const limit=()=>frames[0]?.limit??model.teleOpTicks;
let cfg=standard.slice(),frames=[],log=[],at=0,id='',build='',pilot=false,playing=false,review=false,imported='',ticking=false;
let trace=null;
let held=new Set(),pulse=0,gamepad=null,lastTime=0,debt=0,logKey='',generation=0,opening=false,waitingForRelease=false;
let intakeOn=true,three=false;
const shots=[];
const inputQueue=[];
const settings=[
 ['Seed',0,2147483000],['Turret travel (°)',60,360],['Slew (°/s)',45,720],['Camera delay (ms)',0,500],
 ['Lost frames (%)',0,100],['Feed delay (ms)',20,600],['Shot scatter (% of baseline)',0,400],['Pickup success (%)',0,100],
 ['Minimum readiness (0–100)',0,100],['Odometry drift scale',0,10],['Partner tip (s, 0 off). Repeats in the drill, once in a match',0,90],
 ['Release height (in, estimated)',4,24,0.1],
 ['Battery (V, assumed)',9,15,0.1],['PollenBot ball interval (ms, estimated)',20,3000]
];
function warn(t=''){$('warning').textContent=t;$('warning').hidden=!t}
async function api(name,data=''){
 const res=await fetch('/'+name,{method:'POST',headers:{'X-Bob':token},body:data});
 const text=await res.text();if(!res.ok)throw Error(text.slice(0,200));return text
}
function save(name,text){
 const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([text],{type:'text/plain;charset=utf-8'}));a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),3000)
}
function name(ext){return 'bob-'+cfg[0]+'-'+cfg[2]+'-'+(frames.length-1)+ext}
function keymap(){
 $('keys').innerHTML=bindings.summary(gamepad).map(row=>'<div class="row"><span>'+row[0]+'</span><kbd>'+row[1]+'</kbd></div>').join('');
 $('device').textContent=gamepad?'Controller '+(gamepad.index+1)+' · standard':'Keyboard · connect a gamepad'
}
function panel(title,html){
 pause();$('heading').textContent=title;$('content').innerHTML=html;$('dialog').showModal()
}
$('close').onclick=()=>$('dialog').close();
$('practice').onclick=()=>$('dialog').close();
function detail(k,v){return '<div class="detail"><span>'+k+'</span><b>'+v+'</b></div>'}
$('editKeys').onclick=$('guide').onclick=bindings.editor;
function showIntake(){
 $('intake').hidden=isRobot();
 $('armState').hidden=!isRobot();
 if(isRobot()){
   const r=frames[at]?.robot;
   $('armState').textContent=r?'Arm '+(r.drainerDown?'down':'up')+' · Roller '+r.roller.toFixed(2)+(r.marks>=0?' · Mark '+r.marks:''):'PollenBot controls';
   return
 }
 const pinned=review||!!imported||at>=limit();
 const on=pinned?!!frames[at]?.intakeRequest:intakeOn;
 $('intake').disabled=pinned||opening;
 $('intake').setAttribute('aria-pressed',String(on));
 const label=(pinned?'Recorded intake':'Intake')+(on?'  •  On':'  •  Off');
 if($('intake').textContent!==label)$('intake').textContent=label
}
function flipIntake(){if(!isRobot()&&!$('intake').disabled){intakeOn=!intakeOn;showIntake()}}
$('intake').onclick=flipIntake;
window.addEventListener('resize',()=>{if(three)paint()});
const liveCamera=scene.camera($('pitch'),()=>{if(three)paint()},()=>three);
$('pitch').addEventListener('pointerdown',()=>{if(three&&playing)pause()});
$('home3').onclick=()=>liveCamera.reset();
$('three').onclick=()=>{
 three=!three;$('three').setAttribute('aria-pressed',String(three));
 $('three').textContent=three?'2D':'3D';$('orbitHint').hidden=!three;
 $('pitch').classList.toggle('orbit',three);
 $('pitch').setAttribute('aria-label',(three?'3D':'Overhead')+' practice field with the hive and Bob');
 if(!three)$('pitch').width=1200;
 $('view').disabled=three;paint()
};
$('reviewShots').onclick=()=>shotRoom.open(shots,frames,cfg[1],at);
$('view').onclick=()=>{
 panel('Field overlays',Object.entries({footprint:'V4 footprint & wall gap',auto:'AUTO route · start → shot → park',trail:'Recent path',aim:'Estimated cell and direction',truth:'Pinpoint outline',id:'Robot label',camera:'Tag ID inset'}).map(([k,label])=>'<label>'+label+'<input type="checkbox" data-view="'+k+'" '+(fieldView.view[k]?'checked':'')+'></label>').join(''));
 all('[data-view]').forEach(el=>el.onchange=()=>{fieldView.view[el.dataset.view]=el.checked;paint()})
};
function pause(){
 playing=false;held.clear();pulse=0;debt=0;inputQueue.length=0;waitingForRelease=true;controls()
}
function controls(){
 if(!model||window.closedBob)return;
 showIntake();
 const end=frames.length-1;
 $('reviewShots').disabled=!shots.length||opening;
 $('start').disabled=opening||!frames.length;
 $('start').textContent=playing?'Ⅱ  Pause':review?(at<end?'▶  Replay':imported||end>=limit()?'↺  Replay':'▶  Resume'):end>=limit()?'↺  Replay':end?'▶  Resume':'▶  Start drill';
 $('badge').textContent=review?'REVIEW':end>=limit()?'FINISHED':playing?(frames[end]?.auto?'AUTO':pilot?'PILOT':'LIVE'):end>0?'PAUSED':'READY';
 $('timeline').max=Math.max(end,0);$('timeline').value=at;
 $('export').disabled=end<1||opening;$('csv').disabled=end<1;
 $('back').disabled=playing||opening||at===0;
 $('step').disabled=playing||opening||!frames.length||at>=limit()||!!imported&&at===end;
 $('latest').hidden=playing||opening||at>=end;
 $('tip').disabled=!playing||review||pilot;
 all('[data-p]').forEach(b=>{b.classList.toggle('selected',b.dataset.p===cfg[0]);b.disabled=playing||opening});
 for(let k of ['red','blue','manual','pilot','example','tune','import','teleop','reset'])$(k).disabled=playing||opening;
 $('red').classList.toggle('sel',cfg[1]===1);$('blue').classList.toggle('sel',cfg[1]===-1);
 $('startFrom').value=cfg[START];$('startFrom').disabled=playing||opening;
 $('manual').classList.toggle('sel',!pilot);$('pilot').classList.toggle('sel',pilot);
}
function add(s){
 frames.push(s);
 // The frame after a controller step records its departure. Keep the flight's own time origin.
 if(s.release)shots.push({...s.release,releaseTick:s.tick});
 for(const result of s.arrivals||[])Object.assign(shots[result.id-1],result);
 if(s.tick===0)log.push([0,s.event]);
 if(s.notes)for(let msg of s.notes.split(' | '))log.push([s.tick,msg]);
}
function startLog(){
 $('editKeys').textContent=isRobot()?'Guide':'Edit';
 lostMs=0;$('pace').hidden=true;keymap();
 shots.length=0;trace=null;$('traceNote').hidden=true;
 frames=[];log=[];logKey='';at=0;review=false;imported='';held.clear();pulse=0
}
async function fresh(force=false){
 if(!force&&frames.length>1&&!confirm('Replace this run? Save it first if you want to keep it.'))return false;
 pause();generation++;opening=true;controls();warn();
 try{
   if(id)await api('drop',id).catch(()=>{});
   const [sid,tag,initial]=(await api('new',cfg.join(','))).split('\n');
   startLog();id=sid;build=tag;add(JSON.parse(initial));
   $('status').textContent='Local session';paint();return true
 }catch(e){warn(e.message);return false}finally{opening=false;controls()}
}
async function change(next,demo=pilot){
 if(frames.length>1&&!confirm('Start a new drill with these settings? Unsaved progress will be lost.'))return false;
 cfg=next;pilot=demo;return await fresh(true)
}
all('[data-p]').forEach(b=>b.onclick=()=>{let c=cfg.slice();c[0]=b.dataset.p;if(c[0]!=='R'&&startsWithAuto())c[START]=0;change(c)});
$('startFrom').onchange=async()=>{
 const c=cfg.slice(),from=c[START];c[START]=Number($('startFrom').value);
 if(c[START]===1||c[START]===SECONDARY)c[0]='R';
 // Secondary needs a partner to open the hive. Five seconds is typical of our recordings.
 if(c[START]===SECONDARY&&!c[PARTNER])c[PARTNER]=5;
 else if(from===SECONDARY&&c[PARTNER]===5)c[PARTNER]=0;
 await change(c);controls()
};
$('red').onclick=()=>change([cfg[0],1,...cfg.slice(2)]);
$('blue').onclick=()=>change([cfg[0],-1,...cfg.slice(2)]);
$('pilot').onclick=()=>change(cfg,true);$('manual').onclick=()=>change(cfg,false);
$('example').onclick=async()=>{if(await change(cfg,true))toggle()};
$('reset').onclick=async()=>{
 const seed=cfg[2];
 if(cfg[START]>=4)cfg[2]=(seed+1)%2147483000; // a new spot and a new cell for each endgame
 if(!await fresh())cfg[2]=seed
};
$('tip').onclick=()=>pulse|=16;
$('tune').onclick=()=>{
 panel('Tune this drill','<p>PollenBot uses TeamCode aiming and a fixed launcher. A–D are lab experiments. December 12 logs inform forward speed, turn rate and spin-up. Camera, drift, strafe, pickup and flight settings are estimates. Feed and ball intervals are also estimates. Recorded drive paths diverged by 4.8 in RMS after 1 s and 46 in after 10 s.</p><form id="tuning">'+settings.map(([s,min,max,step=1],i)=>'<label>'+s+'<input type="number" required step="'+step+'" min="'+min+'" max="'+max+'" value="'+cfg[i+2]+'"></label>').join('')+
 '<p>Feed rounds to 20 ms ticks. Camera delay rounds up to a tick. Lab auto feed requires images at most 200 ms old. PollenBot can use a stored hive position.</p><div class="row"><button type="button" id="defaults">Restore defaults</button><button class="go">Apply and reset</button></div></form>');
 all('#tuning input').forEach((el,i)=>{
   el.closest('label').hidden=isRobot()?[1,2,8].includes(i):i===13
 });
 $('defaults').onclick=()=>all('#tuning input').forEach((e,i)=>e.value=standard[i+2]);
 $('tuning').onsubmit=async e=>{e.preventDefault();const next=[...cfg.slice(0,2),...all('#tuning input').map(el=>Number(el.value)),cfg[START]];$('dialog').close();await change(next)}
};
const seconds=ticks=>(ticks/model.hz).toFixed(2);
function time(t){return Math.floor(t/(60*model.hz))+':'+String(Math.floor(t/model.hz)%60).padStart(2,'0')}
function frameTime(t){return time(t)+'.'+String(Math.round((t%model.hz)*100/model.hz)).padStart(2,'0')}
function paint(){
 const s=frames[at];if(!s)return;
 if(three)scene.draw($('pitch'),liveCamera,s,cfg[1],frames);
 else fieldView.render(s,cfg[1],frames,trace);
 showIntake();
 $('reviewShots').disabled=!shots.length||opening;
 const title='Review shots'+(shots.length?'  ·  '+shots.length:'');
 if($('reviewShots').textContent!==title)$('reviewShots').textContent=title;
 $('clock').textContent=time((s.auto?model.autoTicks:s.limit)-s.tick+model.hz-1);
 $('pips').innerHTML=[0,1,2,3].map(i=>'<i class="'+(i<s.balls.load?'full':'')+'"></i>').join('');
 $('made').textContent=s.balls.scored;$('shots').textContent=s.balls.released;$('tips').textContent=s.hive.tips;$('picked').textContent=s.balls.collected;
 $('inside').textContent=s.hive.tippingTicks?'Tipping':s.hive.inside+' / '+s.hive.needed+(s.hive.nectar?' + '+s.hive.nectar+' nectar':'');
 $('points').textContent=s.points;$('why').textContent=s.why;
 $('fifth').textContent=s.balls.blocked;$('parked').textContent=s.parked?'Yes':'No';
 const ok=s.why==='Ready'||s.why==='Feeding'||s.why==='Auto release';
 $('why').classList.toggle('ok',ok);$('lights').style.background=ok?'#14a679':'#e3b133';
 $('scoreLabel').textContent=s.robot?'Flywheel':'Readiness index';
 $('mark').hidden=!!s.robot;
 $('score').textContent=s.robot?s.robot.tps.toFixed(0)+' / '+s.robot.target.toFixed(0)+' tps':s.aim.readiness;$('level').style.width=s.aim.readiness+'%';$('mark').style.left=cfg[10]+'%';
 const measures=[['Camera',s.camera.state+' · '+(s.camera.ageMs<0?'—':s.camera.ageMs+' ms')],['Velocity',Math.hypot(s.motion.vx,s.motion.vy).toFixed(1)+' in/s'],['Range',s.aim.range.toFixed(1)+' in'],['Turret / hood',s.aim.yaw.toFixed(1)+'° / '+s.aim.hood.toFixed(1)+'°']];
 if(s.robot)measures[3]=['Circle',s.robot.phase];
 $('telemetry').innerHTML=measures.map(([k,v])=>'<div class="row"><span>'+k+'</span><strong>'+v+'</strong></div>').join('');
 $('timeline').max=frames.length-1;$('timeline').value=at;
 $('position').textContent=frameTime(at);
 $('timeline').setAttribute('aria-valuetext',frameTime(at)+' elapsed');
 if(logKey!==s.eventCount){
   logKey=s.eventCount;$('history').replaceChildren();
   for(const [tick,event] of log.filter(e=>e[0]<=s.tick).reverse().slice(0,60)){
     let b=document.createElement('button');b.innerHTML='<time>'+frameTime(tick)+'</time>'+event;b.onclick=()=>seek(tick);$('history').append(b)
   }
   $('history').scrollTop=0
 }
 $('version').textContent='Bob Lab · '+build+' · Seed '+cfg[2]+' · '+seconds(s.tick)+' s'
}
$('inspect').onclick=()=>{
 const s=frames[at];if(!s)return;
 const raw=trace?.points[at];
 panel('Frame '+at+' · '+seconds(at)+' s','<p>Before the next controller tick. Distances are in inches and angles are in degrees. Pose and vision values are from the latest sensor sample.</p>'+
 (trace?detail('Recorded position',raw?raw.map(v=>v.toFixed(1)).join(' / '):'Gap'):'')+detail('Release decision',s.why)+detail('True x, y, heading',s.pose.join(' / '))+detail('Pinpoint',s.odometry.valid?s.odometry.pose.join(' / '):'Lost')+
 detail('Tags received',[0,1,2,3].filter(i=>s.camera.tagMask&(1<<i)).map(i=>i+s.camera.firstTag).join(', ')||'None')+detail('Center correction',s.camera.correction+' in')+
 detail('Turret actual / requested',s.aim.yaw+'° / '+s.goal.yaw+'°')+detail('Hood actual / requested',s.aim.hood+'° / '+s.goal.hood+'°')+
 detail('Model exit speed / request',s.aim.speed+' / '+s.goal.speed+' in/s')+detail('Feed remaining',s.feeder.pendingTicks*1000/model.hz+' ms')+
 (s.robot?detail('Flywheel / target',s.robot.tps+' / '+s.robot.target+' ticks/s')+detail('Drainer command',s.robot.arm)+detail('Continuous feed',s.robot.feeding?'On':'Off'):'')+
 detail('Balls in flight',s.air.length)+detail('Misses',s.balls.missed)+detail('Fifth-ball risks',s.balls.blocked)+detail('Partner tips',s.hive.partnerTips)+
 detail('Wheel commands',s.wheels.map(v=>v.toFixed(2)).join(' / '))+'<p>The field view shows truth. Bob uses the delayed camera frame and Pinpoint estimate. Use the timeline below the field to inspect another frame.</p>')
};
function readPad(){
 const pads=navigator.getGamepads?.()||[];
 const pad=Array.from(pads).find(p=>p?.connected&&p.mapping==='standard')||null;
 if(gamepad?.index!==pad?.index){
    if(gamepad&&!pilot&&!review)pause();
    gamepad=pad;keymap()
 }
 gamepad=pad;
 bindings.poll(pad);
 if(pad&&waitingForRelease&&!pad.buttons.some(b=>b.pressed)&&pad.axes.every(x=>Math.abs(x)<.16))waitingForRelease=false;
}
function action(i){
 if(i===10){if(!document.hidden&&document.hasFocus())toggle();return}
 if(i===6&&!isRobot()){flipIntake();return}
 if(isRobot()&&playing&&!review&&!pilot)pulse|=bindings.edge(i);
 if(!playing||review||pilot)return;
 if(i===11)pulse|=16;if(i===12)pulse|=256
}
window.addEventListener('keydown',e=>{
 if($('dialog').open){bindings.captureKey(e);return}
 if(e.metaKey||e.ctrlKey||e.altKey)return;
 if(!playing&&!opening&&frames.length&&['Comma','Period'].includes(e.code)&&!e.target.matches?.('select,input[type=number]')){
   e.preventDefault();$(e.code==='Comma'?'back':'step').click();return
 }
 const i=bindings.find(e.code);
 if(i<0)return;
 if(!playing&&e.target.matches?.('select,input,button')&&
    (e.code.startsWith('Arrow')||e.code==='Space'))return;
 e.preventDefault();if(e.repeat)return;
 action(i);
 if(playing&&!review&&!pilot)held.add(e.code)
});
window.addEventListener('keyup',e=>held.delete(e.code));
window.addEventListener('blur',pause);
window.addEventListener('gamepaddisconnected',()=>{if(!pilot&&!review)pause()});
document.addEventListener('visibilitychange',()=>{if(document.hidden)pause()});
function seek(i){pause();review=true;at=i;controls();paint()}
$('timeline').oninput=e=>seek(+e.target.value);
function toggle(){
 if(opening||!id)return;
 if(playing){pause();return}
 if(!trace)warn();
 if(at===frames.length-1){
   if(at===limit()||imported){at=0;review=true}
   else review=false
 }
 playing=true;lastTime=performance.now();debt=0;controls()
}
$('start').onclick=toggle;
$('back').onclick=()=>seek(at-1);
$('latest').onclick=()=>seek(frames.length-1);
$('step').onclick=()=>{if(at<frames.length-1)seek(at+1);else if(!imported){review=false;advance(1)}};
async function advance(n){
 if(ticking||opening||!id)return;
 ticking=true;const g=generation,wasAuto=frames.at(-1).auto;
 if(wasAuto)n=Math.min(n,model.autoTicks-frames.length+1);
 try{
   const samples=pilot?[intakeOn?'demo-in':'demo-out']:inputQueue.length?inputQueue.splice(0,n):[bindings.input()];
   let data=await api('step',[id,frames.length-1,n,...samples].join('\n'));
   if(g!==generation||!data)return;
   data.trim().split('\n').forEach(l=>add(JSON.parse(l)));
   if(!review)at=frames.length-1;
   if(at>=limit())pause();
   else if(wasAuto&&!frames.at(-1).auto&&!pilot){
     pause();warn('AUTO is over. Coach: call LOAD, UP SIDE and what SWARM needs. Press Resume to start TeleOp.')
   }
   else if(!playing)controls();
   paint();$('export').disabled=false;$('csv').disabled=false
 }catch(e){if(g===generation){pause();warn(e.message)}}finally{ticking=false}
}
function loop(now){
 if(window.closedBob)return;
 readPad();
 if(playing&&!document.hidden){
   if(now-lastTime>250){pause();warn('Paused because the browser stopped updating. Resume when ready.')}
   else{
    debt+=Math.max(0,now-lastTime)*Number($('rate').value);lastTime=now;
    const dt=1000/model.hz;
    const count=Math.min(8,Math.floor(debt/dt));
    if(!review&&!pilot){
      // Keep sampling while an earlier request is in flight. A one-tick
      // button press must survive even when several ticks travel together.
      const take=Math.min(count,8-inputQueue.length);
      for(let i=0;i<take;i++)inputQueue.push(bindings.input());
      debt-=take*dt;
      if(inputQueue.length&&!ticking)advance(inputQueue.length)
    }else if(count>0&&!ticking){
      debt-=count*dt;
      if(review){at=Math.min(frames.length-1,at+count);if(at===frames.length-1)pause();paint()}
      else advance(count)
    }
    if(debt>150){
      lostMs+=debt-150;debt=150;
      $('pace').textContent='Playback fell behind by '+(lostMs/1000).toFixed(2)+' s. Reduce playback speed or switch to 2D.';
      $('pace').hidden=false
    }
   }
 }
 requestAnimationFrame(loop)
}
$('export').onclick=async()=>{pause();try{save(name('.bob'),imported||await api('tape',id))}catch(e){warn(e.message)}};
$('csv').onclick=()=>{
 pause();save(name('.csv'),['tick,time_s,x_in,y_in,heading_cw_deg,vx,vy,turn_rate,yaw,hood,exit_in_s,desired_heading,range_in,readiness,load,picked,released,scored,misses,blocked,tag_mask,cluster,age_ms,vision,decision,tips,event,profile,flywheel_tps,target_tps,roller,feeding,driver_mark,build,model_status,points,parked,auto',
 ...frames.map(s=>[s.tick,seconds(s.tick),...s.pose,s.motion.vx,s.motion.vy,s.motion.turnRate,
   s.aim.yaw,s.aim.hood,s.aim.speed,s.aim.heading,s.aim.range,s.aim.readiness,
   s.balls.load,s.balls.collected,s.balls.released,s.balls.scored,s.balls.missed,s.balls.blocked,
   s.camera.tagMask,s.camera.firstTag,s.camera.ageMs,s.camera.state,s.why,s.hive.tips,s.notes,cfg[0],s.robot?.tps,s.robot?.target,s.robot?.roller,s.robot?.feeding,s.robot?.marks,build,'estimated',s.points,s.parked,s.auto].join(','))].join('\n'))
};
$('import').onclick=()=>$('file').click();
$('file').onchange=async e=>{
 const file=e.target.files[0];if(!file)return;e.target.value='';
 if(file.size>800000){warn('Replay file too large.');return}
 if(frames.length>1&&!confirm('Replace the current run with this replay?'))return;
 pause();opening=true;generation++;controls();
 try{
   const data=await file.text(),result=await api('replay',data),parsed=result.trim().split('\n').map(JSON.parse);
   const values=data.split('\n')[1].trim().split(',').map((x,i)=>i?+x:x);
   cfg=values.concat(standard.slice(values.length));startLog();
   parsed.forEach(add);imported=data;review=true;paint();warn()
 }catch(e){warn(e.message)}finally{opening=false;controls()}
};
$('compare').onclick=()=>{
 panel('Compare experimental profiles A–D','<p>These profiles use lab controls and per-ball feed. PollenBot is excluded.</p><p>Run the scripted pilot for two minutes per profile. Identical starting layouts and random seeds, with separate intake, shot and camera noise. The driver adjusts its route to each profile.</p><label>Paired seeds<select id="pairs"><option>5</option><option selected>30</option></select></label><div id="results"></div><p>Uses your current tuning, including intake and partner timing. These are uncalibrated drill outcomes. They cannot predict a competition score.</p><button class="go" id="runBatch">Run comparison</button>');
 if(frames.length>1&&!isRobot()){
  const same=document.createElement('button');same.textContent='Compare current inputs';same.style.marginLeft='8px';
  $('runBatch').after(same);
  same.onclick=async()=>{
   same.disabled=true;const out=$('results');
   try{
    const src=imported||await api('tape',id);
    const data=await api('compare',src);
    const rows=data.trim().split('\n').slice(1).map(l=>l.split(','));
    out.innerHTML='<table><tr><th>Profile</th><th>Sent</th><th>Scored</th><th>Ready (s)</th></tr>'+rows.map(r=>'<tr><td>'+r[0]+'</td><td>'+r[3]+'</td><td>'+r[4]+'</td><td>'+r[10]+'</td></tr>').join('')+'</table><p>Same recorded stick and button inputs, including manual overrides. Paths may diverge as controllers respond. This tests the full input file, even while reviewing one frame.</p><button>Export results ↓</button>';
    out.querySelector('button').onclick=()=>save('same-inputs.csv',data)
   }catch(e){out.textContent=e.message}finally{same.disabled=false}
  }
 }
 $('runBatch').onclick=async e=>{
  const n=+$('pairs').value,box=$('results'),button=e.currentTarget;
  button.disabled=true;button.textContent='Running '+n*4+' drills…';
  try{
    const result=await api('batch',cfg.join(',')+'\n'+n);
    const rows=result.trim().split('\n').slice(1).map(l=>l.split(',').slice(0,13).map((v,i)=>i?Number(v):v));
    let table='<table><thead><tr><th>Profile</th><th>Picked</th><th>Scored</th><th>Δ vs A</th></tr></thead><tbody>';
    for(const p of 'ABCD'){
      const group=rows.filter(r=>r[0]===p);
      const mean=a=>a.reduce((x,y)=>x+y,0)/a.length;
      const diff=group.map((r,i)=>r[4]-rows[i*4][4]),m=mean(diff);
      const ci=(n===5?2.776:2.045)*Math.sqrt(mean(diff.map(d=>(d-m)**2))/(n-1));
      table+='<tr><td>'+p+'</td><td>'+mean(group.map(r=>r[2])).toFixed(1)+'</td><td>'+mean(group.map(r=>r[4])).toFixed(1)+'</td><td>'+(p==='A'?'—':m.toFixed(1)+' ± '+ci.toFixed(1))+'</td></tr>'
    }
    box.innerHTML=table+'</tbody></table><p>Mean pollen per run. Differences use paired 95% t intervals for simulation noise only.</p><button id="batchCsv">Export results ↓</button>';
    box.querySelector('button').onclick=()=>save('paired-runs.csv',result)
  }catch(e){box.textContent=e.message}finally{button.disabled=false;button.textContent='Run comparison'}
 }
};
$('quit').onclick=async()=>{pause();if(confirm('End this local server and all of its practice tabs?')){
 await api('quit');document.body.innerHTML='<main><h1>Session closed</h1><p>You can close this tab.</p></main>';window.onblur=null;location.hash='';window.closedBob=true
}};
$('cad').onclick=()=>cad.inspect(frames[at]);
async function boot(){
 try{
   model=JSON.parse(await api('defaults'));
   standard=model.profile.split(',').map((v,i)=>i?Number(v):v);cfg=standard.slice()
 }catch(e){warn('Cannot connect. Reopen the complete link printed in Terminal.');return}
 try{bindings.load(await api('bindings'))}catch(_){/* In-memory defaults still work. */}
 keymap();await fresh(true);requestAnimationFrame(loop);
 cad.load(token,()=>{if(!window.closedBob&&(three||fieldView.view.footprint))paint()})
}
boot();
$('teleop').onclick=()=>{panel('Open a team recording',
 '<p>Choose a local PollenBot TeleOp CSV. The first 120 seconds of sticks, triggers, R1 and L1 are replayed against the selected profile. The dashed lilac outline follows recorded READY poses, anchored to the virtual start.</p>'+
 '<p>Camera observations, field and ball outcomes are simulated. Circle and real hive events cannot be recovered from these columns. The original CSV stays in the browser. Saving a run exports only the derived controls.</p><button class="go" id="chooseTrace">Choose CSV</button>');$('chooseTrace').onclick=()=>$('traceFile').click()};
$('traceFile').onchange=async e=>{
 const f=e.target.files[0];e.target.value='';if(!f)return;
 $('dialog').close();if(f.size>12*1024*1024){warn('Choose one TeleOp recording under 12 MiB.');return}
 if(frames.length>1&&!confirm('Replace the current run?'))return;
 opening=true;generation++;controls();
 try{
   cfg=cfg.with(START,0);
   const local=convertTeleOp(await f.text(),cfg,build,{...model,limit:model.teleOpTicks});
   const res=await api('replay',local.tape);
   const parsed=res.trim().split('\n').map(JSON.parse);
   startLog();trace=local;imported=local.tape;review=true;
   parsed.forEach(add);paint();warn();
   $('traceNote').hidden=false;
   $('traceNote').textContent='Input replay · Lilac = recorded pose relative to first READY frame. '+local.missing+' of '+(local.ticks+1)+' poses unavailable. '+local.gaps+' input ticks neutralized during gaps. Field and scores are simulated.'
 }catch(err){warn(err.message)}finally{opening=false;controls()}
};
