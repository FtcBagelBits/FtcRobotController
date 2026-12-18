'use strict';
// A private playback cursor. The real practice session stays paused and untouched.
const shotRoom=(()=>{
 const num=x=>x.toFixed(1);
 const missed=b=>b.reason&&b.reason!=='Scored';
 const type=b=>!b.reason?'In flight':missed(b)?'Miss':'Scored';
 function exportShots(list){
   const header='shot,release_frame,release_frame_s,mode,release_x_in,release_y_in,height_in,feed_ms,result,check_frame,flight_ms,check_x_in,check_y_in,check_z_in,alternative_x_in,alternative_y_in,profile,build,model_status';
   const rows=list.map(b=>{
     // A tape may end in midair. Export only completed checks and available alternatives.
     const check=b.reason?[b.end,(b.flightSeconds*1000).toFixed(3),...scene.point(b,1)]:Array(5).fill('');
     return [b.id,b.releaseTick,(b.releaseTick*b.dt).toFixed(2),b.auto?'Auto':'Manual',
       b.x,b.y,b.height,b.feedMs,b.reason||'In flight',...check,...(b.alt||['','']),cfg[0],build,'estimated'].join(',')
   });
   save(name($('missOnly').checked?'-misses.csv':'-shots.csv'),[header,...rows].join('\n'))
 }
 function open(book,history,side,atTick){
   if(!book.length)return;
   pause();
   const shots=book.map(b=>({...b})),last=history.length-1;
   let shot=shots.findLast(b=>b.releaseTick<=atTick)||shots[0],cursor=0,finish=0,playing=false,prior=0,raf;
   $('dialog').classList.add('cinema');
   panel('Shot review',`
    <div class="picker">
     <button id="prev" aria-label="Previous shot">‹</button><select id="pickShot" aria-label="Choose shot"></select>
     <button id="next" aria-label="Next shot">›</button>
     <label><input id="missOnly" type="checkbox"> Misses only</label><span id="count"></span>
     <button id="shotCsv" class="link">Export shots ↓</button>
    </div>
    <div class="theater">
     <div class="viewer">
      <div class="film">
       <canvas id="flight" width="1240" height="890" class="orbit" aria-label="Orbitable 3D flight path"></canvas>
       <div class="cameraBar"><button id="angle">Orbit</button><button id="sideView">Side</button><button id="topView">Above</button><button id="endView">Behind</button></div>
       <div class="legend"><span>● &nbsp;Actual</span><span id="legendAlt">┄ &nbsp;Alternative</span><small>Drag to orbit · Scroll to zoom</small></div>
      </div>
      <input id="scrub" type="range" min="0" step="any" aria-label="Flight time">
      <div class="playbar"><button id="playShot" class="go">Replay</button>
       <select id="slow" aria-label="Shot replay speed"><option value=".1">⅒×</option><option value=".25" selected>¼×</option><option value=".5">½×</option><option value="1">1×</option></select>
       <label><input id="loopShot" type="checkbox"> Loop</label><span class="grow"></span><b id="elapsed"></b>
      </div>
     </div>
     <div class="analysis">
      <div id="verdict"></div><div id="reason"></div>
      <div id="releaseFacts"></div>
      <button id="jumpRelease" class="link">Go to release frame ↗</button>
      <div id="offsets"></div>
      <div class="mapRow"><canvas id="locator" width="380" height="380" aria-label="Overhead release position"></canvas><div id="move"></div></div>
      <label id="overlay"><span>Show alternative</span><input id="showAlt" type="checkbox" checked></label>
      <div id="assume"></div>
     </div>
    </div>`);
   const film=$('flight'),select=$('pickShot'),slider=$('scrub');
   const cam=scene.camera(film,draw,()=>true,true);
   film.addEventListener('pointerdown',stop);
   const end=()=>scene.point(shot,1);
   function draw(){
     const tick=cursor>=finish&&shot.reason?shot.end:shot.start+cursor;
     const state=scene.between(history,Math.min(last,Math.max(shot.releaseTick,tick)));
     scene.draw(film,cam,state,side,history,shot,shot.flightSeconds>0?cursor*shot.dt/shot.flightSeconds:0,$('showAlt').checked);
     slider.value=cursor;
     $('elapsed').textContent=Math.round(cursor*shot.dt*1000)+' / '+Math.round(finish*shot.dt*1000)+' ms';
     $('legendAlt').hidden=!shot.alt||!$('showAlt').checked
   }
   function locator(){
     const c=$('locator').getContext('2d');
     c.setTransform(2.5,0,0,2.5,190,190);
     c.fillStyle='#1d3341';c.fillRect(-76,-76,152,152);
     c.strokeStyle='#4e6671';c.lineWidth=.8;
     for(let j=-3;j<3;j++)for(let k=-3;k<3;k++)c.strokeRect(j*23.5,k*23.5,23.5,23.5);
     const x=model.hiveX*side,y=model.cellY*shot.face;
     c.fillStyle=side===1?'#ec7974':'#519ef4';c.fillRect(x-11,-20,22,40);
     c.fillStyle='#e1edf4';c.fillRect(x-model.halfX,y-model.halfY,2*model.halfX,2*model.halfY);
     c.fillStyle='#8799a8';
     for(const [l,r,t,b] of model.obstacles)c.fillRect(l,t,r-l,b-t);
     function box(x,y,color,dashed){
       c.save();c.translate(x,y);c.rotate(shot.h*Math.PI/180);c.strokeStyle=color;
       c.lineWidth=2.3;if(dashed)c.setLineDash([4,2]);c.strokeRect(-9,-9,18,18);
       c.fillStyle=color;c.fillRect(-1.7,-10,3.4,10);c.restore()
     }
     box(shot.cx,shot.cy,'#ffd54e',false);
     if(shot.alt&&$('showAlt').checked){
       const [a,b]=shot.alt;
       c.strokeStyle='#78f8d1';c.lineWidth=1.2;c.beginPath();c.moveTo(shot.x,shot.y);c.lineTo(a,b);c.stroke();
       box(a+shot.cx-shot.x,b+shot.cy-shot.y,'#78f8d1',true)
     }
   }
   function describe(){
     $('releaseFacts').textContent='Release '+num(shot.height)+' in · Feed interval '+shot.feedMs+' ms';
     const [x,y,z]=end(),dx=x-model.hiveX*side,dy=y-model.cellY*shot.face;
     const v=$('verdict');
     v.className=missed(shot)?'bad':'';
     v.textContent=type(shot)+'   /   '+(shot.auto?'Auto':'Manual')+'   ·   '+frameTime(shot.releaseTick);
     const gap=Math.hypot(Math.max(0,Math.abs(dx)-model.halfX),Math.max(0,Math.abs(dy)-model.halfY));
     const geometric=['Wide','Short','Long','Off both axes'].includes(shot.reason);
     $('reason').textContent=geometric?shot.reason+' by '+(gap<.05?'<0.1':num(gap))+' in':shot.reason||'Flight incomplete';
     $('offsets').innerHTML=shot.reason?
       detail('Across center',num(Math.abs(dx))+' in '+(dx<0?'left':'right'))+
       detail('Depth from center',num(Math.abs(dy))+' in '+(dy*shot.face>0?'short':'long'))+
       detail('Height at check',num(z)+' in'):
       'The recording stops before the scoring check. Only the recorded part plays.';
     const b=shot.alt;
     $('overlay').hidden=!b;
     let note='',move='';
     if(b){
       const delta=(v,a,b)=>Math.abs(v)<.05?'':'<b>'+num(Math.abs(v))+' in '+(v<0?a:b)+'</b>';
       move='Example release shift<br>'+delta(b[0]-shot.x,'left','right')+delta(b[1]-shot.y,'up','down')+
         '<small>Overhead field<br>x '+num(b[0])+' · y '+num(b[1])+'</small>';
       note='Mint shows one scoring position with the same velocity, angle, scatter and timing. The controller could re-aim if you drove there.'
     }else{
       move='Release center<b>x '+num(shot.x)+'</b><b>y '+num(shot.y)+'</b>';
       note=({'Hive tipping':'The hive was tipping at arrival. Changing position alone cannot fix the timing.',
         'Cell changed':'The original cell was no longer up at arrival. Wait for the next stable cell.',
         'Below opening':'The ball was too low at the check. Shifting the release point cannot change its height.',
         'Scored':'The ball entered the open cell. No correction needed.'})[shot.reason]||
         (shot.reason?'No clear release position found for this flight. Change the shot or approach.':'Resume live practice for the result, if the drill is still open.')
     }
     $('move').innerHTML=move;
     $('assume').textContent=note+' Estimated flight only. Obstacle clearance uses a square chassis.';
     locator()
   }
   function stop(){
     playing=false;cancelAnimationFrame(raf);$('playShot').textContent=cursor>0&&cursor<finish?'Continue':'↻ Replay'
   }
   function frame(now){
     if(!playing)return;
     if(now<prior){raf=requestAnimationFrame(frame);return}
     cursor=Math.min(finish,cursor+Math.max(0,now-prior)*Number($('slow').value)/(shot.dt*1000));prior=now;
     draw();
     if(cursor>=finish){
       if(!$('loopShot').checked){stop();return}
       cursor=0;prior=now+350
     }
     raf=requestAnimationFrame(frame)
   }
   function play(){
     if(cursor>=finish)cursor=0;
     playing=true;prior=performance.now();$('playShot').textContent='Ⅱ Pause';raf=requestAnimationFrame(frame)
   }
   function choose(){
     shot=shots[+select.value-1];finish=Math.min(shot.flightSeconds/shot.dt,last-shot.start);
     slider.max=finish;cursor=0;stop();
     $('playShot').disabled=slider.disabled=finish<=0;
     $('prev').disabled=select.selectedIndex<=0;$('next').disabled=select.selectedIndex>=select.length-1;
     $('count').textContent=(select.selectedIndex+1)+' of '+select.length;
     describe();draw();if(finish>0)play()
   }
   function populate(){
     const list=shots.filter(b=>!$('missOnly').checked||missed(b));
     $('shotCsv').textContent=$('missOnly').checked?'Misses CSV ↓':'Shots CSV ↓';
     $('shotCsv').onclick=()=>exportShots(list);
     select.replaceChildren(...list.map(b=>new Option('#'+b.id+'   ·   '+frameTime(b.releaseTick)+'   ·   '+type(b),b.id)));
     select.value=(list.includes(shot)?shot:list.find(b=>b.id>shot.id)||list.at(-1)).id;choose()
   }
   $('missOnly').disabled=!shots.some(missed);$('missOnly').onchange=populate;
   $('jumpRelease').onclick=()=>{stop();$('dialog').close();seek(shot.releaseTick);$('timeline').focus()};
   $('prev').onclick=()=>{select.selectedIndex--;choose()};
   $('next').onclick=()=>{select.selectedIndex++;choose()};select.onchange=choose;
   $('playShot').onclick=()=>playing?stop():play();
   slider.oninput=()=>{cursor=+slider.value;stop();draw()};
   $('showAlt').onchange=()=>{locator();draw()};
   $('angle').onclick=()=>cam.reset();$('sideView').onclick=()=>cam.reset(90,6);
   $('topView').onclick=()=>cam.reset(0,89.99);$('endView').onclick=()=>cam.reset(shot.face===1?0:180,12);
   $('dialog').addEventListener('close',()=>{
     stop();$('dialog').classList.remove('cinema');if(!$('dialog').open)$('content').replaceChildren()
   },{once:true});
   populate()
 }
 return {open}
})();
