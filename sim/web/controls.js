'use strict';
// Two key slots per action. A duplicate assignment swaps the two controls.
const bindings=(()=>{
 const actions=[
  ['Forward','ArrowUp','KeyW'],['Backward','ArrowDown','KeyS'],['Left','ArrowLeft','KeyA'],['Right','ArrowRight','KeyD'],
  ['Turn left','KeyQ'],['Turn right','KeyE'],['Toggle intake','KeyI','',7],['Reverse / clear jam','KeyR','',6],
  ['Auto feed · hold','KeyF','',1],['Manual feed','Space','',5],['Pause / resume','KeyP','',9],
  ['Partner tip','KeyT'],['Jam feeder','KeyJ'],['Hide tags','KeyV'],['Half tags','KeyH'],['Lose odometry','KeyO']
 ];
 const buttonNames=['Cross','Circle','Square','Triangle','L1','R1','L2','R2','Share','Options','L3','R3','D-pad ↑','D-pad ↓','D-pad ←','D-pad →'];
 const defaults=()=>actions.map(([,a,b='',n])=>[a,b,n===undefined?'':String(n)]);
 const valid=/^(Key[A-Z]|Digit[0-9]|Numpad[0-9]|Arrow(Up|Down|Left|Right)|Space|Shift(Left|Right)|Minus|Equal|Comma|Period|Slash|Bracket(Left|Right)|Backslash|Semicolon|Quote|Backquote)$/;
 const short={ArrowUp:'↑',ArrowDown:'↓',ArrowLeft:'←',ArrowRight:'→',ShiftLeft:'L Shift',ShiftRight:'R Shift',Minus:'−',Equal:'=',Comma:',',Period:'.',Slash:'/'};
 const desc=k=>short[k]||k.replace(/^Key|^Digit/,'')||'—';
 let map=defaults(),field=false,draft,capture,down=new Set();
 function load(raw){
   let [mode,...rows]=raw.split(','),seen=new Set();
   if(!['0','1'].includes(mode)||rows.length!==actions.length)return;
   let next=rows.map(s=>s.split('.'));
   for(const r of next){
     if(r.length!==3||!r[0])return;
     for(let i=0;i<3;i++){
       let key=r[i];if(!key)continue;
       if((i===2?!/^([0-9]|1[0-5])$/.test(key):!valid.test(key))||seen.has(key))return;
       seen.add(key)
     }
   }
   field=mode==='1';map=next
 }
 const pretty=i=>map[i].slice(0,2).filter(Boolean).map(desc).join(' / ');
 function summary(pad){
   function hint(i){return pad&&map[i][2]!==''?buttonNames[map[i][2]]:pretty(i)}
   return [[field?'Field drive':'Drive / strafe',pad?'Left stick':[0,2,1,3].map(i=>desc(map[i][0])).join(' ')],
     ['Turn',pad?'Right stick':hint(4)+' '+hint(5)],...[6,7,8,9,10].map(i=>[actions[i][0],hint(i)])]
 }
 function assign(i,j,key){
   if(key){
     for(const r of draft){
       const b=r.indexOf(key);
       if(b<0)continue;
       if(b===0&&!draft[i][j]){
         $('keyHelp').textContent='That primary key is in use. Set its replacement first.';
         return
       }
       r[b]=draft[i][j];break
     }
   }
   draft[i][j]=key;capture=null;render()
 }
 function render(){
   $('bindRows').innerHTML=draft.map((r,i)=>'<div><span>'+actions[i][0]+'</span>'+
     r.slice(0,2).map((k,j)=>'<button data-key="'+i+':'+j+'" class="'+(capture===i+':'+j?'listen':'')+'" aria-label="'+actions[i][0]+' key '+(j+1)+'">'+(capture===i+':'+j?'Press key':desc(k))+'</button>').join('')+
     (i>=6?'<select aria-label="'+actions[i][0]+' gamepad" data-pad="'+i+'"><option value="">—</option>'+
     buttonNames.map((name,b)=>'<option value="'+b+'" '+(r[2]===String(b)?'selected':'')+'>'+name+'</option>').join('')+'</select>':'<small>'+(i<4?'Left stick':'Right stick')+'</small>')+'</div>').join('');
   all('[data-key]').forEach(el=>el.onclick=()=>{capture=el.dataset.key;render()});
   all('[data-pad]').forEach(el=>el.onchange=()=>assign(+el.dataset.pad,2,el.value))
 }
 function editor(){
   draft=map.map(r=>r.slice());capture=null;
   panel('Customize controls','<p>Click a key, then press its replacement. Duplicate keys swap. Backspace clears an alternate. Use letters, arrows, numbers, punctuation, Shift or Space.</p>'+
    '<label>Drive direction<select id="relative"><option value="0">Bob’s front</option><option value="1">Overhead field</option></select></label>'+
    '<div class="bindhead"><b>Action</b><b>Primary</b><b>Alternate</b><b>Controller</b></div><div id="bindRows"></div>'+
    '<p id="keyHelp">Intake starts on. Reverse takes priority while held. Hold auto feed to allow shots, or press manual feed to override readiness.</p>'+
    '<div class="row saveRow"><button id="defaultKeys">Restore defaults</button><button class="go" id="saveKeys">Save controls</button></div>');
   $('relative').value=field?'1':'0';render();
   $('defaultKeys').onclick=()=>{draft=defaults();capture=null;$('relative').value='0';render()};
   $('saveKeys').onclick=async e=>{
     map=draft;field=$('relative').value==='1';keymap();e.currentTarget.disabled=true;
     try{await api('bindings',[+field,...map.map(r=>r.join('.'))].join(','))}
     catch(err){warn('Controls changed for this session only. '+err.message)}
     if($('bindRows'))$('dialog').close()
   }
 }
 function captureKey(e){
   if(!capture||!$('bindRows')||e.metaKey||e.ctrlKey||e.altKey)return;
   e.preventDefault();if(e.repeat)return;
   let [i,j]=capture.split(':').map(Number);
   if(e.code==='Escape'){capture=null;render()}
   else if(valid.test(e.code))assign(i,j,e.code);
   else if(e.code==='Backspace'&&j===1)assign(i,j,'');
   else $('keyHelp').textContent='Choose a letter, number, arrow, punctuation, Shift or Space. Escape cancels.'
 }
 function poll(pad){
   const now=new Set();
   if(pad)map.forEach((r,i)=>{if(r[2]!==''&&pad.buttons[+r[2]]?.pressed)now.add(i)});
   for(let i of now)if(!down.has(i)&&!$('dialog').open&&(!waitingForRelease||i===10))action(i);
   down=now
 }
 function pressed(i){
   return +(map[i].slice(0,2).some(code=>held.has(code))||(!waitingForRelease&&down.has(i)))
 }
 function input(){
   function axis(i){let x=waitingForRelease?0:gamepad?.axes[i]||0;return Math.abs(x)>.12?Math.round(x*1000)/1000:0}
   let f=pressed(0)-pressed(1)||-axis(1),r=pressed(3)-pressed(2)||axis(0);
   if(field){
     const a=frames[at].pose[2]*Math.PI/180,c=Math.cos(a),s=Math.sin(a);
     const x=f*c+r*s,y=r*c-f*s,d=Math.max(1,Math.abs(x),Math.abs(y));
     f=x/d;r=y/d
   }
   const bits=pulse|(pressed(7)?2:intakeOn?1:0)|pressed(8)*4|pressed(9)*8|pressed(13)*32|pressed(14)*64|pressed(15)*128;
   pulse=0;
   return [f,r,pressed(5)-pressed(4)||axis(2),bits].join(',')
 }
 return {editor,input,summary,poll,captureKey,load,find:code=>map.findIndex(row=>row.slice(0,2).includes(code))}
})();
