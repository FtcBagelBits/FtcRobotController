'use strict';
// One local WebGL context shared by the field, shot replay and assembly viewer.
// The vertex shader and scene.draw share the same inch coordinates and perspective.
const cad=(()=>{
 const canvas=document.createElement('canvas');
 let gl,program,meta,footprints,groups=[],data,enabled=true,failed='',refresh=()=>{};
 const vertex=`#version 300 es
 precision highp float;
 precision highp int;
 layout(location=0) in vec4 part;
 uniform vec4 robot;
 uniform vec3 center;
 uniform vec4 view;
 uniform vec4 crop;
 uniform float distanceToEye;
 uniform float scale;
 uniform float spread;
 uniform int layer;
 out vec3 eye;
 flat out int style;
 mat2 turn(float h){return mat2(cos(h),sin(h),-sin(h),cos(h));}
 void main(){
   vec3 p=part.xyz/80.;
   style=int(part.w);
   // Vertical axis through the 146 mm ring. The plate and drive servo stay fixed.
   vec2 pivot=vec2(0.,-18.042);
   if(layer>=4)p.xy=pivot+turn(robot.w)*(p.xy-pivot);
   p.z+=spread*(layer<2?0.:layer==2?40.:layer==3?95.:155.);
   if(layer==5)p.y-=spread*42.;
   p=(p+vec3(0.,20.9,52.))/25.4;
   p.xy=turn(robot.z)*p.xy+robot.xy;
   p-=center;
   float r=dot(p.xy,view.yx);
   eye=vec3(p.x*view.x-p.y*view.y, p.z*view.z-r*view.w,
            r*view.z+p.z*view.w);
   float d=distanceToEye-eye.z;
   vec2 clip=(eye.xy*distanceToEye*scale+crop.xy*d)*crop.zw;
   gl_Position=vec4(clip,-eye.z*0.37,d);
 }`;
 const fragment=`#version 300 es
 precision highp float;
 precision highp int;
 in vec3 eye;
 flat in int style;
 uniform int layer;
 uniform int colored;
 uniform float distanceToEye;
 out vec4 pixel;
 const vec3 groups[6]=vec3[6](vec3(.51,.67,.78),vec3(.21,.84,.69),vec3(.69,.52,.94),
    vec3(.95,.56,.32),vec3(1.,.78,.25),vec3(.22,.72,1.));
 const vec3 stock[18]=vec3[18](
   vec3(.68,.72,.76),vec3(.93,.95,1.),vec3(.85),vec3(.32),vec3(.23),vec3(.95,.95,.91),
   vec3(.21,.24,.27),vec3(.74),vec3(.32,.5,.73),vec3(.82,.85,.89),vec3(.33),
   vec3(.81,.84,.86),vec3(.99),vec3(.79),vec3(.96),vec3(1.,.78,.04),vec3(.6),vec3(.24,.28,.31));
 void main(){
   vec3 n=normalize(cross(dFdx(eye),dFdy(eye)));
   vec3 look=normalize(vec3(0.,0.,distanceToEye)-eye);
   if(dot(n,look)<0.)n=-n;
   vec3 light=normalize(vec3(-.46,.8,.53));
   float diffuse=.44+.48*max(0.,dot(n,light))+.13*max(0.,n.z);
   float rim=pow(1.-max(dot(n,look),0.),3.);
   float gleam=pow(max(dot(n,normalize(look+light)),0.),32.);
   vec3 base=stock[style];
   if(colored==1)base=groups[layer]*(.57+.46*base.g);
   pixel=vec4(base*diffuse+vec3(.11,.14,.17)*rim+gleam*.2,1.);
 }`;
 function init(){
   gl=canvas.getContext('webgl2',{antialias:true,alpha:true});
   if(!gl)throw Error('WebGL 2 is unavailable. The schematic remains active.');
   program=gl.createProgram();
   for(const [type,src] of [[gl.VERTEX_SHADER,vertex],[gl.FRAGMENT_SHADER,fragment]]){
     const shader=gl.createShader(type);
     gl.shaderSource(shader,src);gl.compileShader(shader);
     if(!gl.getShaderParameter(shader,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(shader));
     gl.attachShader(program,shader);gl.deleteShader(shader)
   }
   gl.linkProgram(program);
   if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
   gl.useProgram(program);gl.enable(gl.DEPTH_TEST);
   const input=new DataView(data);
   if(input.getUint32(0)!==0x4256344d)throw Error('Bad V4 asset');
   const len=input.getUint32(4,true);
   const parsed=JSON.parse(new TextDecoder().decode(new Uint8Array(data,8,len)));
   if(parsed.format!==1||parsed.groups.length!==12)throw Error('Unknown mesh format');
   let offset=8+len;
   groups=parsed.groups.map(g=>{
     const vao=gl.createVertexArray();gl.bindVertexArray(vao);
     const xyz=new Int16Array(data,offset,g.vertices*4);offset+=xyz.byteLength;
     const idx=new (g.wide?Uint32Array:Uint16Array)(data,offset,g.faces*3);
     offset=(offset+idx.byteLength+3)&~3;
     for(const [target,arr] of [[gl.ARRAY_BUFFER,xyz],[gl.ELEMENT_ARRAY_BUFFER,idx]]){
       gl.bindBuffer(target,gl.createBuffer());gl.bufferData(target,arr,gl.STATIC_DRAW)
     }
     gl.vertexAttribPointer(0,4,gl.SHORT,false,8,0);gl.enableVertexAttribArray(0);
     return {...g,vao}
   });
   if(offset!==data.byteLength||gl.getError()!==gl.NO_ERROR)throw Error('Could not load the V4 mesh');
   meta=parsed;failed=''
 }
 function status(){
   $('cad').textContent=meta?'V4 CAD':failed?'CAD info':'CAD…';
   $('cad').title=failed||'Inspect the V4 assembly';
   $('cad').disabled=!meta&&!failed;
   refresh()
 }
 canvas.addEventListener('webglcontextlost',e=>{
   e.preventDefault();meta=null;failed='Graphics context lost. Using the schematic.';status()
 });
 canvas.addEventListener('webglcontextrestored',()=>{
   try{init()}catch(e){failed=e.message}status()
 });
 async function load(token,redraw){
   refresh=redraw;
   try{
     const response=await fetch('/model',{method:'POST',headers:{'X-Bob':token},body:''});
     if(!response.ok)throw Error('Using the schematic. To install V4, run python3 sim/install-cad.py with the private team ZIP, then reload.');
     data=await response.arrayBuffer();
     const header=new DataView(data).getUint32(4,true);
     footprints=JSON.parse(new TextDecoder().decode(new Uint8Array(data,8,header))).outlines;
     init()
   }catch(e){console.warn(e);failed=e.message}
   status()
 }
 const rad=Math.PI/180;
 // Render just the pixels around Bob. crop shifts the perspective origin into this tile.
 function render(w,h,cam,center,dist,scale,ox,oy,pose,yaw,level,visible,colored,spread){
   if(canvas.width!==w)canvas.width=w;
   if(canvas.height!==h)canvas.height=h;
   gl.viewport(0,0,w,h);
   gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
   const u=k=>gl.getUniformLocation(program,k);
   gl.uniform4f(u('robot'),pose[0],pose[1],pose[2]*rad,yaw*rad);
   gl.uniform3fv(u('center'),center);
   const a=cam.yaw*rad,e=cam.tilt*rad;
   gl.uniform4f(u('view'),Math.cos(a),Math.sin(a),Math.cos(e),Math.sin(e));
   gl.uniform4f(u('crop'),ox,oy,2/w,2/h);
   gl.uniform1f(u('distanceToEye'),dist);gl.uniform1f(u('scale'),scale);
   gl.uniform1f(u('spread'),spread);
   gl.uniform1i(u('colored'),+colored);
   for(const g of groups){
     if(g.level!==level||visible&&!visible[g.index])continue;
     gl.bindVertexArray(g.vao);
     gl.uniform1i(u('layer'),g.index);
     gl.drawElements(gl.TRIANGLES,g.faces*3,g.wide?gl.UNSIGNED_INT:gl.UNSIGNED_SHORT,0)
   }
   return canvas
 }
 function place(ctx,s,cam,center,dist,scale,project,shot){
   const [x,y,d]=project([s.pose[0],s.pose[1],6.5]);
   const size=Math.min(1600,Math.max(128,64*Math.ceil(39*scale*dist/d/64)));
   const k=Math.min(scale,1600/(39*dist/d)),span=size/k;
   const tile=render(size,size,cam,center,dist,k,-x*k,y*k,s.pose,s.aim.yaw,0,null,false,0);
   ctx.drawImage(tile,x-span/2,y-span/2,span,span)
 }
 // Support points are from the full tessellation before display simplification.
 // The convex outlines give the extreme extents along the four straight walls.
 function envelope(s){
   if(!footprints)return null;
   const [x,y,h]=s.pose;
   const c=Math.cos(h*rad),d=Math.sin(h*rad),a=s.aim.yaw*rad;
   const ca=Math.cos(a),sa=Math.sin(a);
   let gap=Infinity;
   const loops=footprints.map((loop,j)=>loop.map(([u,v])=>{
     if(j)[u,v]=[ca*u-sa*(v+18.042),sa*u+ca*(v+18.042)-18.042];
     const X=x+(c*u-d*(v+20.9))/25.4,Y=y+(d*u+c*(v+20.9))/25.4;
     gap=Math.min(gap,model.wall-Math.max(Math.abs(X),Math.abs(Y)));
     return [X,Y]
   }));
   return {loops,gap}
 }
 function inspect(s){
   if(!meta){panel('V4 CAD','<p id="cadError"></p>');$('cadError').textContent=failed;return}
   const colors=['#93b7ce','#44ddb8','#bc98f6','#fa9b60','#ffce48','#45b7ff'];
   const dialog=$('dialog');dialog.classList.add('assembly');
   const bounds=meta.hi.map((v,i)=>v-meta.lo[i]);
   panel('BioBuzzBot V4',`
     <div class="cadGrid">
      <div class="cadStage">
       <canvas id="model" width="1320" height="1190" class="orbit" aria-label="Rotatable BioBuzzBot V4 assembly"></canvas>
       <div class="cameraBar"><button id="cadReset">Orbit</button><button id="cadFront">Front</button><button id="cadSide">Side</button><button id="cadTop">Above</button></div>
       <div class="legend"><small>Drag to orbit · Scroll to zoom</small></div>
      </div>
      <div class="cadInfo">
       <div class="eyebrow">STEP  /  ${meta.solids.toLocaleString('en-US')} SOLIDS</div>
       <h3>As drawn</h3>
       <div id="sizes">${bounds.map((v,i)=>'<div><small>'+['Width','Depth','Height'][i]+'</small><b>'+(v/25.4).toFixed(2)+'″</b></div>').join('')}</div>
       <small class="depth">Depth is ${bounds[1].toFixed(1)} mm. Check the scoop and rear rails against the 457.2 mm practice square.</small>
       <div class="row"><b>Show parts</b><button id="allParts" class="link">Show all</button></div>
       <div id="parts">${meta.layers.map((name,i)=>'<div><label><input data-layer="'+i+'" type="checkbox" checked><i style="background:'+colors[i]+'"></i>'+name+'</label><button class="link" data-solo="'+i+'">Solo</button></div>').join('')}</div>
       <label>Color by assembly<input type="checkbox" id="colored" checked></label>
       <label>Separate layers<input type="checkbox" id="explode"></label>
       <div class="row"><b>Turret preview</b><span id="degrees"></span></div>
       <input type="range" id="cadYaw" aria-label="Preview turret rotation" min="-180" max="180" value="0">
       <label>Use V4 in 3D & replay<input id="useModel" type="checkbox" ${enabled?'checked':''}></label>
       <small>Inspection only. Rotation is inferred. Dimensions use the exported pose. Set release height in Tune. Collision limits use the practice square.</small>
      </div>
     </div>`);
   const c=$('model'),boxes=all('[data-layer]');
   const cam=scene.camera(c,draw);
   function draw(){
     if(!meta)return;
     const yaw=+$('cadYaw').value,explode=$('explode').checked;
     $('degrees').textContent=yaw+'°';
     const pixels=render(c.width,c.height,cam,[0,0,explode?9.5:6.4],60,
       (explode?35:40)*cam.zoom,0,0,[0,0,0],yaw,1,boxes.map(b=>b.checked),$('colored').checked,+explode);
     const ctx=c.getContext('2d');ctx.clearRect(0,0,c.width,c.height);ctx.drawImage(pixels,0,0)
   }
   $('cadReset').onclick=()=>cam.reset(145,26);
   $('cadFront').onclick=()=>cam.reset(180,4);
   $('cadSide').onclick=()=>cam.reset(90,3);
   $('cadTop').onclick=()=>cam.reset(0,89.99);
   $('allParts').onclick=()=>{boxes.forEach(b=>b.checked=true);draw()};
   all('[data-solo]').forEach(el=>el.onclick=()=>{boxes.forEach((b,i)=>b.checked=i===+el.dataset.solo);draw()});
   for(const el of [...boxes,$('explode'),$('colored'),$('cadYaw')])el.oninput=draw;
   $('useModel').onchange=()=>{enabled=$('useModel').checked;refresh()};
   dialog.addEventListener('close',()=>{dialog.classList.remove('assembly');if(!dialog.open)$('content').replaceChildren()},{once:true});
   $('cadYaw').value=Math.round(s.aim.yaw);
   cam.reset(145,26)
 }
 return {load,inspect,place,envelope,active:()=>!!meta&&enabled}
})();
