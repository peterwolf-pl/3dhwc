import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {OBJLoader} from 'three/addons/loaders/OBJLoader.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {makeGrid,filled,defaults,normalizeSettings,wireAt} from './core.js';

const $=id=>document.getElementById(id);
const number=id=>Number($(id).value);
const status=t=>{$('status').textContent=t;};
const nextFrame=()=>new Promise(r=>setTimeout(r,0));
const scene=new THREE.Scene();scene.background=new THREE.Color(0x101923);
const camera=new THREE.PerspectiveCamera(42,1,.1,10000);camera.up.set(0,0,1);
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(2,window.devicePixelRatio));
$('canvas').appendChild(renderer.domElement);
const controls=new OrbitControls(camera,renderer.domElement);controls.enableDamping=true;
scene.add(new THREE.HemisphereLight(0xddeeff,0x354352,2.1));
const light=new THREE.DirectionalLight(0xffffff,2.2);light.position.set(300,-400,600);scene.add(light);
const world=new THREE.Group(),rotor=new THREE.Group(),machine=new THREE.Group();scene.add(world);world.add(rotor,machine);
const matStock=new THREE.MeshStandardMaterial({color:0xffffff,roughness:.8,transparent:true,opacity:.32,depthWrite:false});
const matTarget=new THREE.MeshBasicMaterial({color:0x45b2ff,transparent:true,opacity:.34,depthTest:false,depthWrite:false,side:THREE.DoubleSide});
const wire=new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3()]),new THREE.LineBasicMaterial({color:0xff9a52,depthTest:false}));wire.renderOrder=10;machine.add(wire);wire.visible=false;
let selectedSplit=null,raw=null,source=null,stockMesh=null,splitMesh=null,grid=null,target=null,settings=null,results=null,worker=null,playing=false,busy=false,dirty=false,frameTime=0,lastDraw=0,lastT=0,modelName='Krasnal demonstracyjny';
const settingsNow=()=>normalizeSettings(Object.fromEntries(Object.keys(defaults).map(k=>[k,number(k)])));
function resize(){
  const w=$('canvas').clientWidth,h=$('canvas').clientHeight;if(!w||!h)return;
  renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe($('canvas'));resize();
function resetCamera(){
  const d=grid?Math.max(settings.span,grid.size[2]):600;
  camera.position.set(d*1.05,-d*1.35,d*.9);controls.target.set(0,0,(grid?.size[2]||300)*.45);controls.update();
}
function dispose(obj,material=false){if(!obj)return;obj.removeFromParent();obj.geometry?.dispose();if(material)obj.material?.dispose();}
function clearResults(){
  playing=false;results=null;wire.visible=false;selectedSplit=null;$('validateSplit').disabled=true;$('splitReport').textContent='';
  for(const id of ['play','pause','reset','timeline','export'])$(id).disabled=true;
  $('timeline').value=0;$('comparison').textContent='Uruchom obliczenia, aby porównać obie kinematyki.';$('splits').textContent='Brak wyników.';$('passInfo').textContent='Brak ścieżki.';
  dispose(splitMesh,true);splitMesh=null;rotor.rotation.z=0;
}
function demo(){
  const profile=[[0,0],[.28,0],[.32,.025],[.34,.12],[.3,.24],[.24,.36],[.21,.43],[.23,.52],[.26,.59],[.28,.61],[.23,.64],[.18,.74],[.13,.84],[.06,.94],[0,1]].map(p=>new THREE.Vector2(...p));
  const geo=new THREE.LatheGeometry(profile,64),p=geo.attributes.position;
  for(let i=0;i<p.count;i++){
    const x=p.getX(i),y=p.getY(i),z=p.getZ(i),a=Math.atan2(x,z);
    const bump=.10*Math.exp(-(((y-.53)/.065)**2+(a/.48)**2));
    const r=Math.hypot(x,z);
    if(r>1e-6)p.setXYZ(i,x+x/r*bump,y,z+z/r*bump);
  }
  geo.rotateX(Math.PI/2);geo.computeVertexNormals();return geo;
}
function flatten(object){
  object.updateMatrixWorld(true);const values=[],v=new THREE.Vector3();
  object.traverse(o=>{if(!o.isMesh||!o.geometry?.attributes.position)return;const g=o.geometry,p=g.attributes.position;
    for(let i=0;i<(g.index?.count||p.count);i++){v.fromBufferAttribute(p,g.index?g.index.getX(i):i).applyMatrix4(o.matrixWorld);values.push(v.x,v.y,v.z);}
  });
  if(!values.length)throw Error('Brak trójkątów w pliku.');
  const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(values,3));g.computeVertexNormals();return g;
}
async function loadFile(f){
  const ext=f.name.split('.').pop().toLowerCase();
  if(ext==='stl')return new STLLoader().parse(await f.arrayBuffer());
  if(ext==='obj')return flatten(new OBJLoader().parse(await f.text()));
  if(ext==='glb'){const gltf=await new Promise((resolve,reject)=>f.arrayBuffer().then(b=>new GLTFLoader().parse(b,'',resolve,reject),reject));return flatten(gltf.scene);}
  throw Error('Obsługiwane formaty: STL, OBJ, GLB.');
}
function transformed(){
  const g=raw.clone();const up=$('up').value;
  if(up==='y')g.rotateX(Math.PI/2);if(up==='x')g.rotateY(-Math.PI/2);
  g.computeBoundingBox();let b=g.boundingBox,size=b.getSize(new THREE.Vector3());
  if(!Number.isFinite(size.z)||size.z<=0)throw Error('Model ma zerową wysokość.');
  const h=number('height');if(!Number.isFinite(h)||h<=0)throw Error('Wysokość musi być dodatnia.');
  g.scale(h/size.z,h/size.z,h/size.z);g.computeBoundingBox();b=g.boundingBox;const center=b.getCenter(new THREE.Vector3());
  g.translate(-center.x,-center.y,-b.min.z);g.computeBoundingBox();g.computeVertexNormals();return g;
}
function updateMachine(){
  const keep=new Set([wire]);for(const o of [...machine.children])if(!keep.has(o))dispose(o,true);
  const {span,clearance,fixtureRadius,travelZ,travelY}=settings;
  const radius=Math.hypot(grid.size[0],grid.size[1])/2+18;
  function cyl(r,h,z,color){const o=new THREE.Mesh(new THREE.CylinderGeometry(r,r,h,64),new THREE.MeshStandardMaterial({color,roughness:.75}));o.rotation.x=Math.PI/2;o.position.z=z;machine.add(o);return o;}
  cyl(radius,10,-clearance-5,0x394857);
  if(fixtureRadius>0&&clearance>0)cyl(fixtureRadius,clearance,-clearance/2,0x71808d);
  const lines=[];
  for(const x of [-span/2,span/2]){
    for(const y of [-travelY/2,travelY/2])lines.push(x,y,-clearance,x,y,travelZ-clearance);
    lines.push(x,-travelY/2,-clearance,x,travelY/2,-clearance,x,-travelY/2,travelZ-clearance,x,travelY/2,travelZ-clearance);
  }
  const geo=new THREE.BufferGeometry().setAttribute('position',new THREE.Float32BufferAttribute(lines,3));
  machine.add(new THREE.LineSegments(geo,new THREE.LineBasicMaterial({color:0x506273,transparent:true,opacity:.65})));
}
function prepare(){
  clearResults();settings=settingsNow();grid=makeGrid([number('sx'),number('sy'),number('sz')],number('pitch'));
  const geo=transformed(),size=geo.boundingBox.getSize(new THREE.Vector3());
  if(size.x>grid.size[0]+1e-5||size.y>grid.size[1]+1e-5||size.z>grid.size[2]+1e-5){geo.dispose();throw Error('Model nie mieści się w bloku. Zwiększ materiał lub zmniejsz model.');}
  dispose(source);source=new THREE.Mesh(geo,matTarget);source.renderOrder=4;rotor.add(source);
  if(stockMesh){stockMesh.removeFromParent();stockMesh.geometry.dispose();stockMesh.dispose();}
  stockMesh=new THREE.InstancedMesh(new THREE.BoxGeometry(grid.dx*.995,grid.dy*.995,grid.dz*.995),matStock,grid.n);
  stockMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);stockMesh.frustumCulled=false;rotor.add(stockMesh);
  target=null;updateMachine();drawStock(filled(grid.n));dirty=false;
  $('modelInfo').textContent=modelName+' · '+[size.x,size.y,size.z].map(v=>v.toFixed(1)).join(' × ')+' mm · '+grid.n.toLocaleString('pl')+' voxeli';
  resetCamera();status('Podgląd gotowy. Uruchom porównanie.');
}
const dummy=new THREE.Object3D(),white=new THREE.Color(0xe4e9ec),orange=new THREE.Color(0xff9a52),blue=new THREE.Color(0x5caef1);
function drawStock(stock){
  if(!stockMesh)return;
  const {nx,ny,nz,n,x,y,z}=grid,slab=nx*ny;let q=0;
  const error=$('errors').checked;
  for(let i=0;i<n;i++)if(stock[i]){
    const ix=i%nx,iy=Math.floor(i/nx)%ny,iz=Math.floor(i/slab);
    if(ix&&ix+1<nx&&iy&&iy+1<ny&&iz&&iz+1<nz&&stock[i-1]&&stock[i+1]&&stock[i-nx]&&stock[i+nx]&&stock[i-slab]&&stock[i+slab])continue;
    dummy.position.set(x[i],y[i],z[i]);dummy.updateMatrix();stockMesh.setMatrixAt(q,dummy.matrix);
    stockMesh.setColorAt(q,error&&target?(target[i]?blue:orange):white);q++;
  }
  stockMesh.count=q;stockMesh.instanceMatrix.needsUpdate=true;if(stockMesh.instanceColor)stockMesh.instanceColor.needsUpdate=true;
  matStock.transparent=$('transparent').checked;matStock.opacity=matStock.transparent ? .30 : 1;matStock.depthWrite=!matStock.transparent;matStock.needsUpdate=true;
  if(source)source.visible=$('ghost').checked;
}
async function voxelize(){
  // Conservative triangle-box surface raster plus X scanline parity fill.
  // Does not silently repair open/non-manifold or self-intersecting geometry.
  const g=grid,geo=source.geometry,p=geo.attributes.position,idx=geo.index;
  const t=new Uint8Array(g.n),rows=Array.from({length:g.ny*g.nz},()=>[]);
  const tri=new THREE.Triangle(),box=new THREE.Box3(),min=new THREE.Vector3(),max=new THREE.Vector3();
  const triangles=(idx?.count||p.count)/3,slab=g.nx*g.ny;
  const origins=[-g.size[0]/2,-g.size[1]/2,0],steps=[g.dx,g.dy,g.dz],dims=[g.nx,g.ny,g.nz];
  const clamp=(v,n)=>Math.max(0,Math.min(n-1,v));
  const ixFor=(v,a)=>Math.floor((v-origins[a])/steps[a]);
  for(let f=0;f<triangles;f++){
    if(f%200===0){if(!busy)throw Error('Anulowano.');$('progress').value=.18*f/triangles;status('Voxelizacja: '+Math.round(100*f/triangles)+'%');await nextFrame();}
    for(let j=0;j<3;j++)tri[['a','b','c'][j]].fromBufferAttribute(p,idx?idx.getX(f*3+j):f*3+j);
    min.copy(tri.a).min(tri.b).min(tri.c);max.copy(tri.a).max(tri.b).max(tri.c);
    const mins=min.toArray().map((v,a)=>clamp(ixFor(v-1e-6,a),dims[a])),maxs=max.toArray().map((v,a)=>clamp(ixFor(v+1e-6,a),dims[a]));
    for(let iz=mins[2];iz<=maxs[2];iz++)for(let iy=mins[1];iy<=maxs[1];iy++)for(let ix=mins[0];ix<=maxs[0];ix++){
      const i=iz*slab+iy*g.nx+ix;if(t[i])continue;
      box.min.set(origins[0]+ix*g.dx,origins[1]+iy*g.dy,iz*g.dz);
      box.max.copy(box.min).addScalar(0);box.max.x+=g.dx;box.max.y+=g.dy;box.max.z+=g.dz;
      if(box.intersectsTriangle(tri))t[i]=1;
    }
    const a=tri.a,b=tri.b,c=tri.c,dy1=b.y-a.y,dz1=b.z-a.z,dy2=c.y-a.y,dz2=c.z-a.z,det=dy1*dz2-dy2*dz1;
    if(Math.abs(det)<1e-12)continue;
    for(let iz=mins[2];iz<=maxs[2];iz++)for(let iy=mins[1];iy<=maxs[1];iy++){
      const y=origins[1]+(iy+.5)*g.dy+1e-6,z=(iz+.5)*g.dz+2e-6;
      const u=((y-a.y)*dz2-(z-a.z)*dy2)/det,v=(dy1*(z-a.z)-dz1*(y-a.y))/det;
      if(u>=0&&v>=0&&u+v<=1)rows[iz*g.ny+iy].push(a.x+u*(b.x-a.x)+v*(c.x-a.x));
    }
  }
  let odd=0;
  for(let j=0;j<rows.length;j++){
    const sorted=rows[j].sort((a,b)=>a-b),unique=[];
    for(const x of sorted)if(!unique.length||Math.abs(x-unique[unique.length-1])>1e-5)unique.push(x);
    if(unique.length%2){odd++;continue;}
    const base=j*g.nx;
    for(let i=0;i<unique.length;i+=2)for(let ix=0;ix<g.nx;ix++)if(g.x[base+ix]>=unique[i]&&g.x[base+ix]<=unique[i+1])t[base+ix]=1;
  }
  if(odd)throw Error('Niespójne przekroje siatki ('+odd+'). Napraw STL do zamkniętej, nieprzecinającej się bryły.');
  return t;
}
function setBusy(on){busy=on;$('mode').disabled=on;$('validateSplit').disabled=on||!selectedSplit;for(const id of ['solve','preview','file','demo'])$(id).disabled=on;$('cancel').disabled=!on;for(const e of document.querySelectorAll('.fields input,.fields select'))e.disabled=on;}
async function solve(){
  try{
    prepare();setBusy(true);$('progress').value=0;
    target=await voxelize();if(!busy)return;
    worker=new Worker(new URL('./planner.worker.js',import.meta.url),{type:'module'});
    worker.onmessage=({data})=>{
      if(data.type==='progress'){$('progress').value=.18+.82*data.value;status('Optymalizacja '+data.mode+' · '+Math.round(data.value*100)+'%');}
      if(data.type==='error'){status(data.message);finish();}
      if(data.type==='result'){results=data.results;$('progress').value=1;status('Obliczono obie konfiguracje.');finish();showResults();selectMode();}
    };
    worker.onerror=e=>{status(e.message||'Błąd workera');finish();};
    worker.postMessage({grid,target,settings,modes:['sync','independent']});
  }catch(e){status(e.message);finish();}
}
function finish(){worker?.terminate();worker=null;setBusy(false);}
function showResults(){
  const a=results.sync,b=results.independent,fmt=(n,d=0)=>n.toLocaleString('pl',{maximumFractionDigits:d});
  const rows=[
    ['Naddatek [cm³]',fmt(a.metrics.excessCm3,1),fmt(b.metrics.excessCm3,1)],
    ['Naddatek względem modelu',fmt(a.metrics.excessPercent,1)+'%',fmt(b.metrics.excessPercent,1)+'%'],
    ['Zachowane voxele celu',fmt(a.metrics.retentionPercent,2)+'%',fmt(b.metrics.retentionPercent,2)+'%'],
    ['Usunięty materiał',fmt(a.metrics.removedPercent,1)+'%',fmt(b.metrics.removedPercent,1)+'%'],
    ['Przejścia',a.passes.length,b.passes.length],
    ['Szac. czas ruchów [min]',fmt(a.seconds/60,1),fmt(b.seconds/60,1)],
    ['Poluzowanie celu',a.loose?'WYMAGA PODPORY':'Nie wykryto',b.loose?'WYMAGA PODPORY':'Nie wykryto']
  ];
  const delta=a.metrics.excessCm3-b.metrics.excessCm3;
  const verdict=a.loose||b.loose?'Co najmniej jeden plan wymaga dodatkowego mocowania. Nie porównuj go jako gotowego procesu.':Math.abs(delta)<grid.volume/1000?'Podobny wynik w tym przeszukaniu.':delta>0?'Niezależne końce pozostawiają mniej naddatku o '+fmt(delta,1)+' cm³.':'Sprzężone końce dały lepszy wynik w tym ograniczonym przeszukaniu.';
  $('comparison').innerHTML='<table><thead><tr><th>Metryka</th><th>A · sprzężone</th><th>B · niezależne</th></tr></thead><tbody>'+rows.map(r=>'<tr>'+r.map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('')+'</tbody></table><p class="good">'+verdict+'</p><p class="muted">Wynik zależy od pitch, marginesu i liczby kandydatów. Czas nie obejmuje rozgrzewania, ręcznego usuwania odpadów ani dodatkowego mocowania.</p>';
}
function active(){return results?.[$('mode').value];}
function selectMode(){
  playing=false;selectedSplit=null;$('validateSplit').disabled=true;$('splitReport').textContent='';const r=active();if(!r)return;
  for(const id of ['play','pause','reset','timeline'])$(id).disabled=!r.passes.length;
  $('export').disabled=false;$('timeline').value=0;lastT=0;dispose(splitMesh,true);splitMesh=null;
  $('splits').replaceChildren();
  if(!r.splits.length)$('splits').textContent='Brak sensownych płaszczyzn według bieżącej heurystyki.';
  for(const [i,s] of r.splits.entries()){
    const btn=document.createElement('button');btn.textContent=(i+1)+'. '+['X','Y','Z'][s.axis]+' = '+s.pos.toFixed(1)+' mm · szew ~'+(s.seamArea/100).toFixed(1)+' cm²';
    btn.onclick=()=>showSplit(s);$('splits').appendChild(btn);
  }
  updateFrame();
}
function showSplit(s){
  selectedSplit=s;$('validateSplit').disabled=busy;$('splitReport').textContent='';
  dispose(splitMesh,true);
  const dims=grid.size.filter((_,i)=>i!==s.axis),geo=new THREE.PlaneGeometry(...dims);
  splitMesh=new THREE.Mesh(geo,new THREE.MeshBasicMaterial({color:0xffb55b,side:THREE.DoubleSide,transparent:true,opacity:.45,depthTest:false,depthWrite:false}));
  if(s.axis===0){splitMesh.rotation.y=Math.PI/2;splitMesh.scale.set(dims[1]/dims[0],dims[0]/dims[1],1);}
  if(s.axis===1)splitMesh.rotation.x=Math.PI/2;
  if(s.axis===0)splitMesh.position.set(s.pos,0,grid.size[2]/2);
  if(s.axis===1)splitMesh.position.set(0,s.pos,grid.size[2]/2);
  if(s.axis===2)splitMesh.position.z=s.pos;
  splitMesh.renderOrder=5;rotor.add(splitMesh);
  playing=false;$('timeline').value=1;updateFrame();
  $('passInfo').textContent='Proponowany szew: '+['X','Y','Z'][s.axis]+' = '+s.pos.toFixed(1)+' mm. Naddatek w pobliżu: '+s.nearExcessCm3.toFixed(1)+' cm³. Części wymagają osobnego planu.';
}
function updateFrame(){
  if(!grid)return;const r=active();if(!r?.passes.length){drawStock(r?.stock||filled(grid.n));wire.visible=false;return;}
  const t=Number($('timeline').value),n=r.passes.length,u=Math.min(n-.000001,t*n),index=Math.floor(u),fraction=t>=1?1:u-index,pass=r.passes[index],p=pass.p,stock=filled(grid.n);
  for(let j=0;j<index;j++){for(const i of r.passes[j].cut)stock[i]=0;for(const i of r.passes[j].offcuts)stock[i]=0;}
  const cutting=fraction<.8,h=cutting?p.hi-(p.hi-p.lo)*fraction/.8:p.lo+(p.hi-p.lo)*(fraction-.8)/.2;
  for(let j=0;j<pass.cut.length;j++)if(!cutting||pass.cutH[j]>=h)stock[pass.cut[j]]=0;
  if(!cutting)for(const i of pass.offcuts)stock[i]=0;
  rotor.rotation.z=p.angle;const points=wireAt(p,h,settings.span),pos=wire.geometry.attributes.position;
  points.forEach((v,i)=>pos.setXYZ(i,...v));pos.needsUpdate=true;wire.geometry.computeBoundingSphere();wire.visible=true;
  drawStock(stock);
  $('passInfo').textContent='Przejście '+(index+1)+'/'+n+' | Stół '+(p.angle*180/Math.PI).toFixed(0)+'° | '+(cutting?'Cięcie':'Usunięcie odpadów / odwrót')+' | YL/ZL '+points[0].slice(1).map(v=>v.toFixed(1)).join(' / ')+' | YR/ZR '+points[1].slice(1).map(v=>v.toFixed(1)).join(' / ');
}
function exportPlan(){
  const r=active();if(!r)return;
  const data={warning:'SIMULATION ONLY. Not executable CNC code. Indexed table and manual offcut handling; calibration required.',units:'mm',mode:r.mode,stock:grid.size,pitch:grid.pitch,settings,metrics:r.metrics,estimatedMotionSeconds:r.seconds,requiresSupport:r.loose,
    passes:r.passes.map(({p,length,looseTargetComponents})=>({tableDegrees:p.angle*180/Math.PI,travelLength:length,looseTargetComponents,points:Array.from(p.b,(_,j)=>{const [l,r]=wireAt(p,p.hi-j*p.step,settings.span);return {YL:l[1],ZL:l[2]+settings.clearance,YR:r[1],ZR:r[2]+settings.clearance};})})),splitSuggestions:r.splits};
  const url=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'})),a=document.createElement('a');a.href=url;a.download='3dhwc-'+r.mode+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);
}
function invalidate(){if(busy)return;dirty=true;clearResults();status('Zmieniono parametry. Aktualizuj podgląd lub przelicz.');}
$('file').onchange=async e=>{const f=e.target.files[0];if(!f)return;try{const geo=await loadFile(f);raw?.dispose();raw=geo;modelName=f.name;prepare();}catch(e){status(e.message);}};
$('demo').onclick=()=>{raw?.dispose();raw=demo();modelName='Krasnal demonstracyjny';$('up').value='z';try{prepare();}catch(e){status(e.message);}};
$('preview').onclick=()=>{try{prepare();}catch(e){status(e.message);}};
$('solve').onclick=solve;
$('cancel').onclick=()=>{finish();status('Anulowano.');$('progress').value=0;};
$('camera').onclick=resetCamera;$('mode').onchange=selectMode;
$('play').onclick=()=>{if(Number($('timeline').value)>=1)$('timeline').value=0;playing=true;frameTime=performance.now();};
$('pause').onclick=()=>{playing=false;};$('reset').onclick=()=>{playing=false;$('timeline').value=0;updateFrame();};
$('timeline').oninput=()=>{playing=false;updateFrame();};
for(const id of ['ghost','transparent','errors'])$(id).onchange=updateFrame;
$('export').onclick=exportPlan;
$('validateSplit').onclick=()=>{
  if(!selectedSplit||busy||!active())return;
  playing=false;setBusy(true);$('progress').value=0;
  $('splitReport').textContent='Obliczanie osobnych zamocowań i ścieżek obu części...';
  worker=new Worker(new URL('./planner.worker.js',import.meta.url),{type:'module'});
  worker.onmessage=({data})=>{
    if(data.type==='progress'){$('progress').value=data.value;status('Obliczanie podziału: '+Math.round(data.value*100)+'%');}
    if(data.type==='error'){status(data.message);finish();}
    if(data.type==='splitResult'){
      const r=data.result,lines=r.parts.map((p,i)=>'Część '+(i+1)+': '+p.size.map(v=>v.toFixed(1)).join(' × ')+' mm; '+(p.error||p.metrics.excessCm3.toFixed(1)+' cm³ naddatku, '+p.passes+' przejść'+(p.loose?' (wymaga podpory)':'')));
      if(r.excessCm3!==null)lines.push('Łączny naddatek: '+r.excessCm3.toFixed(1)+' cm³; bez podziału: '+active().metrics.excessCm3.toFixed(1)+' cm³.');
      lines.push(r.feasible?'Obie części zachowane w modelu geometrycznym. Sprawdź mocowanie i montaż.':'Nie potwierdzono wykonalności obu części.');
      $('splitReport').textContent=lines.join(' | ');status('Zakończono obliczenia podziału.');finish();
    }
  };
  worker.onerror=e=>{status(e.message||'Błąd workera');finish();};
  worker.postMessage({grid,target,settings,split:selectedSplit,mode:$('mode').value});
};
for(const el of document.querySelectorAll('.fields input,.fields select'))el.addEventListener('change',invalidate);
function animate(now){
  requestAnimationFrame(animate);controls.update();
  if(playing&&active()?.passes.length){
    const dt=Math.min(.1,(now-frameTime)/1000);frameTime=now;lastT=Math.min(1,Number($('timeline').value)+dt*number('speed')/(active().passes.length*5));
    $('timeline').value=lastT;if(now-lastDraw>65||lastT>=1){updateFrame();lastDraw=now;}if(lastT>=1)playing=false;
  }
  renderer.render(scene,camera);
}
raw=demo();try{prepare();}catch(e){status(e.message);}requestAnimationFrame(animate);
