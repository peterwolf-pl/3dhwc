import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {OBJLoader} from 'three/addons/loaders/OBJLoader.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {passFrames,interpolate} from './refinement.js';
import {makeMeshParts} from './mesh-parts.js';
import {motionPlan,machineTemplate,planFingerprint,generateGcode} from './gcode.js';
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
let playback=null,selectedSplit=null,raw=null,source=null,stockMesh=null,splitMesh=null,grid=null,target=null,settings=null,results=null,worker=null,playing=false,busy=false,dirty=false,frameTime=0,lastDraw=0,lastT=0,modelName='Krasnal demonstracyjny';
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
  playing=false;results=null;playback=null;wire.visible=false;$('continueCut').disabled=true;selectedSplit=null;$('validateSplit').disabled=true;$('autoSplit').disabled=true;$('exportParts').disabled=true;invalidateApproval();$('splitReport').textContent='';
  for(const id of ['play','pause','reset','timeline','export','dryRun','production'])$(id).disabled=true;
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
function setBusy(on){busy=on;$('continueCut').disabled=on||!results||!settings?.pocketPasses||!Object.values(results).some(r=>r.metrics.excess>0);$('mode').disabled=on;$('validateSplit').disabled=on||!selectedSplit;for(const id of ['solve','preview','file','demo','detailPreset'])$(id).disabled=on;$('cancel').disabled=!on;for(const e of document.querySelectorAll('#controls .fields input,#controls .fields select'))e.disabled=on;$('autoSplit').disabled=on||!active()?.splits.length;$('exportParts').disabled=on||!selectedSplit;$('dryRun').disabled=on||!active()?.passes.length;refreshApproval();}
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
function pocketStop(r){return ({empty:'Brak naddatku w siatce',budget:'Limit przejść - można kontynuować',limits:'Ograniczenia maszyny','no-accepted-candidate':'Nie znaleziono kolejnej ścieżki'})[r.pockets?.stop]||'Nie uruchomiono';}
function showResults(){
  const a=results.sync,b=results.independent,fmt=(n,d=0)=>n.toLocaleString('pl',{maximumFractionDigits:d});
  const totalTime=r=>{try{return fmt(motionPlan(r,settings,grid.size).blocks.reduce((n,b)=>n+(b.seconds||0),0)/60,1);}catch{return 'Brak bezpiecznej trajektorii';}};
  const rows=[
    ['Naddatek [cm³]',fmt(a.metrics.excessCm3,1),fmt(b.metrics.excessCm3,1)],
    ['Naddatek względem modelu',fmt(a.metrics.excessPercent,1)+'%',fmt(b.metrics.excessPercent,1)+'%'],
    ['Zachowane voxele celu',fmt(a.metrics.retentionPercent,2)+'%',fmt(b.metrics.retentionPercent,2)+'%'],
    ['Usunięty materiał',fmt(a.metrics.removedPercent,1)+'%',fmt(b.metrics.removedPercent,1)+'%'],
    ['Przejścia',a.passes.length,b.passes.length],
    ['Lokalne cięcia naddatku',a.pockets?.passes||0,b.pockets?.passes||0],
    ['Naddatek usunięty lokalnie [cm³]',fmt(a.pockets?.gainCm3||0,1),fmt(b.pockets?.gainCm3||0,1)],
    ['Sprawdzone kierunki lokalne',a.pockets?.scanned||0,b.pockets?.scanned||0],
    ['Koniec wyszukiwania lokalnego',pocketStop(a),pocketStop(b)],
    ['Przejścia z ciągłym obrotem',a.refinement?.continuous||0,b.refinement?.continuous||0],
    ['Cięcia w dostępnych wnękach',a.refinement?.channels||0,b.refinement?.channels||0],
    ['Dodatkowo usunięty naddatek [cm³]',fmt(a.refinement?.gainCm3||0,1),fmt(b.refinement?.gainCm3||0,1)],
    ['Szac. czas ruchów [min]',totalTime(a),totalTime(b)],
    ['Poluzowanie celu',a.loose?'WYMAGA PODPORY':'Nie wykryto',b.loose?'WYMAGA PODPORY':'Nie wykryto']
  ];
  const delta=a.metrics.excessCm3-b.metrics.excessCm3;
  const verdict=a.loose||b.loose?'Co najmniej jeden plan wymaga dodatkowego mocowania. Nie porównuj go jako gotowego procesu.':Math.abs(delta)<grid.volume/1000?'Podobny wynik w tym przeszukaniu.':delta>0?'Niezależne końce pozostawiają mniej naddatku o '+fmt(delta,1)+' cm³.':'Sprzężone końce dały lepszy wynik w tym ograniczonym przeszukaniu.';
  $('comparison').innerHTML='<table><thead><tr><th>Metryka</th><th>A · sprzężone</th><th>B · niezależne</th></tr></thead><tbody>'+rows.map(r=>'<tr>'+r.map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('')+'</tbody></table><p class="good">'+verdict+'</p><p class="muted">Wynik zależy od pitch, marginesu i liczby kandydatów. Czas nie obejmuje rozgrzewania, ręcznego usuwania odpadów ani dodatkowego mocowania.</p>';
}
function active(){return results?.[$('mode').value];}
function selectMode(){
  playing=false;playback=null;selectedSplit=null;invalidateApproval();$('validateSplit').disabled=true;$('exportParts').disabled=true;$('splitReport').textContent='';const r=active();if(!r)return;
  for(const id of ['play','pause','reset','timeline'])$(id).disabled=!r.passes.length;
  $('export').disabled=false;$('dryRun').disabled=!r.passes.length;$('autoSplit').disabled=!r.splits.length;$('timeline').value=0;lastT=0;dispose(splitMesh,true);splitMesh=null;
  $('splits').replaceChildren();
  if(!r.splits.length)$('splits').textContent='Brak sensownych płaszczyzn według bieżącej heurystyki.';
  for(const [i,s] of r.splits.entries()){
    const btn=document.createElement('button');btn.textContent=(i+1)+'. '+['X','Y','Z'][s.axis]+' = '+s.pos.toFixed(1)+' mm · szew ~'+(s.seamArea/100).toFixed(1)+' cm²';
    btn.onclick=()=>showSplit(s);$('splits').appendChild(btn);
  }
  try{playback=buildPlayback(motionPlan(r,settings,grid.size));}catch(e){$('passInfo').textContent=e.message;for(const id of ['play','pause','reset','timeline','export','dryRun'])$(id).disabled=true;}
  updateFrame();
}
function showSplit(s){
  if(busy)return;
  selectedSplit=s;$('validateSplit').disabled=busy;$('exportParts').disabled=busy;$('splitReport').textContent='';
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
function buildPlayback(motion){
  let total=0,previous=null,progress=0,passIndex=-1;const segments=[];
  for(const b of motion.blocks){
    if(passIndex!==b.passIndex){progress=0;passIndex=b.passIndex;}
    if(!previous&&b.q){previous=b.q;continue;}
    const duration=b.kind==='pause'?2:b.seconds||.05;
    segments.push({...b,start:total,end:total+duration,q0:previous,q1:b.q||previous,progress0:progress});
    total+=duration;previous=b.q||previous;progress=b.cutProgress;
  }
  return {segments,total};
}
function updateFrame(renderStock=true){
  if(!grid)return;const r=active();if(!r?.passes.length||!playback?.segments.length){drawStock(r?.stock||filled(grid.n));wire.visible=false;return;}
  const t=Number($('timeline').value),at=t*playback.total,segs=playback.segments;
  let lo=0,hi=segs.length-1;
  while(lo<hi){const mid=(lo+hi)>>1;if(segs[mid].end<at)lo=mid+1;else hi=mid;}
  const seg=segs[lo],fraction=Math.max(0,Math.min(1,(at-seg.start)/(seg.end-seg.start))),index=seg.passIndex,pass=r.passes[index],p=pass.p,stock=renderStock?filled(grid.n):null;
  const tCut=seg.progress0+(seg.cutProgress-seg.progress0)*fraction,q=interpolate(seg.q0,seg.q1,fraction);
  if(renderStock){
  for(let j=0;j<index;j++){for(const i of r.passes[j].cut)stock[i]=0;for(const i of r.passes[j].offcuts)stock[i]=0;}
  if(pass.cutAt){
    for(let j=0;j<pass.cut.length;j++)if(pass.cutAt[j]<=tCut+1e-8)stock[pass.cut[j]]=0;
  }else if(tCut>0){
    const h=p.hi-(p.hi-p.lo)*tCut;
    for(let j=0;j<pass.cut.length;j++)if(pass.cutH[j]>=h-1e-6)stock[pass.cut[j]]=0;
  }
  if(seg.action==='clear'&&fraction>=.5||t>=1)for(const i of pass.offcuts)stock[i]=0;
  drawStock(stock);}
  rotor.rotation.z=q[4]*Math.PI/180;
  const points=[[-settings.span/2,q[0],q[1]],[settings.span/2,q[2],q[3]]],pos=wire.geometry.attributes.position;
  points.forEach((v,i)=>pos.setXYZ(i,...v));pos.needsUpdate=true;wire.geometry.computeBoundingSphere();wire.visible=true;
  const type=pass.kind==='continuous'?'Ciągły obrót i interpolacja osi':pass.kind==='channel'?'Dostępna wnęka':pass.kind==='pocket'?'Lokalne cięcie naddatku':'Cięcie indeksowane';
  const action={cut:'Cięcie',retrace:'Odwrót po ścieżce',park:'Pozycja bezpieczna',index:'Obrót / ustawienie osi',approach:'Dojazd',pause:seg.action==='clear'?'Ręczne usunięcie odpadów':'Kontrola mocowania'}[seg.kind]||seg.kind;
  $('passInfo').textContent='Przejście '+(index+1)+'/'+r.passes.length+' | '+type+' | '+action+' | Stół '+q[4].toFixed(1)+'° | YL/ZL '+q.slice(0,2).map(v=>v.toFixed(1)).join(' / ')+' | YR/ZR '+q.slice(2,4).map(v=>v.toFixed(1)).join(' / ');
}

function download(name,data,type='application/octet-stream'){
  const url=URL.createObjectURL(new Blob([data],{type})),a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);
}
function exportPlan(){
  const r=active();if(!r)return;
  try{
    const motion=motionPlan(r,settings,grid.size);
    const data={warning:'GEOMETRIC SIMULATION ONLY. Verify on real hardware before producing G-code.',...motion,metrics:r.metrics,estimatedMotionSeconds:motion.blocks.reduce((n,b)=>n+(b.seconds||0),0),splitSuggestions:r.splits,refinement:r.refinement};
    download('3dhwc-'+r.mode+'.json',JSON.stringify(data,null,2),'application/json');
  }catch(e){$('gcodeStatus').textContent=e.message;}
}
function invalidateApproval(){
  $('fingerprint').value='';$('approval').value='';$('physicalCheck').checked=false;
  $('production').disabled=true;$('gcodeStatus').textContent='';
}
function refreshApproval(){
  $('production').disabled=busy||!active()?.passes.length||!$('physicalCheck').checked||!$('fingerprint').value||$('approval').value.trim()!==$('fingerprint').value;
}
function currentProgram(){
  if(!active()||!grid)throw Error('Najpierw oblicz plan.');
  return {motion:motionPlan(active(),settings,grid.size),profile:JSON.parse($('machineProfile').value)};
}
$('profileTemplate').onclick=()=>{
  $('machineProfile').value=JSON.stringify(machineTemplate($('mode').value),null,2);invalidateApproval();
};
$('machineProfile').oninput=invalidateApproval;$('approval').oninput=refreshApproval;$('physicalCheck').onchange=refreshApproval;
$('dryRun').onclick=async()=>{
  try{
    const {motion,profile}=currentProgram(),id=await planFingerprint(motion,profile);
    invalidateApproval();$('fingerprint').value=id;
    download('3dhwc-dry-run-'+id.slice(0,12)+'.nc',generateGcode(motion,profile,{dryRun:true,fingerprint:id}),'text/plain');
    $('gcodeStatus').textContent='Próba na zimno: fizycznie odłącz grzanie, zweryfikuj pozycję początkową, limity, kolizje i każdy ruch na rzeczywistej maszynie. Zapisz identyfikator w protokole.';
  }catch(e){invalidateApproval();$('gcodeStatus').textContent=e.message;}
};
$('production').onclick=async()=>{
  try{
    const {motion,profile}=currentProgram(),id=await planFingerprint(motion,profile);
    if(!$('physicalCheck').checked||id!==$('fingerprint').value||id!==$('approval').value.trim())throw Error('Brak potwierdzenia aktualnej trajektorii i profilu.');
    download('3dhwc-approved-'+id.slice(0,12)+'.nc',generateGcode(motion,profile,{dryRun:false,approval:$('approval').value,fingerprint:id}),'text/plain');
    $('gcodeStatus').textContent='Eksport z potwierdzeniem operatora. Brak automatycznej komunikacji ze sterownikiem i niezależnej certyfikacji bezpieczeństwa.';
  }catch(e){invalidateApproval();$('gcodeStatus').textContent=e.message;}
};
// Store-only ZIP with CRC32; one archive avoids multiple browser downloads.
function zipFiles(files){
  const encoder=new TextEncoder(),chunks=[],central=[];let offset=0,centralSize=0;
  function crc32(a){let crc=-1;for(const byte of a){crc^=byte;for(let i=0;i<8;i++)crc=(crc>>>1)^((crc&1)?0xedb88320:0);}return (crc^-1)>>>0;}
  for(const file of files){
    const name=encoder.encode(file.name),data=file.buffer instanceof ArrayBuffer?new Uint8Array(file.buffer):file.buffer,crc=crc32(data);
    const head=new Uint8Array(30+name.length),h=new DataView(head.buffer);
    h.setUint32(0,0x04034b50,true);h.setUint16(4,20,true);h.setUint32(14,crc,true);h.setUint32(18,data.length,true);h.setUint32(22,data.length,true);h.setUint16(26,name.length,true);head.set(name,30);
    const dir=new Uint8Array(46+name.length),d=new DataView(dir.buffer);
    d.setUint32(0,0x02014b50,true);d.setUint16(4,20,true);d.setUint16(6,20,true);d.setUint32(16,crc,true);d.setUint32(20,data.length,true);d.setUint32(24,data.length,true);d.setUint16(28,name.length,true);d.setUint32(42,offset,true);dir.set(name,46);
    chunks.push(head,data);central.push(dir);offset+=head.length+data.length;centralSize+=dir.length;
  }
  const end=new Uint8Array(22),e=new DataView(end.buffer);
  e.setUint32(0,0x06054b50,true);e.setUint16(8,files.length,true);e.setUint16(10,files.length,true);e.setUint32(12,centralSize,true);e.setUint32(16,offset,true);
  return new Blob([...chunks,...central,end],{type:'application/zip'});
}
$('autoSplit').onclick=()=>{
  if(!active()?.splits.length||busy)return;
  playing=false;setBusy(true);$('progress').value=0;
  $('splitReport').textContent='Porównywanie trzech najlepszych płaszczyzn w ograniczonym budżecie...';
  worker=new Worker(new URL('./planner.worker.js',import.meta.url),{type:'module'});
  worker.onmessage=({data})=>{
    if(data.type==='progress'){$('progress').value=data.value;status('Automatyczny podział: '+Math.round(data.value*100)+'%');}
    if(data.type==='error'){status(data.message);finish();}
    if(data.type==='autoSplitResult'){
      finish();status('Zakończono przesiew płaszczyzn.');
      if(!data.best){$('splitReport').textContent='Żaden z trzech kandydatów nie przeszedł kontroli geometrycznej. Wybierz inny szew lub popraw mocowanie.';return;}
      showSplit(data.best.split);
      $('splitReport').textContent='Wybrano najlepszy z '+data.evaluated.length+' sprawdzonych szwów: '+data.best.result.excessCm3.toFixed(1)+' cm³ naddatku obu części (przesiew). Uruchom pełne przeliczenie przed eksportem.';
    }
  };
  worker.onerror=e=>{status(e.message||'Błąd workera');finish();};
  worker.postMessage({grid,target,settings,autoSplits:active().splits,mode:$('mode').value});
};
$('exportParts').onclick=async()=>{
  if(!selectedSplit||!source||!target||busy)return;
  const split=selectedSplit,geometry=source.geometry.clone();
  const options={mode:$('joinMode').value,count:number('joinCount'),diameter:number('joinDiameter'),depth:number('joinDepth'),clearance:number('joinClearance'),wall:number('joinWall')};
  setBusy(true);$('cancel').disabled=true;$('partsStatus').textContent='Podział siatki i sprawdzanie objętości połączeń...';
  try{
    const {files,manifest}=await makeMeshParts(geometry,grid,target,split,options);
    files.push({name:'assembly.json',buffer:new TextEncoder().encode(JSON.stringify(manifest,null,2))});
    download('3dhwc-parts.zip',zipFiles(files),'application/zip');
    $('partsStatus').textContent='Eksport: '+files.length+' plików; połączenia '+manifest.producedJoints+'/'+manifest.requestedJoints+'. Gniazda lub trzpienie mogą wymagać dodatkowej obróbki.';
  }catch(e){$('partsStatus').textContent='Nie można wykonać podziału CSG: '+e.message;}
  finally{geometry.dispose();finish();}
};
function invalidate(){if(busy)return;dirty=true;clearResults();status('Zmieniono parametry. Aktualizuj podgląd lub przelicz.');}
$('file').onchange=async e=>{const f=e.target.files[0];if(!f)return;try{const geo=await loadFile(f);raw?.dispose();raw=geo;modelName=f.name;prepare();}catch(e){status(e.message);}};
$('demo').onclick=()=>{raw?.dispose();raw=demo();modelName='Krasnal demonstracyjny';$('up').value='z';try{prepare();}catch(e){status(e.message);}};
$('preview').onclick=()=>{try{prepare();}catch(e){status(e.message);}};
$('detailPreset').onclick=()=>{
  const sizes=['sx','sy','sz'].map(number);
  if(sizes.some(v=>!Number.isFinite(v)||v<=0)){status('Ustaw prawidłowe wymiary bloku.');return;}
  let pitch=4;
  while(sizes.reduce((n,v)=>n*Math.ceil(v/pitch),1)>650000)pitch+=.5;
  $('pitch').value=pitch;$('angleStep').value=10;$('maxPasses').value=48;
  $('refinementPasses').value=12;$('pocketPasses').value=24;$('continuousSweep').value=35;
  invalidate();status('Tryb dokładny: voxel '+pitch+' mm, 48 przejść bazowych + 12 dodatkowych + 24 lokalne. Uruchom porównanie.');
};
$('solve').onclick=solve;
$('continueCut').onclick=()=>{
  if(!results||busy||!settings.pocketPasses)return;
  playing=false;invalidateApproval();setBusy(true);$('progress').value=0;
  status('Poszukiwanie lokalnych cięć w aktualnym naddatku...');
  const previous=results;
  worker=new Worker(new URL('./planner.worker.js',import.meta.url),{type:'module'});
  worker.onmessage=({data})=>{
    if(data.type==='progress'){$('progress').value=data.value;status(data.mode);}
    if(data.type==='error'){status(data.message);finish();}
    if(data.type==='result'){
      results=data.results;
      const removed=(previous.sync.metrics.excess-results.sync.metrics.excess)*grid.volume/1000;
      const removedB=(previous.independent.metrics.excess-results.independent.metrics.excess)*grid.volume/1000;
      $('progress').value=1;finish();showResults();selectMode();$('timeline').value=1;updateFrame();
      status('Dodatkowo usunięto A: '+removed.toFixed(1)+' cm³, B: '+removedB.toFixed(1)+' cm³. '+pocketStop(active())+'.');
    }
  };
  worker.onerror=e=>{status(e.message||'Błąd workera');finish();};
  worker.postMessage({grid,target,settings,continueResults:previous});
};
$('cancel').onclick=()=>{finish();status('Anulowano.');$('progress').value=0;};
$('camera').onclick=resetCamera;$('mode').onchange=selectMode;
$('play').onclick=()=>{if(Number($('timeline').value)>=1)$('timeline').value=0;playing=true;frameTime=performance.now();};
$('pause').onclick=()=>{playing=false;};$('reset').onclick=()=>{playing=false;$('timeline').value=0;updateFrame();};
$('timeline').oninput=()=>{playing=false;updateFrame();};
for(const id of ['ghost','transparent','errors'])$(id).onchange=()=>updateFrame();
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
for(const el of document.querySelectorAll('#controls .fields input,#controls .fields select'))el.addEventListener('change',invalidate);
function animate(now){
  requestAnimationFrame(animate);controls.update();
  if(playing&&playback?.total){
    const dt=Math.min(.1,(now-frameTime)/1000);frameTime=now;lastT=Math.min(1,Number($('timeline').value)+dt*number('speed')/playback.total);
    $('timeline').value=lastT;const refresh=now-lastDraw>65||lastT>=1;updateFrame(refresh);if(refresh)lastDraw=now;if(lastT>=1)playing=false;
  }
  renderer.render(scene,camera);
}
raw=demo();try{prepare();}catch(e){status(e.message);}requestAnimationFrame(animate);
