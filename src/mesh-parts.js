// Exact (mesh-level, not voxel) CSG of the scaled source model.
// Manifold rejects non-watertight or inconsistently oriented meshes.
let kernelPromise;
async function kernel(){
  if(!kernelPromise)kernelPromise=(typeof window==='undefined'?import('manifold-3d'):import('https://cdn.jsdelivr.net/npm/manifold-3d@3.1.1/manifold.js')).then(async ({default:Module})=>{
    const wasm=await Module();wasm.setup();return wasm;
  }).catch(e=>{kernelPromise=null;throw e;});
  return kernelPromise;
}
export function geometryToMesh(geometry){
  const pos=geometry.attributes.position,index=geometry.index,verts=[],tri=[],map=new Map(),tmp=[];
  let volume=0;
  for(let i=0;i<(index?.count||pos.count);i+=3){
    tmp.length=0;
    for(let j=0;j<3;j++){
      const k=index?index.getX(i+j):i+j,v=[pos.getX(k),pos.getY(k),pos.getZ(k)];
      if(!v.every(Number.isFinite))throw Error('Non-finite STL vertex.');
      const key=v.map(x=>Math.round(x*1e5)).join(',');
      if(!map.has(key)){map.set(key,verts.length/3);verts.push(...v);}
      tmp.push(map.get(key));
    }
    if(new Set(tmp).size!==3)continue;
    tri.push(...tmp);
    const [a,b,c]=tmp.map(k=>verts.slice(k*3,k*3+3));
    volume+=(a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6;
  }
  if(Math.abs(volume)<1e-8)throw Error('STL has zero signed volume.');
  if(volume<0)for(let i=0;i<tri.length;i+=3)[tri[i+1],tri[i+2]]=[tri[i+2],tri[i+1]];
  return {numProp:3,vertProperties:Float32Array.from(verts),triVerts:Uint32Array.from(tri)};
}
export function binarySTL(mesh){
  const n=mesh.triVerts.length/3,buf=new ArrayBuffer(84+50*n),dv=new DataView(buf);
  new Uint8Array(buf,0,80).set(new TextEncoder().encode('3DHWC | millimetres | original mesh CSG'));
  dv.setUint32(80,n,true);
  for(let t=0;t<n;t++){
    const [a,b,c]=[0,1,2].map(j=>{
      const i=mesh.triVerts[t*3+j]*mesh.numProp;return Array.from(mesh.vertProperties.slice(i,i+3));
    });
    const u=b.map((v,i)=>v-a[i]),v=c.map((v,i)=>v-a[i]),cross=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]],l=Math.hypot(...cross)||1;
    [...cross.map(v=>v/l),...a,...b,...c].forEach((v,i)=>dv.setFloat32(84+t*50+i*4,v,true));
  }
  return buf;
}
function seamCenters(g,target,axis,pos,radius,depth){
  const axes=[0,1,2].filter(a=>a!==axis),coords=[g.x,g.y,g.z],out=[];
  for(let i=0;i<g.n;i++)if(target[i]&&Math.abs(coords[axis][i]-pos)<=([g.dx,g.dy,g.dz][axis]/2+1e-5)){
    const c=[g.x[i],g.y[i],g.z[i]];c[axis]=pos;
    // Candidate density is bounded and well separated; actual fit is checked
    // using the original triangle mesh, not this coarse sampling.
    if(out.some(q=>Math.hypot(...axes.map(a=>q[a]-c[a]))<Math.max(radius*.5,g.pitch)))continue;
    out.push(c);
  }
  const mid=axes.map(a=>out.reduce((s,c)=>s+c[a],0)/Math.max(1,out.length));
  return out.sort((a,b)=>Math.hypot(...axes.map((k,i)=>a[k]-mid[i]))-Math.hypot(...axes.map((k,i)=>b[k]-mid[i]))).slice(0,160);
}
export async function makeMeshParts(geometry,g,target,split,options={}){
  const {axis,pos}=split,mode=options.mode||'none',diameter=Number(options.diameter??12),depth=Number(options.depth??15),clearance=Number(options.clearance??.5),wall=Number(options.wall??4),requested=Number(options.count??2);
  if(!Number.isInteger(axis)||axis<0||axis>2||!Number.isFinite(pos))throw Error('Invalid split plane.');
  if(!['none','dowel','pin'].includes(mode)||![diameter,depth,wall].every(v=>Number.isFinite(v)&&v>0)||!Number.isFinite(clearance)||clearance<0||clearance>=Math.min(diameter/2,depth/2)||!Number.isInteger(requested)||requested<1||requested>8)throw Error('Invalid joint dimensions.');
  const wasm=await kernel(),{Manifold,Mesh}=wasm,objects=[];
  const keep=o=>{objects.push(o);return o;};
  const normal=[0,0,0];normal[axis]=1;
  const cylinder=(center,r,low,high)=>{
    let a=keep(Manifold.cylinder(high-low,r,r,48,false));
    if(axis===0)a=keep(a.rotate([0,90,0]));
    if(axis===1)a=keep(a.rotate([-90,0,0]));
    const at=center.slice();at[axis]=low;
    return keep(a.translate(at));
  };
  try{
    const original=keep(new Manifold(new Mesh(geometryToMesh(geometry))));
    if(original.isEmpty())throw Error('Empty original solid.');
    const [high0,low0]=original.splitByPlane(normal,pos);keep(high0);keep(low0);
    if(high0.isEmpty()||low0.isEmpty())throw Error('Plane does not divide the source into two nonempty solids.');
    const originalVolume=original.volume(),splitVolume=high0.volume()+low0.volume();
    if(Math.abs(originalVolume-splitVolume)>Math.max(.05,Math.abs(originalVolume)*1e-4))throw Error('Split volume mismatch.');
    let high=high0,low=low0;const joints=[],extras=[];
    if(mode!=='none'){
      const r=diameter/2, socket=r+clearance,probeRadius=socket+wall,probeDepth=depth+clearance+wall;
      for(const center of seamCenters(g,target,axis,pos,probeRadius,probeDepth)){
        if(joints.length>=requested)break;
        if(joints.some(j=>Math.hypot(...center.map((v,i)=>v-j.center[i]))<2*probeRadius+wall))continue;
        // A whole cylinder including minimum wall and blind-hole floor must
        // fit in the original solid, on BOTH sides of the seam.
        const probe=cylinder(center,probeRadius,pos-probeDepth,pos+probeDepth);
        const inside=keep(original.intersect(probe)),pv=probe.volume();
        if(pv<=0||inside.volume()<pv*(1-1e-5))continue;
        const holeHigh=cylinder(center,socket,pos-.05,pos+depth+clearance);
        high=keep(high.subtract(holeHigh));
        if(mode==='dowel'){
          const holeLow=cylinder(center,socket,pos-depth-clearance,pos+.05);
          low=keep(low.subtract(holeLow));
          const dowel=cylinder(center,r,pos-depth,pos+depth);
          extras.push({name:'dowel-'+(joints.length+1)+'.stl',buffer:binarySTL(dowel.getMesh())});
        }else{
          const pin=cylinder(center,r,pos-Math.min(depth,wall),pos+depth);
          low=keep(low.add(pin));
        }
        joints.push({center,axis,diameter,depth,radialClearance:clearance,minWall:wall});
      }
      if(!joints.length)throw Error('Brak miejsca na połączenia o podanych wymiarach. Zmniejsz średnicę/głębokość lub wybierz inny szew.');
    }
    if(low.isEmpty()||high.isEmpty())throw Error('Joint boolean produced an empty part.');
    const files=[{name:'part-low.stl',buffer:binarySTL(low.getMesh())},{name:'part-high.stl',buffer:binarySTL(high.getMesh())},...extras];
    return {files,manifest:{units:'mm',coordinateSystem:'scaled original model, shared assembly frame',split:{axis,position:pos},originalVolumeMm3:originalVolume,splitVolumeMm3:splitVolume,joinMode:mode,joints,requestedJoints:mode==='none'?0:requested,producedJoints:joints.length,warning:'Closed original mesh CSG. Socket holes and fine pins may require drilling or milling; do not assume hot-wire reachability. Verify fit and foam strength.'}};
  }finally{for(const obj of objects.reverse())obj.delete();}
}
