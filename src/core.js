// Geometric hot-wire process model. Units: mm, radians, seconds.
// All cuts are complete ruled surfaces swept by a straight, tensioned wire.
// The target is never directly subtracted from the stock.
export function makeGrid(size, pitch, counts = null) {
  if (!Array.isArray(size) || size.length !== 3 || size.some(v=>!Number.isFinite(v)||v<=0) || !Number.isFinite(pitch)||pitch<=0) throw Error("Invalid stock or voxel pitch");
  const [nx,ny,nz]=counts||size.map(v=>Math.max(1,Math.ceil(v/pitch-1e-10)));
  const n=nx*ny*nz;
  if(n>650000) throw Error("Grid exceeds 650,000 cells. Increase voxel pitch.");
  const [dx,dy,dz]=size.map((v,i)=>v/[nx,ny,nz][i]);
  const x=new Float32Array(n), y=new Float32Array(n), z=new Float32Array(n);
  for(let iz=0,i=0;iz<nz;iz++) for(let iy=0;iy<ny;iy++) for(let ix=0;ix<nx;ix++,i++){
    x[i]=(ix+.5)*dx-size[0]/2;y[i]=(iy+.5)*dy-size[1]/2;z[i]=(iz+.5)*dz;
  }
  return {size,nx,ny,nz,n,dx,dy,dz,x,y,z,pitch:Math.max(dx,dy,dz),volume:dx*dy*dz};
}
export function filled(n){return new Uint8Array(n).fill(1);}
const count=a=>a.reduce((s,v)=>s+v,0);
export const defaults={span:600,travelY:750,travelZ:850,clearance:100,fixtureRadius:12,kerf:1.5,safety:.5,feed:180,retract:600,rotationSpeed:15,angleStep:15,maxPasses:36,refinementPasses:8,pocketPasses:12,continuousSweep:25,independentSlope:.35,independentTilt:.12};
export function normalizeSettings(s={}){
  const o={...defaults,...s};
  for(const key of Object.keys(defaults)) if(!Number.isFinite(o[key])||o[key]<0) throw Error("Invalid setting: "+key);
  if(o.span<=0||o.travelY<=0||o.travelZ<=0||o.feed<=0||o.retract<=0||o.rotationSpeed<=0||o.angleStep<5||o.angleStep>180||o.maxPasses<1||o.maxPasses>96||o.refinementPasses>24||!Number.isInteger(o.pocketPasses)||o.pocketPasses>64||o.continuousSweep>90) throw Error("Invalid machine limits or pass budget");
  return o;
}
export function profileAt(p,h){
  const u=Math.max(0,Math.min(p.b.length-1,(h-p.lo)/p.step)), j=Math.floor(u);
  return p.b[j]+(p.b[Math.min(j+1,p.b.length-1)]-p.b[j])*(u-j);
}
function profileRange(p,a,b){
  let low=profileAt(p,a), high=low, v=profileAt(p,b);low=Math.min(low,v);high=Math.max(high,v);
  const start=Math.max(0,Math.ceil((a-p.lo)/p.step)), end=Math.min(p.b.length-1,Math.floor((b-p.lo)/p.step));
  for(let j=start;j<=end;j++){v=p.b[j];low=Math.min(low,v);high=Math.max(high,v);}
  return [low,high];
}
function raise(p,h0,h1,v){
  const a=Math.max(0,Math.floor((h0-p.lo)/p.step)),b=Math.min(p.b.length-1,Math.ceil((h1-p.lo)/p.step));
  for(let j=a;j<=b;j++) if(p.b[j]<v)p.b[j]=v;
}
export function buildCandidate(g,target,s,angle,m=0,k=0){
  const c=Math.cos(angle),d=Math.sin(angle), ax=Math.abs(c)*g.size[0]/2+Math.abs(d)*g.size[1]/2;
  const vx=d-m*c,vy=c+m*d;
  const vr=Math.abs(vx)*g.size[0]/2+Math.abs(vy)*g.size[1]/2;
  const r=s.kerf/2;
  const hv=(g.dz+Math.abs(k)*(Math.abs(c)*g.dx+Math.abs(d)*g.dy))/2+r*Math.hypot(1,k);
  const vv=(Math.abs(vx)*g.dx+Math.abs(vy)*g.dy)/2+r*Math.hypot(1,m);
  const lo=-Math.abs(k)*ax-2*g.pitch,hi=g.size[2]+Math.abs(k)*Math.hypot(g.size[0],g.size[1])/2+2*g.pitch;
  if(ax+g.pitch>=s.span/2||lo-Math.abs(k)*s.span/2 < -s.clearance+r||hi+Math.abs(k)*s.span/2+s.clearance>s.travelZ-r) return null;
  const step=(hi-lo)/Math.ceil((hi-lo)/g.pitch), b=new Float64Array(Math.round((hi-lo)/step)+1).fill(-vr-vv-g.pitch);
  const p={angle,m,k,c,d,vx,vy,hv,vv,lo,hi,step,b};
  for(const i of (s.targetIndices||target.keys())) if(target[i]){
    const x=c*g.x[i]-d*g.y[i], h=g.z[i]-k*x, v=vx*g.x[i]+vy*g.y[i];
    raise(p,h-hv,h+hv,v+vv+s.safety+1e-5);
  }
  // Protected cylindrical fixture under the stock; conservative projection.
  if(s.fixtureRadius>0){
    const R=s.fixtureRadius+r+s.safety;
    raise(p,-s.clearance-Math.abs(k)*R-r,Math.abs(k)*R+r,R*Math.hypot(1,m)+1e-5);
  }
  for(const v of b) if(Math.abs(v)+Math.abs(m)*s.span/2+r>s.travelY/2)return null;
  return p;
}
export function wireAt(p,h,span){
  const b=profileAt(p,h), a=span/2;
  return [[-a,b-p.m*a,h-p.k*a],[a,b+p.m*a,h+p.k*a]];
}
function project(g,p,i){
  return [g.z[i]-p.k*(p.c*g.x[i]-p.d*g.y[i]),p.vx*g.x[i]+p.vy*g.y[i]];
}
function anchored(g,i,s){
  return i<g.nx*g.ny && Math.hypot(g.x[i],g.y[i])<=s.fixtureRadius+Math.hypot(g.dx,g.dy)/2;
}
export function simulatePass(g,target,stock,s,p){
  const remaining=stock.slice(), cut=[], cutH=[], offcuts=[];
  // Conservative cell/kerf overlap in both projected coordinates. This is
  // a voxel approximation of a swept wire, not a milling or target-mask operation.
  for(let i=0;i<g.n;i++) if(stock[i]){
    const [h,v]=project(g,p,i);
    if(h+p.hv<p.lo||h-p.hv>p.hi)continue;
    const [a,b]=profileRange(p,h-p.hv,h+p.hv);
    if(v+p.vv>=a&&v-p.vv<=b){
      if(target[i])return null; // reject entire move rather than hide overcut
      remaining[i]=0;cut.push(i);cutH.push(Math.min(p.hi,h+p.hv));
    }
  }
  // A cut only frees a piece if it is disconnected from the target and fixture.
  // Manual offcut clearance is a separate operation at the end of each pass.
  const seen=new Uint8Array(g.n), queue=new Int32Array(g.n), slab=g.nx*g.ny;
  let looseTargetComponents=0;
  for(let i=0;i<g.n;i++) if(remaining[i]&&!seen[i]){
    let start=0,end=1,hasTarget=false,hasAnchor=false;
    queue[0]=i;seen[i]=1;
    while(start<end){
      const j=queue[start++], ix=j%g.nx,iy=Math.floor(j/g.nx)%g.ny,iz=Math.floor(j/slab);
      hasTarget ||= !!target[j];hasAnchor ||= anchored(g,j,s);
      const add=q=>{if(remaining[q]&&!seen[q]){seen[q]=1;queue[end++]=q;}};
      if(ix>0)add(j-1);if(ix+1<g.nx)add(j+1);
      if(iy>0)add(j-g.nx);if(iy+1<g.ny)add(j+g.nx);
      if(iz>0)add(j-slab);if(iz+1<g.nz)add(j+slab);
    }
    if(hasTarget&&!hasAnchor)looseTargetComponents++;
    if(!hasTarget&&!hasAnchor)for(let q=0;q<end;q++){remaining[queue[q]]=0;offcuts.push(queue[q]);}
  }
  let length=0,prev=wireAt(p,p.hi,s.span);
  for(let j=p.b.length-2;j>=0;j--){
    const next=wireAt(p,p.lo+j*p.step,s.span);
    length+=Math.max(...next.map((a,i)=>Math.hypot(...a.map((v,q)=>v-prev[i][q]))));prev=next;
  }
  return {remaining,cut:Int32Array.from(cut),cutH:Float32Array.from(cutH),offcuts:Int32Array.from(offcuts),looseTargetComponents,length};
}
function estimate(g,target,stock,p,stride){
  let n=0;
  for(let i=0;i<g.n;i+=stride)if(stock[i]&&!target[i]){
    const [h,v]=project(g,p,i);if(v+p.vv>=profileAt(p,h))n++;
  }
  return n;
}
export function metrics(g,target,stock){
  let missing=0,excess=0,desired=0,retained=0;
  for(let i=0;i<g.n;i++){desired+=target[i];retained+=stock[i];if(target[i]&&!stock[i])missing++;if(stock[i]&&!target[i])excess++;}
  return {desired,retained,missing,excess,excessCm3:excess*g.volume/1000,desiredCm3:desired*g.volume/1000,
    removedPercent:100*(g.n-retained)/g.n,retentionPercent:desired?100*(desired-missing)/desired:0,excessPercent:desired?100*excess/desired:0};
}
export function plan(g,target,settings,mode="sync",onProgress=()=>{}){
  const s=normalizeSettings(settings);
  s.targetIndices=Int32Array.from(target.keys()).filter(i=>target[i]);
  if(target.length!==g.n||!count(target))throw Error("Target has no occupied cells. Check STL and resolution.");
  if(Math.hypot(g.size[0],g.size[1])+2*g.pitch>=s.span)throw Error("Stock diagonal exceeds wire span.");
  const candidates=[], slopes=mode==="independent"?[0,-s.independentSlope,s.independentSlope]:[0],tilts=mode==="independent"?[0,-s.independentTilt,s.independentTilt]:[0];
  for(let deg=0;deg<360;deg+=s.angleStep)for(const m of slopes)for(const k of tilts){
    const p=buildCandidate(g,target,s,deg*Math.PI/180,m,k);if(p)candidates.push(p);
  }
  if(!candidates.length)throw Error("No feasible passes. Check wire span, clearance and axis travel.");
  let stock=filled(g.n),seconds=0,previousAngle=0,loose=false;const passes=[];
  // Greedy bounded search. Ranking is an estimate; every accepted pass uses
  // exact discrete collision and connected-component checks.
  for(let pass=0;pass<s.maxPasses&&candidates.length;pass++){
    onProgress(pass/s.maxPasses);
    const stride=Math.max(1,Math.floor(g.n/22000));
    const ranked=candidates.map(p=>({p,score:estimate(g,target,stock,p,stride)})).sort((a,b)=>b.score-a.score);
    let winner=null;
    for(const {p,score} of ranked.slice(0,20)){
      if(score<=0)break;
      const r=simulatePass(g,target,stock,s,p);
      if(!r)continue;
      const gain=r.cut.length+r.offcuts.length;
      if(gain>0&&!r.looseTargetComponents&&(!winner||gain>winner.gain))winner={p,r,gain};
      // Limit expensive exact evaluation to a small shortlist.
      if(winner&&winner.gain>=score*stride*1.25)break;
    }
    if(!winner)break;
    const {p,r}=winner; candidates.splice(candidates.indexOf(p),1);
    let delta=Math.abs(p.angle-previousAngle)*180/Math.PI;delta=Math.min(delta,360-delta);
    seconds+=r.length/s.feed*60+r.length/s.retract*60+delta/s.rotationSpeed;
    previousAngle=p.angle;loose ||= r.looseTargetComponents>0;
    stock=r.remaining;
    passes.push({p,cut:r.cut,cutH:r.cutH,offcuts:r.offcuts,length:r.length,looseTargetComponents:r.looseTargetComponents});
    // A disconnected target requires physical support before any further pass.
    if(r.looseTargetComponents)break;
  }
  onProgress(1);
  return {mode,passes,stock,seconds,loose,metrics:metrics(g,target,stock),candidateCount:candidates.length+passes.length};
}
export function splitSuggestions(g,target,stock){
  const out=[],coords=[g.x,g.y,g.z],dims=g.size;
  // Heuristic ranking only: excess near potential seam vs target cross-section.
  // A split must be separately fixtured and replanned before manufacturing.
  for(let axis=0;axis<3;axis++)for(const fraction of [.25,.35,.45,.5,.55,.65,.75]){
    const cells=[g.nx,g.ny,g.nz][axis],cutIndex=Math.max(1,Math.min(cells-1,Math.round(cells*fraction)));
    if(cells<2||out.some(s=>s.axis===axis&&s.cutIndex===cutIndex))continue;
    const pos=(axis===2?0:-dims[axis]/2)+dims[axis]*cutIndex/cells;
    let a=0,b=0,seam=0,error=0,ea=0,eb=0;
    for(let i=0;i<g.n;i++){
      const v=coords[axis][i]-pos;
      if(target[i]){if(v<0)a++;else b++;if(v<0 && Math.abs(v)<=dims[axis]/cells*.51 && target[i+[1,g.nx,g.nx*g.ny][axis]])seam++;}
      if(stock[i]&&!target[i]){if(v<0)ea++;else eb++;if(Math.abs(v)<=dims[axis]*.12)error++;}
    }
    if(Math.min(a,b)<(a+b)*.08||!seam||!error)continue;
    const area=seam*g.volume/(dims[axis]/cells);
    out.push({axis,pos,cutIndex,fraction:cutIndex/cells,seamArea:area,nearExcessCm3:error*g.volume/1000,score:error/(seam+1)*Math.min(a,b)/Math.max(a,b),partTarget:[a,b],partExcess:[ea,eb]});
  }
  return out.sort((a,b)=>b.score-a.score).slice(0,6);
}

/** Split along an exact cell boundary and place each seam face on the fixture.
 * The voxel target is rotated without interpolation. New stock is cropped with
 * two cells of side/top allowance. This is not a mesh-level split or join design.
 */
export function splitTarget(g,target,suggestion){
  const axis=suggestion.axis,cut=suggestion.cutIndex,counts=[g.nx,g.ny,g.nz],steps=[g.dx,g.dy,g.dz];
  if(!Number.isInteger(axis)||axis<0||axis>2||!Number.isInteger(cut)||cut<=0||cut>=counts[axis])throw Error("Invalid split");
  const order=[(axis+1)%3,(axis+2)%3,axis],parts=[];
  for(const side of [0,1]){
    const cells=[],min=[Infinity,Infinity,0],max=[-Infinity,-Infinity,-Infinity];
    for(let i=0;i<g.n;i++)if(target[i]){
      const a=[i%g.nx,Math.floor(i/g.nx)%g.ny,Math.floor(i/(g.nx*g.ny))];
      if((a[axis]<cut?0:1)!==side)continue;
      // Reverse two axes on the low half to maintain a proper rotation.
      const q=[side?a[order[0]]:counts[order[0]]-1-a[order[0]],a[order[1]],side?a[axis]-cut:cut-1-a[axis]];
      for(let j=0;j<3;j++){min[j]=Math.min(min[j],q[j]);max[j]=Math.max(max[j],q[j]);}
      cells.push(q);
    }
    if(!cells.length)throw Error("Empty split part");
    const shape=[max[0]-min[0]+5,max[1]-min[1]+5,max[2]+3],size=shape.map((n,j)=>n*steps[order[j]]);
    const part=makeGrid(size,g.pitch,shape),mask=new Uint8Array(part.n);
    for(const [x,y,z] of cells)mask[(z*part.ny+y-min[1]+2)*part.nx+x-min[0]+2]=1;
    parts.push({grid:part,target:mask});
  }
  return parts;
}
export function validateSplit(g,target,settings,mode,suggestion,onProgress=()=>{}){
  const parts=splitTarget(g,target,suggestion),summary=[];
  for(let i=0;i<parts.length;i++){
    const {grid,target}=parts[i];
    try{
      const r=plan(grid,target,settings,mode,p=>onProgress((i+p)/2));
      summary.push({size:grid.size,metrics:r.metrics,seconds:r.seconds,passes:r.passes.length,loose:r.loose});
    }catch(e){summary.push({size:grid.size,error:e.message});}
  }
  onProgress(1);
  const feasible=summary.every(p=>!p.error&&!p.loose&&p.metrics?.missing===0);
  return {parts:summary,feasible,excessCm3:summary.every(p=>p.metrics)?summary.reduce((n,p)=>n+p.metrics.excessCm3,0):null,
    seconds:summary.every(p=>p.metrics)?summary.reduce((n,p)=>n+p.seconds,0):null};
}
