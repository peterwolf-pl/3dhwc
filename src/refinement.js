import {buildCandidate,profileAt,wireAt,metrics,normalizeSettings} from './core.js';

const rad=Math.PI/180, lerp=(a,b,t)=>a+(b-a)*t;
const coord=(p,h,s)=>{const [l,r]=wireAt(p,h,s.span);return [l[1],l[2],r[1],r[2],p.angle/rad];};
export function interpolate(a,b,t){return a.map((v,i)=>lerp(v,b[i],t));}
function stockWire(q,s){
  const a=q[4]*rad,c=Math.cos(a),d=Math.sin(a),w=s.span/2;
  return [[-w*c+d*q[0],w*d+c*q[0],q[1]],[w*c+d*q[2],-w*d+c*q[2],q[3]]];
}
function inLimits(q,s){
  return q.every(Number.isFinite)&&Math.max(Math.abs(q[0]),Math.abs(q[2]))<=s.travelY/2-s.kerf/2&&
    Math.min(q[1],q[3])>=-s.clearance+s.kerf/2&&Math.max(q[1],q[3])<=s.travelZ-s.clearance-s.kerf/2;
}
function segmentBox(a,b,x,y,z,hx,hy,hz){
  let lo=0,hi=1;
  for(let j=0;j<3;j++){
    const c=[x,y,z][j],h=[hx,hy,hz][j],v=b[j]-a[j],d=c-a[j];
    if(Math.abs(v)<1e-10){if(Math.abs(d)>h)return false;continue;}
    const t=(d-h)/v,u=(d+h)/v;
    lo=Math.max(lo,Math.min(t,u));hi=Math.min(hi,Math.max(t,u));if(lo>hi)return false;
  }
  return true;
}
function fixtureSafe(q,s,margin){
  if(!inLimits(q,s))return false;
  // Axis-aligned conservative box around the cylindrical fixture.
  const a=[-s.span/2,q[0],q[1]],b=[s.span/2,q[2],q[3]];
  return !segmentBox(a,b,0,0,-s.clearance/2,s.fixtureRadius+margin,s.fixtureRadius+margin,s.clearance/2+margin);
}
function release(g,target,stock,s){
  const seen=new Uint8Array(g.n),queue=new Int32Array(g.n),offcuts=[],slab=g.nx*g.ny;
  let loose=0;
  for(let i=0;i<g.n;i++)if(stock[i]&&!seen[i]){
    let start=0,end=1,hasTarget=false,anchor=false;queue[0]=i;seen[i]=1;
    while(start<end){
      const j=queue[start++],x=j%g.nx,y=Math.floor(j/g.nx)%g.ny,z=Math.floor(j/slab);
      hasTarget ||= !!target[j];anchor ||= z===0&&Math.hypot(g.x[j],g.y[j])<=s.fixtureRadius+Math.hypot(g.dx,g.dy)/2;
      const add=k=>{if(stock[k]&&!seen[k]){queue[end++]=k;seen[k]=1;}};
      if(x)add(j-1);if(x+1<g.nx)add(j+1);if(y)add(j-g.nx);if(y+1<g.ny)add(j+g.nx);if(z)add(j-slab);if(z+1<g.nz)add(j+slab);
    }
    if(hasTarget&&!anchor)loose++;
    if(!hasTarget&&!anchor)for(let k=0;k<end;k++){stock[queue[k]]=0;offcuts.push(queue[k]);}
  }
  return {offcuts:Int32Array.from(offcuts),loose};
}
/** Interpolate all five machine axes together, in machine coordinates. Each
 * interval is sampled at a bounded displacement in stock coordinates. Expanded
 * cell-box intersection is a conservative collision/kerf model, not FEM. */
export function sweepPath(g,target,stock,s,frames){
  if(frames.length<2)return null;
  const remaining=stock.slice(),cut=[],cutAt=[],seen=new Int32Array(g.n);
  const step=Math.min(g.dx,g.dy,g.dz)*.45,gridSteps=[g.dx,g.dy,g.dz],orig=[-g.size[0]/2,-g.size[1]/2,0],dims=[g.nx,g.ny,g.nz];
  let stamp=0,seconds=0,length=0,samples=0;
  for(let j=1;j<frames.length;j++){
    const a=frames[j-1],b=frames[j],linear=Math.max(Math.hypot(b[0]-a[0],b[1]-a[1]),Math.hypot(b[2]-a[2],b[3]-a[3]));
    const ang=Math.abs(b[4]-a[4]),radius=Math.hypot(s.span/2,s.travelY/2);
    const bound=linear+radius*ang*rad,n=Math.max(1,Math.ceil(bound/step));
    if(samples+n>35000)return null;samples+=n;
    length+=linear;seconds+=Math.max((linear+Math.hypot(g.size[0],g.size[1])/2*ang*rad)/s.feed*60,ang/s.rotationSpeed);
    // Each midpoint is within bound/(2*n) of the entire swept segment.
    const extra=bound/(2*n),margin=s.kerf/2+extra,safe=margin+s.safety;
    for(let k=0;k<n;k++){
      const q=interpolate(a,b,(k+.5)/n);
      if(!fixtureSafe(q,s,safe)||!inLimits(a,s)||!inLimits(b,s))return null;
      const [l,r]=stockWire(q,s);stamp++;
      const dv=r.map((v,i)=>v-l[i]),wireLength=Math.hypot(...dv),nwire=Math.ceil(wireLength/step);
      // Visit a narrow voxel tube rather than the full stock bounding box.
      for(let w=0;w<=nwire;w++){
        const pos=l.map((v,i)=>v+dv[i]*w/nwire);
        const mins=pos.map((v,i)=>Math.max(0,Math.floor((v-orig[i]-safe-step)/gridSteps[i])));
        const maxs=pos.map((v,i)=>Math.min(dims[i]-1,Math.floor((v-orig[i]+safe+step)/gridSteps[i])));
        for(let z=mins[2];z<=maxs[2];z++)for(let y=mins[1];y<=maxs[1];y++)for(let x=mins[0];x<=maxs[0];x++){
          const i=(z*g.ny+y)*g.nx+x;if(seen[i]===stamp||!remaining[i])continue;seen[i]=stamp;
          const pad=target[i]?safe:margin;
          if(segmentBox(l,r,g.x[i],g.y[i],g.z[i],g.dx/2+pad,g.dy/2+pad,g.dz/2+pad)){
            if(target[i])return null;
            remaining[i]=0;cut.push(i);cutAt.push((j-1+(k+.5)/n)/(frames.length-1));
          }
        }
      }
    }
  }
  const {offcuts,loose}=release(g,target,remaining,s);
  if(loose)return null;
  return {frames,remaining,cut:Int32Array.from(cut),cutAt:Float32Array.from(cutAt),offcuts,looseTargetComponents:0,length,seconds};
}
function fromProfile(p,s){
  return Array.from(p.b,(_,j)=>coord(p,p.hi-j*p.step,s));
}
function smoothPass(g,target,s,p,mode,sign){
  // Use three independently collision-protected profile envelopes. Interpolate
  // their endpoint coordinates while the table rotates, then certify the
  // actual swept path, not just the keyframes.
  const a=s.continuousSweep*rad*sign,m=mode==='sync'?0:s.independentSlope,k=mode==='sync'?0:s.independentTilt;
  const middle=buildCandidate(g,target,s,p.angle+a/2,mode==='sync'?0:-m*.5,mode==='sync'?0:k*.5);
  const end=buildCandidate(g,target,s,p.angle+a,mode==='sync'?0:m*.5,mode==='sync'?0:-k*.5);
  if(!middle||!end)return null;
  const profiles=[p,middle,end],n=Math.max(...profiles.map(x=>x.b.length)),frames=[];
  for(let j=0;j<n;j++){
    const t=j/(n-1),u=t*2,idx=Math.min(1,Math.floor(u)),blend=u-idx;
    const q=interpolate(...profiles.slice(idx,idx+2).map(x=>coord(x,lerp(x.hi,x.lo,t),s)),blend);
    // Compensate for angular interpolation between discrete support profiles.
    const pad=g.pitch*.8+s.safety+Math.hypot(g.size[0],g.size[1])/2*(1-Math.cos(a/4));
    q[0]+=pad;q[2]+=pad;frames.push(q);
  }
  return frames;
}
/** Search reachable non-convex gaps in projected wire configuration space.
 * A wire node is forbidden if its entire straight span intersects the
 * protected target. BFS from above and below supplies real entry/exit paths,
 * including lateral motion into open undercuts. No virtual tool teleport. */
export function channelPath(g,target,stock,s,p){
  const step=g.pitch*.5,span=s.span/2;
  const vmin=-s.travelY/2+Math.abs(p.m)*span+s.kerf/2+s.safety,
    vmax=s.travelY/2-Math.abs(p.m)*span-s.kerf/2-s.safety;
  const hmin=p.lo,hmax=p.hi,nv=Math.floor((vmax-vmin)/step)+1,nh=Math.floor((hmax-hmin)/step)+1,N=nv*nh;
  if(nv<3||nh<3||N>100000)return null;
  const blocked=new Uint8Array(N),gain=new Uint16Array(N),diff=new Int32Array((nv+1)*(nh+1)),gainDiff=new Int32Array((nv+1)*(nh+1)),stride=nv+1;
  const rect=(h,v,dh,dv,buffer=diff)=>{
    const x0=Math.max(0,Math.ceil((v-dv-vmin)/step)),x1=Math.min(nv-1,Math.floor((v+dv-vmin)/step)),
      y0=Math.max(0,Math.ceil((h-dh-hmin)/step)),y1=Math.min(nh-1,Math.floor((h+dh-hmin)/step));
    if(x0>x1||y0>y1)return;
    buffer[y0*stride+x0]++;buffer[y0*stride+x1+1]--;buffer[(y1+1)*stride+x0]--;buffer[(y1+1)*stride+x1+1]++;
  };
  const pad=step*.65+s.safety;
  for(let i=0;i<g.n;i++)if(stock[i]){
    const h=g.z[i]-p.k*(p.c*g.x[i]-p.d*g.y[i]),v=p.vx*g.x[i]+p.vy*g.y[i];
    if(target[i])rect(h,v,p.hv+pad,p.vv+pad);
    else rect(h,v,p.hv,p.vv,gainDiff);
  }
  rect(-s.clearance/2,0,s.clearance/2+Math.abs(p.k)*s.fixtureRadius+pad,s.fixtureRadius*Math.hypot(1,p.m)+pad);
  for(let y=0;y<nh;y++)for(let x=0;x<nv;x++){
    const j=y*stride+x;diff[j]+=(x?diff[j-1]:0)+(y?diff[j-stride]:0)-(x&&y?diff[j-stride-1]:0);blocked[y*nv+x]=diff[j]>0;gainDiff[j]+=(x?gainDiff[j-1]:0)+(y?gainDiff[j-stride]:0)-(x&&y?gainDiff[j-stride-1]:0);gain[y*nv+x]=Math.min(65535,gainDiff[j]);
  }
  function bfs(row){
    const prev=new Int32Array(N).fill(-2),dist=new Uint16Array(N),queue=new Int32Array(N);let head=0,tail=0;
    for(let x=0;x<nv;x++){const i=row*nv+x;if(!blocked[i]){prev[i]=-1;queue[tail++]=i;}}
    while(head<tail){
      const i=queue[head++],x=i%nv,y=Math.floor(i/nv);
      for(const j of [x?i-1:-1,x+1<nv?i+1:-1,y?i-nv:-1,y+1<nh?i+nv:-1]){
        if(j>=0&&!blocked[j]&&prev[j]===-2){prev[j]=i;dist[j]=dist[i]+1;queue[tail++]=j;}
      }
    }
    return {prev,dist};
  }
  const top=bfs(nh-1),bottom=bfs(0);
  let best=-1,score=0;
  for(let i=0;i<N;i++)if(gain[i]&&top.prev[i]!==-2&&bottom.prev[i]!==-2){
    const h=hmin+Math.floor(i/nv)*step,v=vmin+i%nv*step;
    // Focus on residual material behind the original one-sided envelope.
    if(v>=profileAt(p,h)-g.pitch)continue;
    let near=0;
    for(let y=Math.max(0,Math.floor(i/nv)-2);y<=Math.min(nh-1,Math.floor(i/nv)+2);y++)
      for(let x=Math.max(0,i%nv-2);x<=Math.min(nv-1,i%nv+2);x++)near+=gain[y*nv+x];
    const value=near/(1+.012*(top.dist[i]+bottom.dist[i]));
    if(value>score){best=i;score=value;}
  }
  if(best<0)return null;
  const route=[];for(let i=best;i>=0;i=top.prev[i])route.push(i);route.reverse();
  for(let i=bottom.prev[best];i>=0;i=bottom.prev[i])route.push(i);
  const q=route.map(i=>{const h=hmin+Math.floor(i/nv)*step,v=vmin+i%nv*step;return [v-p.m*span,h-p.k*span,v+p.m*span,h+p.k*span,p.angle/rad];});
  // The graph top row rounds down; explicitly enter from above the stock.
  q.unshift([q[0][0],p.hi-p.k*span,q[0][2],p.hi+p.k*span,p.angle/rad]);
  return {frames:q,score};
}
export function refine(g,target,base,settings,onProgress=()=>{}){
  const s=normalizeSettings(settings),mode=base.mode;
  if(base.loose||!s.refinementPasses)return base;
  s.targetIndices=Int32Array.from(target.keys()).filter(i=>target[i]);
  let stock=base.stock,seconds=base.seconds,passes=base.passes.slice(),continuous=0,channels=0;
  const source=base.passes.map(x=>x.p).filter(Boolean);
  if(!source.length)return base;
  // Rank angular orientations by remaining material in the original silhouette.
  const candidates=[],slopes=mode==='sync'?[0]:[0,s.independentSlope,-s.independentSlope],tilts=mode==='sync'?[0]:[0,s.independentTilt,-s.independentTilt];
  for(let a=0;a<360;a+=Math.max(15,s.angleStep))for(const m of slopes)for(const k of tilts){
    const p=buildCandidate(g,target,s,a*rad,m,k);if(p)candidates.push(p);
  }
  // Alternate a continuously interpolated cutting pass and an open-channel
  // search. Bounded budget; stop only after several distinct failed attempts.
  const tries=Math.max(8,s.refinementPasses*3);let failures=0;
  for(let n=0;n<tries&&continuous+channels<s.refinementPasses&&failures<8;n++){
    onProgress(n/tries);
    let winner=null;
    if(n%2===0&&s.continuousSweep){
      const p=source[(Math.floor(n/2))%source.length];
      for(const sign of [1,-1]){
        const frames=smoothPass(g,target,s,p,mode,sign);if(!frames)continue;
        const r=sweepPath(g,target,stock,s,frames);if(r&&r.cut.length+r.offcuts.length>(winner?.gain||0))winner={r,gain:r.cut.length+r.offcuts.length,kind:'continuous',p};
      }
    }else{
      const pool=[];
      for(let j=0;j<Math.min(12,candidates.length);j++){
        const p=candidates[(n*11+j*7)%candidates.length],q=channelPath(g,target,stock,s,p);
        if(q)pool.push({...q,p});
      }
      pool.sort((a,b)=>b.score-a.score);
      for(const q of pool.slice(0,3)){
        const r=sweepPath(g,target,stock,s,q.frames);if(r&&r.cut.length+r.offcuts.length>(winner?.gain||0))winner={r,gain:r.cut.length+r.offcuts.length,kind:'channel',p:q.p};
      }
    }
    if(!winner){failures++;continue;}
    failures=0;
    const {r,p,kind}=winner;
    stock=r.remaining;seconds+=r.seconds*2;
    const {remaining,...pass}=r;
    passes.push({...pass,p,kind});
    if(kind==='continuous')continuous++;else channels++;
  }
  onProgress(1);
  return {...base,stock,passes,seconds,metrics:metrics(g,target,stock),refinement:{continuous,channels,gainCm3:(base.metrics.excess-metrics(g,target,stock).excess)*g.volume/1000}};
}
export function passFrames(pass,s){return pass.frames||fromProfile(pass.p,s);}
