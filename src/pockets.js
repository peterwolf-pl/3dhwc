// Residual-driven local CAM. A path may enter and leave through the SAME
// opening: it does not have to cross the entire workpiece from top to bottom.
import {normalizeSettings,metrics} from './core.js';
import {sweepPath} from './refinement.js';
const rad=Math.PI/180;

export function orientation(g,s,angle,m,k){
  const c=Math.cos(angle),d=Math.sin(angle),vx=d-m*c,vy=c+m*d;
  const R=Math.hypot(g.size[0],g.size[1])/2,w=s.span/2,r=s.kerf/2;
  const ax=Math.abs(c)*g.size[0]/2+Math.abs(d)*g.size[1]/2;
  const hv=(g.dz+Math.abs(k)*(Math.abs(c)*g.dx+Math.abs(d)*g.dy))/2+r*Math.hypot(1,k);
  const vv=(Math.abs(vx)*g.dx+Math.abs(vy)*g.dy)/2+r*Math.hypot(1,m);
  const vr=Math.abs(vx)*g.size[0]/2+Math.abs(vy)*g.size[1]/2;
  // Limit search to stock envelope plus a corridor, not the entire travel.
  const lo=Math.max(-Math.abs(k)*ax-2*g.pitch,-s.clearance+r+Math.abs(k)*w);
  const hi=g.size[2]+Math.abs(k)*R+2*g.pitch+s.safety+r;
  const vmin=Math.max(-vr-3*g.pitch,-s.travelY/2+r+Math.abs(m)*w);
  const vmax=Math.min(vr+3*g.pitch,s.travelY/2-r-Math.abs(m)*w);
  if(ax>=w||lo>=hi||vmin>=vmax||hi+Math.abs(k)*w>s.travelZ-s.clearance-r)return null;
  return {angle,m,k,c,d,vx,vy,hv,vv,lo,hi,vmin,vmax};
}
function gridMap(g,s,p,protectedCells,residual){
  // Use a much tighter map than the full machine travel. A fine configuration
  // grid does not change the protected stock voxel resolution.
  let step=Math.min(g.dx,g.dy,g.dz)*.5;
  let nv=Math.ceil((p.vmax-p.vmin)/step)+1,nh=Math.ceil((p.hi-p.lo)/step)+1;
  if(nv*nh>180000){
    step*=Math.sqrt(nv*nh/180000)*1.02;
    nv=Math.ceil((p.vmax-p.vmin)/step)+1;nh=Math.ceil((p.hi-p.lo)/step)+1;
  }
  if(nv<3||nh<3||nv*nh>200000)return null;
  const dv=(p.vmax-p.vmin)/(nv-1),dh=(p.hi-p.lo)/(nh-1),stride=nv+1,N=nv*nh;
  const forbidden=new Int32Array((nv+1)*(nh+1)),weight=new Int32Array(forbidden.length);
  const rect=(buffer,h,v,hpad,vpad)=>{
    const x0=Math.max(0,Math.ceil((v-vpad-p.vmin)/dv)),x1=Math.min(nv-1,Math.floor((v+vpad-p.vmin)/dv)),
      y0=Math.max(0,Math.ceil((h-hpad-p.lo)/dh)),y1=Math.min(nh-1,Math.floor((h+hpad-p.lo)/dh));
    if(x0>x1||y0>y1)return;
    buffer[y0*stride+x0]++;buffer[y0*stride+x1+1]--;buffer[(y1+1)*stride+x0]--;buffer[(y1+1)*stride+x1+1]++;
  };
  // Collision padding covers a full adjacent edge as well as a graph node.
  // Actual swept-wire verification remains authoritative.
  const pad=s.safety+Math.max(dv,dh)*.55;
  const project=(i)=>[g.z[i]-p.k*(p.c*g.x[i]-p.d*g.y[i]),p.vx*g.x[i]+p.vy*g.y[i]];
  for(const i of protectedCells){const [h,v]=project(i);rect(forbidden,h,v,p.hv+pad,p.vv+pad);}
  // Conservative projected bounding box of the fixture. The exact sweep
  // also checks the fixture in machine coordinates.
  const R=s.fixtureRadius+s.kerf/2+pad;
  rect(forbidden,-s.clearance/2,0,s.clearance/2+Math.abs(p.k)*R+s.kerf/2+pad,R*(1+Math.abs(p.m)));
  for(const i of residual){const [h,v]=project(i);rect(weight,h,v,p.hv,p.vv);}
  const blocked=new Uint8Array(N),gain=new Int32Array(N);
  for(let y=0;y<nh;y++)for(let x=0;x<nv;x++){
    const j=y*stride+x,i=y*nv+x;
    const prefix=a=>a[j]+(x?a[j-1]:0)+(y?a[j-stride]:0)-(x&&y?a[j-stride-1]:0);
    forbidden[j]=prefix(forbidden);weight[j]=prefix(weight);
    blocked[i]=forbidden[j]>0;gain[i]=weight[j];
  }
  const prev=new Int32Array(N).fill(-2),dist=new Uint32Array(N),queue=new Int32Array(N);
  let head=0,tail=0;
  // All top seeds are above the rotating stock; the wire enters from here.
  for(let x=0;x<nv;x++){const i=(nh-1)*nv+x;if(!blocked[i]){prev[i]=-1;queue[tail++]=i;}}
  while(head<tail){
    const i=queue[head++],x=i%nv,y=Math.floor(i/nv);
    for(const j of [x?i-1:-1,x+1<nv?i+1:-1,y?i-nv:-1,y+1<nh?i+nv:-1]){
      if(j>=0&&!blocked[j]&&prev[j]===-2){prev[j]=i;dist[j]=dist[i]+1;queue[tail++]=j;}
    }
  }
  return {nv,nh,dv,dh,prev,dist,gain};
}
function compress(route,nv){
  if(route.length<3)return route;
  const out=[route[0]];
  for(let i=1;i<route.length-1;i++)if(route[i]-route[i-1]!==route[i+1]-route[i])out.push(route[i]);
  out.push(route.at(-1));return out;
}
export function localCandidates(g,s,p,protectedCells,residual,limit=3){
  const map=gridMap(g,s,p,protectedCells,residual);if(!map)return [];
  const {nv,nh,dv,dh,prev,dist,gain}=map,strokes=[];
  // Every accessible horizontal/vertical run is eligible. A stroke can run
  // laterally beneath a protruding part or enter a blind pocket and reverse.
  function scan(start,delta,count){
    let a=-1,b=-1,score=0,peak=0,gap=0;
    const flush=()=>{
      if(a>=0&&score>0){
        const len=Math.abs(b-a)/delta+1,approach=Math.min(dist[a],dist[b]);
        const value=(score/Math.max(1,Math.ceil(g.pitch/Math.min(dv,dh)))+peak*2)/(1+.008*(approach+len));
        strokes.push({a,b,delta,value});
      }
      a=b=-1;score=peak=gap=0;
    };
    for(let k=0,i=start;k<count;k++,i+=delta){
      if(prev[i]===-2){flush();continue;}
      if(gain[i]>0){if(a<0)a=i;b=i;score+=gain[i];peak=Math.max(peak,gain[i]);gap=0;}
      else if(a>=0&&++gap>3)flush();
    }
    flush();
  }
  for(let y=0;y<nh;y++)scan(y*nv,1,nv);
  for(let x=0;x<nv;x++)scan(x,nv,nh);
  strokes.sort((a,b)=>b.value-a.value);
  const chosen=[];
  for(const st of strokes){
    if(chosen.length>=limit)break;
    const mid=(st.a+st.b)/2;
    if(chosen.some(x=>x.delta===st.delta&&Math.abs(Math.floor(x.mid/nv)-Math.floor(mid/nv))<=2&&Math.abs(x.mid%nv-mid%nv)<=2))continue;
    let a=st.a,b=st.b;if(dist[b]<dist[a])[a,b]=[b,a];
    const route=[];for(let i=a;i>=0;i=prev[i])route.push(i);route.reverse();
    const delta=Math.sign(b-a)*st.delta;
    if(delta)for(let i=a+delta;;i+=delta){route.push(i);if(i===b)break;}
    if(route.length<2)continue;
    const frames=compress(route,nv).map(i=>{
      const h=p.lo+Math.floor(i/nv)*dh,v=p.vmin+i%nv*dv,w=s.span/2;
      return [v-p.m*w,h-p.k*w,v+p.m*w,h+p.k*w,p.angle/rad];
    });
    chosen.push({frames,score:st.value,mid,delta:st.delta});
  }
  return chosen;
}
function makeOrientations(g,s,mode){
  const out=[],seen=new Set(),step=Math.max(5,Math.min(15,s.angleStep));
  const add=(a,m,k)=>{
    const key=[a,m,k].map(v=>v.toFixed(5)).join(':');if(seen.has(key))return;seen.add(key);
    const p=orientation(g,s,a*rad,m,k);if(p)out.push(p);
  };
  // Angle reversal is redundant for a straight wire; changing the tilt sign
  // already covers both directions of the same horizontal line.
  for(let a=0;a<180;a+=step)add(a,0,0);
  if(mode==='independent'){
    for(let a=0;a<180;a+=Math.max(10,step)){
      for(const k of [-s.independentTilt,-s.independentTilt*.5,s.independentTilt*.5,s.independentTilt]){
        add(a,0,k);
      }
      // Y-slope also changes available endpoint travel. Intermediate slopes
      // matter when the maximum tilt is blocked by machine limits.
      for(const k of [-s.independentTilt,0,s.independentTilt])for(const m of [-s.independentSlope,s.independentSlope])add(a,m,k);
    }
  }
  return out;
}
/** Search the actual residual rather than repeatedly following the outer
 * envelope. Each accepted cut strictly decreases stock, and all candidates
 * are checked with the same swept-wire/fixture/support solver. */
export function finishPockets(g,target,base,settings,onProgress=()=>{},budget=12){
  const s=normalizeSettings(settings);
  if(base.loose||budget<=0)return base;
  const orientations=makeOrientations(g,s,base.mode),protectedCells=[];
  for(let i=0;i<g.n;i++)if(target[i])protectedCells.push(i);
  let stock=base.stock,passes=base.passes.slice(),seconds=base.seconds,accepted=0,attempted=0,scanned=0,stop='budget';
  const before=base.metrics.excess,failed=new Set();
  // Cycle orientations in a deterministic permutation so an early failure
  // does not prevent checking other view directions. Rebuild residual maps
  // after each accepted pass, but reuse the protected target.
  let cursor=0;
  for(let round=0;round<budget;round++){
    const residual=[];for(let i=0;i<g.n;i++)if(stock[i]&&!target[i])residual.push(i);
    if(!residual.length){stop='empty';break;}
    if(!orientations.length){stop='limits';break;}
    let winner=null,visited=0;
    const batch=base.mode==='sync'?orientations.length:Math.min(36,orientations.length);
    // Keep scanning distinct batches until one genuinely useful move is
    // found or the entire finite orientation set has been tried.
    while(visited<orientations.length&&!winner){
      const pool=[],n=Math.min(batch,orientations.length-visited);
      for(let j=0;j<n;j++){
        const idx=cursor++%orientations.length;visited++;scanned++;
        const p=orientations[idx];
        for(const candidate of localCandidates(g,s,p,protectedCells,residual,3)){
          const key=idx+':'+JSON.stringify(candidate.frames);
          if(!failed.has(key))pool.push({...candidate,p,key});
        }
      }
      pool.sort((a,b)=>b.score-a.score);
      // Don't let three nearly identical rejected poses stop the search.
      for(const candidate of pool.slice(0,36)){
        attempted++;
        const r=sweepPath(g,target,stock,s,candidate.frames);
        const gain=r?r.cut.length+r.offcuts.length:0;
        if(!gain){failed.add(candidate.key);continue;}
        if(!winner||gain>winner.gain)winner={r,p:candidate.p,gain};
        if(winner.gain>=Math.max(24,residual.length*.025))break;
      }
    }
    if(!winner){stop='no-accepted-candidate';break;}
    const {r,p}=winner;
    stock=r.remaining;seconds+=r.seconds*2;const {remaining,...pass}=r;
    passes.push({...pass,p,kind:'pocket'});accepted++;failed.clear();
    onProgress((round+1)/budget,{accepted,scanned,attempted,remaining:before?metrics(g,target,stock).excess:0});
  }
  const resultMetrics=metrics(g,target,stock);if(!resultMetrics.excess)stop='empty';onProgress(1,{accepted,scanned,attempted,remaining:resultMetrics.excess});
  return {...base,stock,passes,seconds,metrics:resultMetrics,pockets:{
    passes:(base.pockets?.passes||0)+accepted,scanned:(base.pockets?.scanned||0)+scanned,attempted:(base.pockets?.attempted||0)+attempted,
    gainCm3:(base.pockets?.gainCm3||0)+(before-resultMetrics.excess)*g.volume/1000,stop}};
}
