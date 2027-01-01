import test from 'node:test';
import assert from 'node:assert/strict';
import {makeGrid,filled,defaults,plan} from '../src/core.js';
import {refine,sweepPath,passFrames} from '../src/refinement.js';
import {motionPlan,machineTemplate,validateProfile,generateGcode,planFingerprint} from '../src/gcode.js';

const g=makeGrid([80,80,100],5),target=new Uint8Array(g.n);
for(let i=0;i<g.n;i++)if(Math.hypot(g.x[i],g.y[i])<(g.z[i]<45?20:g.z[i]<65?9:25)&&g.z[i]<85)target[i]=1;
const s={...defaults,span:220,clearance:60,travelY:280,travelZ:260,angleStep:45,maxPasses:4,refinementPasses:4};
function profile(mode){
  const p=machineTemplate(mode);Object.assign(p,{machineId:'TEST',calibrationId:'SIM',calibrated:true,controllerSupportsG93:true});
  p.axes.forEach(a=>Object.assign(a,{min:-1000,max:1000,maxPerMinute:1000}));return p;
}
test('swept wire refuses a direct intersection with protected target',()=>{
  assert.equal(sweepPath(g,target,filled(g.n),s,[[0,30,0,30,0],[0,40,0,40,10]]),null);
});
for(const mode of ['sync','independent'])test(mode+' continuous and channel refinement; valid park and G93 gate',async()=>{
  const base=plan(g,target,s,mode),r=refine(g,target,base,s);
  assert.equal(r.metrics.missing,0);assert.ok(r.metrics.excess<base.metrics.excess);
  assert.ok(r.refinement.continuous>0);assert.ok(r.refinement.channels>0);
  assert.ok(r.passes.some(p=>p.kind==='continuous'&&p.frames.some((q,i)=>i>0&&q[4]!==p.frames[i-1][4])));
  if(mode==='sync')for(const p of r.passes)for(const q of passFrames(p,s)){assert.ok(Math.abs(q[0]-q[2])<1e-6);assert.ok(Math.abs(q[1]-q[3])<1e-6);}
  if(mode==='independent')assert.ok(r.passes.some(p=>p.kind==='continuous'&&p.frames.some((q,i)=>i>0&&q.every((v,k)=>Math.abs(v-p.frames[i-1][k])>1e-6))));
  const m=motionPlan(r,s,g.size),p=profile(mode);
  assert.equal(m.blocks[0].kind,'start');assert.ok(m.blocks.some(b=>b.action==='clear'));
  assert.ok(m.blocks.some(b=>b.kind==='cut'&&b.cutProgress===1));
  assert.ok(m.blocks.some(b=>b.kind==='retrace'));
  const code=generateGcode(m,p,{dryRun:true});assert.ok(code.includes('G93'));assert.ok(code.includes('G1 '));assert.ok(code.includes('HEATER PHYSICALLY DISCONNECTED'));
  assert.throws(()=>generateGcode(m,p,{dryRun:false}),/fingerprint/);
  const id=await planFingerprint(m,p);assert.equal(id.length,64);
  assert.ok(generateGcode(m,p,{dryRun:false,fingerprint:id,approval:id}).includes('OPERATOR-ATTESTED'));
  const changed=structuredClone(p);changed.axes[0].maxPerMinute=999;assert.ok((await planFingerprint(m,changed))!==id);
  const limited=structuredClone(p);limited.axes[0].min=500;assert.throws(()=>validateProfile(m,limited),/limit exceeded/);
});
