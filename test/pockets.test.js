import test from 'node:test';
import assert from 'node:assert/strict';
import {makeGrid,defaults,plan} from '../src/core.js';
import {refine} from '../src/refinement.js';
import {finishPockets} from '../src/pockets.js';
import {motionPlan} from '../src/gcode.js';

// Sculptural test: central stem with two upper side protrusions and a
// horizontal bridge. The external envelope leaves large open concavities.
const g=makeGrid([100,100,120],5),target=new Uint8Array(g.n);
for(let i=0;i<g.n;i++){
  const X=g.x[i],Y=g.y[i],Z=g.z[i];
  if(Z<100&&(Math.hypot(X,Y)<12||(Z>50&&Math.hypot(X-28,Y)<10)||(Z>50&&Math.hypot(X+28,Y)<10)||(Z>45&&Z<60&&Math.abs(Y)<10&&Math.abs(X)<35)))target[i]=1;
}
const s={...defaults,span:300,clearance:60,travelY:400,travelZ:400,angleStep:30,maxPasses:4,refinementPasses:4};
for(const mode of ['sync','independent'])test(mode+' residual-driven local cuts remove bridge allowance and preserve target',()=>{
  const base=refine(g,target,plan(g,target,s,mode),s);
  assert.ok(base.metrics.excess>0);
  const out=finishPockets(g,target,base,s,()=>{},8);
  assert.equal(out.metrics.missing,0);
  assert.ok(out.metrics.excess<base.metrics.excess*.5);
  assert.ok(out.pockets.passes>0);
  assert.ok(out.passes.some(p=>p.kind==='pocket'));
  for(const p of out.passes.filter(p=>p.kind==='pocket')){
    for(const i of p.cut)assert.equal(target[i],0);
    for(const i of p.offcuts)assert.equal(target[i],0);
  }
  assert.ok(motionPlan(out,s,g.size).blocks.some(b=>b.kind==='retrace'));
  const further=finishPockets(g,target,out,s,()=>{},4);
  assert.equal(further.metrics.missing,0);
  assert.ok(further.metrics.excess<=out.metrics.excess);
});
