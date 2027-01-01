import test from 'node:test';
import assert from 'node:assert/strict';
import {makeGrid,filled,defaults,buildCandidate,simulatePass,plan,metrics,splitSuggestions,splitTarget,validateSplit,wireAt} from '../src/core.js';

const g=makeGrid([100,100,120],5);
const target=new Uint8Array(g.n);
for(let i=0;i<g.n;i++)if(Math.hypot(g.x[i],g.y[i])<25&&g.z[i]<100)target[i]=1;
const s={...defaults,span:300,clearance:60,travelY:400,travelZ:400,angleStep:45,maxPasses:8};
test('grid has exact requested stock dimensions',()=>{
  const a=makeGrid([101,102,103],6);
  assert.ok(Math.abs(a.n*a.volume-101*102*103)<1e-6);
});
test('synchronized endpoints remain at equal Y and Z',()=>{
  const p=buildCandidate(g,target,s,0,0,0);
  assert.ok(p);
  const [l,r]=wireAt(p,(p.lo+p.hi)/2,s.span);
  assert.equal(l[1],r[1]);assert.equal(l[2],r[2]);assert.equal(r[0]-l[0],s.span);
});
test('independent endpoints tilt while respecting machine travel',()=>{
  const p=buildCandidate(g,target,s,Math.PI/4,.2,.08);
  assert.ok(p);
  for(const h of [p.lo,p.hi,(p.lo+p.hi)/2]){
    const [l,r]=wireAt(p,h,s.span);
    assert.ok(Math.abs(r[1]-l[1]-.2*s.span)<1e-6);
    assert.ok(Math.abs(r[2]-l[2]-.08*s.span)<1e-6);
    for(const a of [l,r]){assert.ok(a[2]>=-s.clearance);assert.ok(a[2]+s.clearance<=s.travelZ);assert.ok(Math.abs(a[1])<=s.travelY/2);}
  }
});
test('both planners remove material without removing target cells',()=>{
  for(const mode of ['sync','independent']){
    const r=plan(g,target,s,mode);
    assert.ok(r.passes.length>0);assert.ok(r.metrics.retained<g.n);assert.equal(r.metrics.missing,0);
    assert.equal(r.metrics.retentionPercent,100);assert.equal(r.loose,false);
    for(const {p,cut,offcuts} of r.passes){
      for(const i of cut)assert.equal(target[i],0);
      for(const i of offcuts)assert.equal(target[i],0);
      if(mode==='sync'){assert.equal(p.m,0);assert.equal(p.k,0);}
    }
  }
});
test('span smaller than rotating stock is rejected',()=>{
  assert.throws(()=>plan(g,target,{...s,span:100},'sync'),/span/);
});
test('split preserves target volume and both parts can be replanned',()=>{
  const r=plan(g,target,s,'sync'),suggestions=splitSuggestions(g,target,r.stock);
  assert.ok(suggestions.length);
  const split=suggestions[0],parts=splitTarget(g,target,split);
  const v=parts.reduce((sum,p)=>sum+p.target.reduce((a,b)=>a+b,0)*p.grid.volume,0);
  assert.ok(Math.abs(v-r.metrics.desiredCm3*1000)<1e-6);
  const validated=validateSplit(g,target,s,'sync',split);
  assert.equal(validated.parts.length,2);
  assert.ok(validated.parts.every(p=>p.metrics||p.error));
});
test('unreachable low table clearance rejects tilted candidate',()=>{
  assert.equal(buildCandidate(g,target,{...s,clearance:5},0,0,.2),null);
});
