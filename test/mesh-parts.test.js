import test from 'node:test';
import assert from 'node:assert/strict';
import {makeGrid,filled} from '../src/core.js';
import {geometryToMesh,makeMeshParts,binarySTL} from '../src/mesh-parts.js';

const vertices=[[-20,-20,0],[20,-20,0],[20,20,0],[-20,20,0],[-20,-20,40],[20,-20,40],[20,20,40],[-20,20,40]];
const indices=[0,2,1,0,3,2,4,5,6,4,6,7,0,1,5,0,5,4,1,2,6,1,6,5,2,3,7,2,7,6,3,0,4,3,4,7];
const pos=indices.map(i=>vertices[i]);
const geometry={attributes:{position:{count:pos.length,getX:i=>pos[i][0],getY:i=>pos[i][1],getZ:i=>pos[i][2]}}};
test('original-mesh conversion welds cube vertices and writes binary STL',()=>{
  const mesh=geometryToMesh(geometry),stl=binarySTL(mesh);
  assert.equal(mesh.vertProperties.length,24);assert.equal(mesh.triVerts.length,36);
  assert.equal(new DataView(stl).getUint32(80,true),12);assert.equal(stl.byteLength,84+50*12);
});
test('Manifold WASM caps exact split and makes fit-checked separate dowels',async()=>{
  const g=makeGrid([40,40,40],2),target=filled(g.n);
  const r=await makeMeshParts(geometry,g,target,{axis:2,pos:20},{mode:'dowel',diameter:6,depth:5,clearance:.3,wall:2,count:2});
  assert.equal(r.files.length,4);assert.equal(r.manifest.producedJoints,2);
  assert.ok(Math.abs(r.manifest.originalVolumeMm3-64000)<.1);
  assert.ok(Math.abs(r.manifest.splitVolumeMm3-64000)<.1);
  for(const f of r.files){const dv=new DataView(f.buffer),n=dv.getUint32(80,true);assert.ok(n>0);assert.equal(f.buffer.byteLength,84+50*n);}
});
