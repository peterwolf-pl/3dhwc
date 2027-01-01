import {passFrames} from './refinement.js';
const rad=Math.PI/180;
const KEYS=['YL','ZL','YR','ZR','A'];
export function motionPlan(result,s,stockSize){
  if(!result?.passes.length||result.loose||result.metrics.missing)throw Error('No supported, target-safe geometric plan.');
  const park=s.travelZ-s.clearance-s.kerf/2-1,R=Math.hypot(stockSize[0],stockSize[1])/2;
  if(park<stockSize[2]+s.kerf+s.safety)throw Error('Insufficient clearance for safe indexing.');
  const blocks=[];let current=null,passIndex=0,progress=0;
  const add=(q,kind)=>{
    if(!q.every(Number.isFinite))throw Error('Non-finite motion.');
    if(Math.max(Math.abs(q[0]),Math.abs(q[2]))>s.travelY/2-s.kerf/2+1e-6||Math.min(q[1],q[3])<-s.clearance+s.kerf/2-1e-6||Math.max(q[1],q[3])>s.travelZ-s.clearance-s.kerf/2+1e-6)throw Error('Path outside simulated axis limits.');
    if(result.mode==='sync'&&(Math.abs(q[0]-q[2])>1e-5||Math.abs(q[1]-q[3])>1e-5))throw Error('Independent move in synchronized program.');
    if(!current){current=q.slice();blocks.push({kind:'start',q:current,passIndex,cutProgress:progress});return;}
    if(q.every((v,i)=>Math.abs(v-current[i])<1e-8))return;
    const d=Math.max(Math.hypot(q[0]-current[0],q[1]-current[1]),Math.hypot(q[2]-current[2],q[3]-current[3]));
    const a=Math.abs(q[4]-current[4]),feed=kind==='cut'?s.feed:s.retract;
    const seconds=Math.max((d+R*a*rad)/feed*60,a/s.rotationSpeed,.05);
    current=q.slice();blocks.push({kind,q:current,seconds,passIndex,cutProgress:progress});
  };
  for(let i=0;i<result.passes.length;i++){
    passIndex=i;progress=0;
    const path=passFrames(result.passes[i],s).map(q=>q.slice());
    const first=path[0],offset=current?360*Math.round((current[4]-first[4])/360):0;
    for(const q of path)q[4]+=offset;
    // At the entry pose the wire must be above the entire stock cross-section.
    const bottom=(first[1]+first[3])/2-Math.abs(first[3]-first[1])*R/s.span;
    if(bottom<stockSize[2]+s.kerf/2+s.safety)throw Error('Unsafe pass entry height.');
    const safe=[first[0],park,first[2],park,first[4]];
    if(current)add([current[0],park,current[2],park,current[4]],'park');
    add(safe,'index');add(first,'approach');
    blocks.push({kind:'pause',passIndex,cutProgress:progress,action:'inspect',message:'PASS '+(i+1)+' - verify stock, fixture, tension and clear area. Set heat manually only for approved cutting.'});
    for(let j=1;j<path.length;j++){progress=j/(path.length-1);add(path[j],'cut');}
    for(const q of path.slice(0,-1).reverse())add(q,'retrace');
    add(safe,'park');
    blocks.push({kind:'pause',passIndex,cutProgress:1,action:'clear',message:'PASS '+(i+1)+' - disable heat, verify safe temperature, clear offcuts, inspect support.'});
  }
  return {version:2,mode:result.mode,coordinateSystem:'YL/ZL/YR/ZR mm relative to stock bottom; A degrees',stockSize,settings:s,blocks};
}
export function machineTemplate(mode){
  const axes=mode==='sync'?['YL','ZL','A']:KEYS;
  const letters={YL:'X',ZL:'Y',YR:'U',ZR:'V',A:'A'};
  return {machineId:'REPLACE_WITH_MACHINE_ID',calibrationId:'REPLACE_WITH_CALIBRATION_RECORD',calibrated:false,controllerSupportsG93:false,
    axes:axes.map(key=>({key,letter:letters[key],sign:1,offset:0,min:null,max:null,maxPerMinute:null}))};
}
export function validateProfile(plan,p){
  if(!p||typeof p.machineId!=='string'||!p.machineId.trim()||p.machineId.startsWith('REPLACE')||typeof p.calibrationId!=='string'||!p.calibrationId.trim()||p.calibrationId.startsWith('REPLACE')||p.calibrated!==true||p.controllerSupportsG93!==true)throw Error('Enter real machine and calibration IDs; confirm measured calibration and controller G93 support.');
  if(!Array.isArray(p.axes))throw Error('Missing axis mapping.');
  const keys=plan.mode==='sync'?['YL','ZL','A']:KEYS;
  if(p.axes.length!==keys.length||keys.some(k=>!p.axes.some(a=>a.key===k)))throw Error('Axis mapping does not match machine kinematics.');
  const letters=new Set();
  for(const a of p.axes){
    if(!/^[XYZABCUVW]$/.test(a.letter)||letters.has(a.letter)||![1,-1].includes(a.sign)||![a.offset,a.min,a.max,a.maxPerMinute].every(Number.isFinite)||a.min>=a.max||a.maxPerMinute<=0)throw Error('Invalid axis letter, offset, sign, measured limit or feed.');
    letters.add(a.letter);
  }
  const positions=q=>p.axes.map(a=>a.sign*q[KEYS.indexOf(a.key)]+a.offset);
  for(const b of plan.blocks)if(b.q){
    const v=positions(b.q);
    v.forEach((x,i)=>{const a=p.axes[i];if(x<a.min||x>a.max)throw Error('Measured axis limit exceeded: '+a.letter+' '+x.toFixed(3));});
  }
  return positions;
}
export async function planFingerprint(plan,p){
  validateProfile(plan,p);
  if(!globalThis.crypto?.subtle)throw Error('Use HTTPS or localhost for validation fingerprint.');
  const raw=new TextEncoder().encode(JSON.stringify({plan,profile:p}));
  const digest=await crypto.subtle.digest('SHA-256',raw);
  return Array.from(new Uint8Array(digest),x=>x.toString(16).padStart(2,'0')).join('');
}
export function generateGcode(plan,p,{dryRun=true,approval='',fingerprint=''}={}){
  const positions=validateProfile(plan,p);
  if(!dryRun&&(!/^[0-9a-f]{64}$/.test(fingerprint)||approval.trim()!==fingerprint))throw Error('Production export requires exact plan fingerprint and recorded real-machine dry run.');
  const fmt=n=>n.toFixed(4),comment=x=>'('+String(x).replace(/[()\r\n]/g,' ')+')';
  const lines=[comment('3DHWC - '+(dryRun?'DRY RUN ONLY - HEATER PHYSICALLY DISCONNECTED':'OPERATOR-ATTESTED DRY RUN - MANUAL HEATER CONTROL')),comment('Machine '+p.machineId+' calibration '+p.calibrationId),comment('Plan '+fingerprint),'G21','G90','G93'];
  let prev=null;
  for(const b of plan.blocks){
    if(b.kind==='pause'){
      lines.push(comment(dryRun?'DRY RUN: keep heater disconnected. '+b.message.replace('Set heat manually only for approved cutting.',''):b.message),'M0');continue;
    }
    const v=positions(b.q),words=p.axes.map((a,i)=>a.letter+fmt(v[i])).join(' ');
    if(b.kind==='start'){
      lines.push(comment('Before continuing, jog and verify exact starting park pose: '+words),'M0');
      prev=v;continue;
    }
    const minutes=Math.max(b.seconds/60,...v.map((x,i)=>Math.abs(x-prev[i])/p.axes[i].maxPerMinute),1/9999);
    lines.push('G1 '+words+' F'+fmt(1/minutes));prev=v;
  }
  lines.push('G94',comment('Disable heat and inspect machine.'),'M0','M2','');
  return lines.join('\n');
}
