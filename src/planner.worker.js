import {finishPockets} from './pockets.js';
import {refine} from './refinement.js';
import {plan,splitSuggestions,splitTarget} from './core.js';

function solveOne(grid,target,settings,mode,progress){
  const base=plan(grid,target,settings,mode,p=>progress(.45*p));
  const refined=refine(grid,target,base,settings,p=>progress(.45+.25*p));
  return finishPockets(grid,target,refined,settings,p=>progress(.70+.30*p),settings.pocketPasses??12);
}
function solveSplit(grid,target,settings,mode,split,progress){
  const parts=splitTarget(grid,target,split),summary=[];
  for(let i=0;i<parts.length;i++){
    const p=parts[i];
    try{
      const r=solveOne(p.grid,p.target,settings,mode,v=>progress((i+v)/parts.length));
      summary.push({size:p.grid.size,metrics:r.metrics,seconds:r.seconds,passes:r.passes.length,loose:r.loose});
    }catch(e){summary.push({size:p.grid.size,error:e.message});}
  }
  progress(1);
  return {parts:summary,feasible:summary.every(p=>!p.error&&!p.loose&&p.metrics?.missing===0),
    excessCm3:summary.every(p=>p.metrics)?summary.reduce((n,p)=>n+p.metrics.excessCm3,0):null,
    seconds:summary.every(p=>p.metrics)?summary.reduce((n,p)=>n+p.seconds,0):null};
}
self.onmessage=({data:{grid,target,settings,modes,split,mode,autoSplits,continueResults}})=>{
  try{
    const progress=(value,mode)=>self.postMessage({type:'progress',value,mode});
    if(continueResults){
      const results={};
      const modes=['sync','independent'];
      for(let i=0;i<modes.length;i++){
        const mode=modes[i];
        results[mode]=finishPockets(grid,target,continueResults[mode],settings,(p,stats)=>progress((i+p)/2,mode+' / pozostały naddatek: '+stats.remaining+' voxeli'),settings.pocketPasses??12);
      }
      if(results.sync.metrics.excess<results.independent.metrics.excess&&!results.sync.loose)
        results.independent={...results.sync,mode:'independent',fallback:true};
      for(const mode of modes)results[mode].splits=splitSuggestions(grid,target,results[mode].stock);
      self.postMessage({type:'result',results});return;
    }
    if(autoSplits){
      // Evaluate the top three heuristic seams with a bounded screening budget.
      // The final selected pair still needs full-budget validation.
      const shortlist=autoSplits.slice(0,3),screen={...settings,maxPasses:Math.min(16,settings.maxPasses),refinementPasses:Math.min(2,settings.refinementPasses),pocketPasses:Math.min(2,settings.pocketPasses??12)};
      const evaluated=[];
      for(let i=0;i<shortlist.length;i++){
        const s=shortlist[i],r=solveSplit(grid,target,screen,mode,s,p=>progress((i+p)/shortlist.length,'split screening'));
        evaluated.push({split:s,result:r});
      }
      const feasible=evaluated.filter(x=>x.result.feasible).sort((a,b)=>a.result.excessCm3-b.result.excessCm3||a.split.seamArea-b.split.seamArea);
      self.postMessage({type:'autoSplitResult',best:feasible[0]||null,evaluated});return;
    }
    if(split){
      const result=solveSplit(grid,target,settings,mode,split,p=>progress(p,'split'));
      self.postMessage({type:'splitResult',result});return;
    }
    const results={};
    for(let i=0;i<modes.length;i++){
      const mode=modes[i];
      results[mode]=solveOne(grid,target,settings,mode,p=>progress((i+p)/modes.length,mode));
    }
    // Independent axes can execute all synchronized trajectories. Keep the
    // better known synchronized solution when the independent search loses.
    const a=results.sync,b=results.independent;
    if(a&&b&&((!a.loose&&b.loose)||(a.loose===b.loose&&a.metrics.excess<b.metrics.excess))){
      results.independent={...a,mode:'independent',fallback:true};
    }
    for(const mode of modes)results[mode].splits=splitSuggestions(grid,target,results[mode].stock);
    self.postMessage({type:'result',results});
  }catch(e){self.postMessage({type:'error',message:e.message});}
};