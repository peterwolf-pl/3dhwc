import {refine} from './refinement.js';
import {plan,splitSuggestions,validateSplit} from './core.js';
self.onmessage=({data:{grid,target,settings,modes,split,mode}})=>{
  try{
    if(split){
      const result=validateSplit(grid,target,settings,mode,split,p=>self.postMessage({type:'progress',value:p,mode:'split'}));
      self.postMessage({type:'splitResult',result});return;
    }
    const results={};
    for(let i=0;i<modes.length;i++){
      const mode=modes[i];
      const base=plan(grid,target,settings,mode,p=>self.postMessage({type:'progress',value:(i+.65*p)/modes.length,mode}));
      results[mode]=refine(grid,target,base,settings,p=>self.postMessage({type:'progress',value:(i+.65+.35*p)/modes.length,mode:mode+' / refinement'}));
    }
    // Independent axes can execute every synchronized path. Never discard a
    // better known synchronized solution merely because the search is greedy.
    const a=results.sync,b=results.independent;
    if(a&&b&&((!a.loose&&b.loose)||(a.loose===b.loose&&a.metrics.excess<b.metrics.excess))){
      results.independent={...a,mode:'independent',fallback:true};
    }
    for(const mode of modes)results[mode].splits=splitSuggestions(grid,target,results[mode].stock);
    self.postMessage({type:'result',results});
  }catch(e){self.postMessage({type:'error',message:e.message});}
};