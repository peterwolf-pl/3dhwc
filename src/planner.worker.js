import {plan,splitSuggestions} from './core.js';
self.onmessage=({data:{grid,target,settings,modes}})=>{
  try{
    const results={};
    for(let i=0;i<modes.length;i++){
      const mode=modes[i];
      results[mode]=plan(grid,target,settings,mode,p=>self.postMessage({type:'progress',value:(i+p)/modes.length,mode}));
      results[mode].splits=splitSuggestions(grid,target,results[mode].stock);
    }
    self.postMessage({type:'result',results});
  }catch(e){self.postMessage({type:'error',message:e.message});}
};