'use strict';
// 浏览器与 Node 单测共用的纯函数，不依赖 DOM。
var QuickStartUtils=(()=>{
  function keyActionTimes(storyboard,leadPreview,duration){
    const limit=Number(duration),candidates=[];
    const add=(at,priority)=>{
      if(Number.isFinite(at)&&at>0&&(!Number.isFinite(limit)||at<limit))candidates.push({at,priority});
    };
    for(const row of storyboard?.rows??[])for(const clip of row.clips??[]){
      if(clip.kind!=='run')continue;
      // 初始匀速/静止只是场景初态；后续动作及定时生成均属于关键时刻。
      const initialCruise=clip.index===0&&['CRUISE','STATIC_WORLD'].includes(clip.motion);
      if(!initialCruise)add(clip.start,0);
    }
    for(const fired of leadPreview?.fired??[])add(fired.at,1);
    candidates.sort((a,b)=>a.at-b.at||a.priority-b.priority);
    const times=[];
    for(const {at} of candidates)if(!times.length||Math.abs(at-times.at(-1))>1e-6)times.push(at);
    return times;
  }
  function nextKeyTime(times,current){
    return times.find(at=>at>current+1e-6)??times[0];
  }
  return {keyActionTimes,nextKeyTime};
})();
