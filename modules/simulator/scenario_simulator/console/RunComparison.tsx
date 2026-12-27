import {useEffect,useMemo,useState} from 'react';
import {loadComparison,type Comparison,type Sample} from './comparisonData';
import './runComparison.css';

type Report={counts:Record<string,number>;targets:Record<number,Record<string,number>>};
const fixed=(v:number,n:number)=>Number(v.toFixed(n)).toFixed(n);
const channels=['prediction','obstacles','safety_related_obstacles'];
const eventNames:Record<string,string>={spawn:'生成',fire:'触发',segment_done:'完成',segment_interrupted:'提前打断',line_done:'动作线结束',rearm:'重新等待',enter:'进入'};
const isSegmentEnd=(kind:string)=>kind==='segment_done'||kind==='segment_interrupted';
function Chart({samples,metric,index,seek}:{samples:Sample[];metric:'x'|'y';index:number;seek:(i:number)=>void}){
  const {paths,labels,x}=useMemo(()=>{
    let lo=0,hi=0;
    for(const row of samples)for(const p of [row.expected,row.actual])if(p){lo=Math.min(lo,p[metric]);hi=Math.max(hi,p[metric]);}
    if(hi-lo<1){hi+=.5;lo-=.5;}
    const duration=samples.at(-1)!.t||1;
    const x=(t:number)=>52+636*t/duration;
    const y=(v:number)=>16+112*(hi-v)/(hi-lo);
    const paths=(['expected','actual'] as const).map(key=>{
      let pen=false,last=0,d='';
      for(const s of samples){
        const p=s[key];
        if(p)d+=(pen&&s.t-last<.35?'L':'M')+x(s.t).toFixed(2)+' '+y(p[metric]).toFixed(2)+' ';
        pen=!!p;last=s.t;
      }
      return d;
    });
    const labels=Array.from({length:5},(_,i)=>({v:hi-(hi-lo)*i/4,t:duration*i/4}));
    return {paths,labels,x};
  },[samples,metric]);
  return <svg viewBox="0 0 714 158" role="img" aria-label={metric==='x'?'相对纵距随时间变化':'横向位置随时间变化'}
    onClick={ev=>{
      const rect=ev.currentTarget.getBoundingClientRect(),px=(ev.clientX-rect.left)/rect.width*714;
      seek(samples.reduce((best,s,i)=>Math.abs(x(s.t)-px)<Math.abs(x(samples[best].t)-px)?i:best,0));
    }}>
    {labels.map(({v,t},i)=><g key={i}><path d={'M52 '+(16+i*28)+'H688'} stroke="#dfe8f3"/><text x="44" y={20+i*28} textAnchor="end">{fixed(v,1)}</text><text x={x(t)} y="149" textAnchor="middle">{t.toFixed(1)} s</text></g>)}
    <path d={paths[0]} fill="none" stroke="#b86a12" strokeWidth="2.4" strokeDasharray="6 4"/>
    <path d={paths[1]} fill="none" stroke="#1265d6" strokeWidth="2"/>
    <path d={'M'+x(samples[index].t)+' 11v122'} stroke="#344764" strokeDasharray="3 3"/>
  </svg>;
}

function CompareBody({data,bag}:{data:Comparison;bag?:Report}){
  const [selected,setSelected]=useState(0),[metric,setMetric]=useState<'x'|'y'>('x'),[index,seek]=useState(0);
  const target=data.targets[selected];
  const rows=useMemo(()=>target?data.compare(target.id):[],[target,data]);
  if(!target)return <p>本次没有可对比的目标。</p>;
  const s=rows[index],events=target.lead?[]:data.events.filter(ev=>ev.object_id===target.id-1000000);
  const names=data.names.get(target.id-1000000)??[];
  const missing=names.filter((_,i)=>!events.some(ev=>isSegmentEnd(ev.kind)&&ev.segment_index===i));
  const count=bag?.targets[target.id];
  const meters=(v?:number)=>v==null?'未出现':fixed(v,2)+' m';
  return <>
    <div className="rc-row">
      <select aria-label="对比目标" value={selected} onChange={e=>setSelected(Number(e.target.value))}>{data.targets.map((o,i)=><option key={o.id} value={i}>{o.label} · ID {o.id}</option>)}</select>
      <div>{(['x','y'] as const).map(k=><button key={k} aria-pressed={metric===k} onClick={()=>setMetric(k)}>{k==='x'?'纵向距离':'横向位置'}</button>)}</div>
      <small>{rows.filter(r=>r.actual).length} / {rows.length} 帧观测到目标</small>
    </div>
    <div className="rc-row rc-values">
      <strong>{s.t.toFixed(2)} s</strong><span>编排估算　{meters(s.expected?.[metric])}</span><span>运行真值　{meters(s.actual?.[metric])}</span>
      {s.expected&&s.actual&&<b>差值　{meters(s.actual[metric]-s.expected[metric])}</b>}
    </div>
    <Chart samples={rows} metric={metric} index={index} seek={seek}/>
    <input aria-label="定位运行帧" type="range" min="0" max={rows.length-1} value={index} onChange={e=>seek(Number(e.target.value))}/>
    <p>以自车后轴为原点，前、左为正。估算假定自车保持初速，真值含闭环响应。{data.curved?'弯道路段按局部直道估算。':''}目标缺失或帧间隔达到 0.35 秒时断线。</p>
    {!target.lead&&<div className="rc-events"><strong>引擎事件</strong>
      {!events.length&&' 未记录到该目标的引擎事件'}
      {events.map((ev,i)=><button key={i} onClick={()=>seek(rows.reduce((best,r,j)=>Math.abs(r.t-ev.elapsed_sec)<Math.abs(rows[best].t-ev.elapsed_sec)?j:best,0))}>
        {ev.elapsed_sec.toFixed(2)} s · {isSegmentEnd(ev.kind)?(names[ev.segment_index]||'动作 '+(ev.segment_index+1))+' ':''}{eventNames[ev.kind]??ev.kind}
      </button>)}
    </div>}
    {!target.lead&&missing.length>0&&<p>未记录到完成事件 · {missing.join('、')}。可能仍在执行、未触发或运行已结束。</p>}
    {bag&&<section className="rc-bag"><strong>ebag · ID {target.id}</strong>
      <div>{channels.map(key=><span key={key}>{key}<b>{count?.[key]??0} / {bag.counts[key]} 帧</b>{!bag.counts[key]&&'未读到通道帧'}</span>)}</div>
      {count?.trajectory?<p>含预测轨迹 {count.trajectory} 个时间戳。其中普通障碍物未见同 ID {count.missing_normal} 次，安全障碍物未见同 ID {count.missing_safety} 次，两个障碍物通道均未见 {count.only} 次。</p>:<p>未在 prediction 中找到该 ID 的轨迹点。</p>}
      <small>全包统计，含初始化与收尾。按消息时间戳和 ID 精确匹配，缺失可能与通道筛选或时间差有关。</small>
    </section>}
  </>;
}

export function RunComparison({id,ready}:{id:string;ready:boolean}){
  const [open,toggle]=useState(false),[data,setData]=useState<Comparison>(),[error,fail]=useState('');
  const [bag,setBag]=useState<Report>(),[bagError,bagFail]=useState(''),[check,setCheck]=useState(false);
  const url='/api/case-runs/'+encodeURIComponent(id);
  useEffect(()=>{
    if(!open||data)return;
    const c=new AbortController();
    fail('');
    loadComparison(url,c.signal).then(setData).catch(e=>{if(!c.signal.aborted)fail(e.message);});
    return ()=>c.abort();
  },[open,url,data]);
  useEffect(()=>{
    if(!check)return;
    const c=new AbortController();
    bagFail('');
    fetch(url+'/topic-observations',{signal:c.signal}).then(async r=>{
      const result=await r.json();
      if(!r.ok)throw Error(result.message);
      setBag(result);
    }).catch(e=>{if(!c.signal.aborted)bagFail(e.message);}).finally(()=>setCheck(false));
    return ()=>c.abort();
  },[check,url]);
  return <details className="run-compare" onToggle={e=>toggle(e.currentTarget.open)}>
    <summary>场景核对 · 编排与实际轨迹{ready?' / ebag 通道':''}</summary>
    {open&&(data?<CompareBody data={data} bag={bag}/>:<p>{error||'正在读取本次用例和运行真值…'}</p>)}
    {open&&data&&ready&&!bag&&<button className="rc-check" disabled={check} onClick={()=>setCheck(true)}>{check?'正在核对录包…':'核对 ebag 障碍物通道'}</button>}
    {bagError&&<p role="alert">{bagError}</p>}
  </details>;
}
