// 直道外侧车道渐变。横坐标以道路起点为零，横向以自车初始车道为零。
export function transitionError(e) {
  const t = e.lane_transition;
  if (t === undefined) return '';
  if (!t || e.road !== 'straight' || !['left','right'].includes(t.side)) return '车道渐变仅支持直道左侧或右侧';
  if (!Number.isFinite(t.start_m) || t.start_m < 5 || !Number.isFinite(t.length_m) || t.length_m < 10) return '起点距离至少 5 m，渐变长度至少 10 m';
  if (t.start_m + e.ego_s_m + t.length_m > e.road_length_m - 5) return '渐变后至少保留 5 m 道路，请调整起点、长度或道路总长';
  if (t.end_width_m === 0) return e.lane_count < 2 ? '单车道不能消失' : '';
  if (!Number.isFinite(t.end_width_m) || t.end_width_m < 2 || t.end_width_m >= e.lane_width_m) return '收窄后宽度需至少 2 m 且小于原车道宽度';
  return '';
}

export function transitionMap(e) {
  const error = transitionError(e);
  if (error) throw new Error(error);
  const t = e.lane_transition;
  const start = e.ego_s_m + t.start_m, end = start + t.length_m;
  const left = t.side === 'left', outer = left ? e.lane_count : 0;
  const line = [];
  // 在渐变终点切分 lanelet，消失车道不生成下游段。
  for (const [section,from,to] of [[0,0,end],[1,end,e.road_length_m]]) {
    const xs = [from];
    for (let x=from+2; x<to; x+=2) xs.push(x);
    if (!section && !xs.includes(start)) xs.push(start);
    xs.push(to);
    xs.sort((a,b)=>a-b);
    const boundaries = Array.from({length:e.lane_count+1},(_,i) => xs.map(x => {
      const u = Math.min(1,Math.max(0,(x-start)/t.length_m));
      const inset = (e.lane_width_m-t.end_width_m)*u*u*(3-2*u);
      return {x:x-e.ego_s_m, y:(i-e.ego_lane+0.5)*e.lane_width_m + (i===outer ? (left?-inset:inset) : 0)};
    }));
    for (let i=1; i<=e.lane_count; i++) {
      if (section && !t.end_width_m && i===(left?e.lane_count:1)) continue;
      const id=1000+section*100+i, l=boundaries[i], r=boundaries[i-1];
      line.push({id,kind:'left',point:l},{id,kind:'right',point:r},
        {id,kind:'center',point:l.map(({x,y},j)=>({x,y:(y+r[j].y)/2}))});
    }
  }
  return {line,lane_width:e.lane_width_m};
}

// 共用节点和边界，保留左右邻接和继续通行车道的前后继关系。
export function transitionOsm(e) {
  const nodes=new Map(), ways=new Map(), lanes=new Map();
  const xml=['<?xml version="1.0"?>','<osm version="0.6" generator="lanelet2">'];
  for (const {id,kind,point} of transitionMap(e).line) {
    if (kind==='center') continue;
    if (!ways.has(point)) ways.set(point,200000+ways.size);
    if (!lanes.has(id)) lanes.set(id,[]);
    lanes.get(id).push([kind,ways.get(point)]);
  }
  const refs = [];
  for (const [points,id] of ways) {
    refs.push(`<way id="${id}" visible="true" version="1">`);
    for (const p of points) {
      const x=(p.x+e.ego_s_m).toFixed(6), y=p.y.toFixed(6), key=x+','+y;
      if (!nodes.has(key)) {
        const n=300000+nodes.size;
        nodes.set(key,n);
        xml.push(`<node id="${n}" visible="true" version="1" lat="0" lon="0"><tag k="ele" v="0"/><tag k="local_x" v="${x}"/><tag k="local_y" v="${y}"/></node>`);
      }
      refs.push(`<nd ref="${nodes.get(key)}"/>`);
    }
    refs.push('</way>');
  }
  xml.push(refs.join('\n'));
  for (const [id,sides] of lanes) {
    xml.push(`<relation id="${id}" visible="true" version="1">`);
    for (const [role,ref] of sides) xml.push(`<member type="way" role="${role}" ref="${ref}"/>`);
    xml.push('<tag k="subtype" v="road"/><tag k="type" v="lanelet"/></relation>');
  }
  return xml.join('\n')+'\n</osm>\n';
}
