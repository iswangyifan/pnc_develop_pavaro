import test from 'node:test';
import assert from 'node:assert/strict';
import {transitionError,transitionMap,transitionOsm} from './lane-transition.mjs';

const road = {road:'straight',road_length_m:500,ego_lane:2,ego_s_m:50,lane_count:3,lane_width_m:3.75};
const change = {side:'right',start_m:60,length_m:50,end_width_m:0};
for(const side of ['left','right']) for(const width of [0,2.8]){
  test(`${side} 末端宽度 ${width} m：上下游车道与地图边界一致`,()=>{
    const env={...road,lane_transition:{...change,side,end_width_m:width}};
    const {line}=transitionMap(env);
    const id=side==='left'?1003:1001;
    const edge=kind=>line.find(l=>l.kind===kind&&l.id===id).point;
    const left=edge('left'),right=edge('right');
    assert.equal(left[0].x,-50);
    assert.equal(left.at(-1).x,110);
    assert.equal(left[0].y-right[0].y,3.75);
    assert.ok(Math.abs(left.at(-1).y-right.at(-1).y-width)<1e-6);
    assert.equal(line.some(l=>l.id===id+100),width!==0);
    const osm=transitionOsm(env);
    assert.equal((osm.match(/<relation /g)||[]).length,width?6:5);
    assert.equal((osm.match(/<way /g)||[]).length,width?8:7);
    assert.doesNotMatch(osm,/NaN|Infinity/);
  });
}
test('拒绝越界、无效宽度、非直道以及删除唯一车道',()=>{
  for (const patch of [{start_m:-1},{length_m:500},{end_width_m:4},{side:'middle'}])
    assert.ok(transitionError({...road,lane_transition:{...change,...patch}}));
  assert.ok(transitionError({...road,lane_transition:change,lane_count:1}));
  assert.ok(transitionError({...road,lane_transition:change,road:'curve'}));
  assert.equal(transitionError(road),'');
});
