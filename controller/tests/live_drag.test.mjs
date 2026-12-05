import {test} from 'node:test';
import assert from 'node:assert/strict';
import {LiveDrag} from '../static/robot/live-drag.mjs';
import {setImmediate as flush} from 'node:timers/promises';

function rig(){
  const calls=[],messages=[],owner='live-drag-test-owner';
  const state={connected:true,allow_control:true,demo:false,nodes:[6,7,8,9,12].map(id=>({id,port:0,online:true,age_ms:10,velocity_rpm:0})),free_drag:{owner:null,motors:{},active:[]}};
  const action=async req=>{
    calls.push(req);
    if(req.op==='visualization_drag_start'){
      const targets=[6,7,8,9].map(id=>({port:0,id}));
      state.free_drag.owner=owner;state.free_drag.active=targets.map(t=>({...t,follow:true}));
      return {targets};
    }
    if(req.op==='control_release'){state.free_drag.owner=null;state.free_drag.active=[];}
    if(req.op==='stop')state.free_drag.active=state.free_drag.active.filter(c=>c.id!==req.id);
    return {};
  };
  return {calls,messages,state,drag:new LiveDrag(action,m=>messages.push(m),owner)};
}

test('real mode starts once, heartbeats, and per-axis or external stops never restart',async()=>{
  const r=rig();await r.drag.sync(r.state,'right');await r.drag.sync(r.state,'right');
  assert.equal(r.calls.filter(r=>r.op==='visualization_drag_start').length,1);
  assert.equal(r.calls.at(-1).op,'control_heartbeat');
  await r.drag.stopAxis(0,8);await r.drag.sync(r.state,'right');
  assert.equal(r.calls.filter(r=>r.op==='visualization_drag_start').length,1);
  r.state.free_drag.active=[];await r.drag.sync(r.state,'right');await r.drag.sync(r.state,'right');
  assert.equal(r.drag.enabled,false);
  r.drag.resume();await r.drag.sync(r.state,'right');
  assert.equal(r.calls.filter(r=>r.op==='visualization_drag_start').length,2);
});

test('offline, calibration and page exit release; scope change starts a new set',async()=>{
  const r=rig();await r.drag.sync(r.state,'right');await r.drag.pause('校准暂停');
  await r.drag.sync(r.state,'right');assert.equal(r.state.free_drag.active.length,0);
  assert.equal(r.calls.at(-1).op,'control_release');
  r.drag.resume();await r.drag.sync(r.state,'right');await r.drag.sync(r.state,'both');
  assert.deepEqual(r.calls.slice(-2).map(c=>c.op),['control_release','visualization_drag_start']);
  await r.drag.leave();assert.equal(r.calls.at(-1).op,'control_release');
});

test('stop while start is in flight releases its result',async()=>{
  const r=rig();let finish;
  r.drag.action=async req=>{r.calls.push(req);if(req.op==='visualization_drag_start')return new Promise(resolve=>finish=resolve);return {};};
  const sync=r.drag.sync(r.state,'right');await flush();
  const pause=r.drag.pause();finish({targets:[{port:0,id:6}]});await sync;await pause;
  assert.equal(r.calls.at(-1).op,'control_release');assert.equal(r.drag.enabled,false);
});

test('disconnected, demo, moving and failed starts do not keep retrying',async()=>{
  const r=rig();r.state.demo=true;await r.drag.sync(r.state,'right');assert.equal(r.calls.length,0);
  r.state.demo=false;r.state.nodes[0].velocity_rpm=1;await r.drag.sync(r.state,'right');assert.equal(r.calls.length,0);
  r.state.nodes[0].velocity_rpm=0;r.drag.action=async()=>{throw Error('型号不匹配');};
  await r.drag.sync(r.state,'right');assert.equal(r.drag.enabled,false);assert.match(r.messages.at(-1),/型号不匹配/);
});
