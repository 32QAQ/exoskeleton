import {test} from 'node:test';
import assert from 'node:assert/strict';
import {setImmediate as flush} from 'node:timers/promises';
import {initLive} from '../static/robot/live-ui.mjs';
import {REST_ELBOW} from '../static/robot/follow-mapping.mjs';

async function page(t,ids=[1,2,3,4],autoDrag=false){
  const elements=new Map(),writes=[];let nextPoll,angles={},previewed=false,scope='left',manual=false;
  const make=()=>({value:'',checked:false,disabled:false,hidden:false,textContent:'',children:[],
    classList:{toggle(){}},append(...items){this.children.push(...items);},replaceChildren(...items){this.children=items;},setAttribute(){},addEventListener(){},reportValidity(){return true;}});
  const $=id=>{if(!elements.has(id))elements.set(id,make());return elements.get(id);};
  $('calibration-scope').value='left';
  let config={version:1,joints:{}};
  const names=['shoulder_1','shoulder_2','elbow','wrist'];
  for(const [side,start] of [['left',1],['right',6]])for(const [index,joint] of names.entries())
    config.joints[side+'_'+joint]={port:0,motor_id:start+index,direction:1,ratio:1,zero_motor_deg:null,offset_deg:0,reference_model:null,reference_firmware:null,reference_pose:null,reference_status:null};
  let revision='before',report=null;
  const state={connected:true,demo:false,allow_control:true,nodes:ids.map(id=>({id,port:0,model:'4530_0',firmware:'0.6.5',online:true,age_ms:5,position_deg:30,velocity_rpm:0,fault:0})),buses:{0:{fault:0,tx_errors:0,rx_errors:0}},motion:{active:[]},free_drag:{active:[]}};
  if(autoDrag)state.free_drag.motors={};
  t.mock.method(globalThis,'setTimeout',(fn,ms)=>{if(ms===120)nextPoll=fn;return 0;});
  t.mock.method(globalThis,'clearTimeout',()=>{});
  t.mock.method(globalThis,'fetch',async(url,options)=>{
    let data;
    if(url==='/api/state')data={...state,visualization_revision:revision};
    else if(url==='/api/visualization')data={config,revision,last_calibration:report};
    else if(url==='/api/session')data={token:'test'};
    else{
      const req=JSON.parse(options.body);writes.push(req);
      if(['visualization_drag_start','control_release','control_heartbeat','stop'].includes(req.op)){
        let targets=[];
        if(req.op==='visualization_drag_start'){
          targets=ids.filter(id=>id!==12).map(id=>({port:0,id}));state.free_drag.owner=req.owner;
          state.free_drag.active=targets.map(t=>({...t,follow:true}));
        }
        if(req.op==='control_release'){state.free_drag.active=[];state.free_drag.owner=null;}
        return {ok:true,json:async()=>({ok:true,result:{targets,message:'减阻'}})};
      }
      if(req.op==='visualization_reference')return {ok:true,json:async()=>({ok:true,result:{config,revision,last_calibration:report,skipped:[],message:'参考已记录'}})};
      assert.equal(req.op,'visualization_calibrate_zero');assert.equal(req.confirmed,true);
      config=structuredClone(config);revision='after';
      for(const [name,map] of Object.entries(config.joints))if(name.startsWith('left_'))Object.assign(map,{zero_motor_deg:0,offset_deg:name.endsWith('elbow')?-REST_ELBOW:0,reference_pose:'arms_down',reference_status:'verified'});
      state.nodes.forEach(n=>n.position_deg=0);
      report={complete:true,message:'校准完成',results:state.nodes.map(n=>({port:0,id:n.id,zero_verified:true,save_verified:true,status:'saved'}))};
      data={ok:true,result:{config,revision,last_calibration:report,complete:true,message:'校准完成'}};
    }
    return {ok:true,json:async()=>structuredClone(data)};
  });
  const oldDocument=globalThis.document,oldListener=globalThis.addEventListener;
  globalThis.document={getElementById:$,createElement:make};globalThis.addEventListener=()=>{};
  t.after(()=>{globalThis.document=oldDocument;globalThis.addEventListener=oldListener;});
  await initLive({getScope:()=>scope,async autoSelect(next){if(!manual&&next)scope=next;},async selectScope(next){manual=true;scope=next;},setLive(){},setAngles(v){angles=v;},showCalibrationPose(){previewed=true;}});
  await flush();
  return {$,writes,state,get scope(){return scope;},get angles(){return angles;},get previewed(){return previewed;},poll:()=>nextPoll()};
}

test('preview never writes; confirmed zero aligns model and resets confirmation',async t=>{
  const p=await page(t);
  p.$('preview-calibration').onclick();assert.equal(p.previewed,true);assert.equal(p.writes.length,0);
  assert.equal(p.$('calibrate-zero').disabled,true);
  p.$('calibration-confirm').checked=true;p.$('calibration-confirm').onchange();
  assert.equal(p.$('calibrate-zero').disabled,false);
  await p.$('calibrate-zero').onclick();await p.poll();
  assert.deepEqual(p.writes.map(r=>[r.op,r.scope,r.pose]),[['visualization_calibrate_zero','left','arms_down']]);
  assert.ok(Math.abs(p.angles.left_elbow+REST_ELBOW)<1e-8);
  assert.equal(p.$('calibration-confirm').checked,false);assert.equal(p.$('calibrate-zero').disabled,true);
  assert.equal(p.$('live-joints').children[2].children[1].textContent,'0.0°');
  assert.equal(p.$('calibration-results').children.length,5);
});

test('missing right arm stays disabled and switching scope clears posture confirmation',async t=>{
  const p=await page(t);
  p.$('calibration-confirm').checked=true;p.$('calibration-confirm').onchange();
  p.$('calibration-scope').value='right';p.$('calibration-scope').onchange();
  assert.equal(p.$('calibration-confirm').checked,false);
  p.$('calibration-confirm').checked=true;p.$('calibration-confirm').onchange();
  assert.equal(p.$('calibrate-zero').disabled,true);assert.match(p.$('calibration-status').textContent,/ID 6/);
  assert.equal(p.writes.length,0);
});

test('right-only connection selects right model, reports four axes and ignores ID 12',async t=>{
  const p=await page(t,[6,7,8,9,12]);
  assert.equal(p.scope,'right');assert.equal(p.$('calibration-scope').value,'right');
  assert.equal(p.$('connection-status').textContent,'右臂实机跟随 · 4/4 轴有效');
  assert.equal(p.$('live-scope').textContent,'右臂映射：ID 6 / ID 7 / ID 8 / ID 9');
  p.state.nodes.find(n=>n.id===8).position_deg=50;await p.poll();
  assert.ok(Math.abs(p.angles.right_elbow-20)<1e-8);assert.equal(p.angles.left_elbow,0);
  p.state.nodes.find(n=>n.id===12).position_deg=-300;await p.poll();
  assert.ok(Math.abs(p.angles.right_elbow-20)<1e-8);
  await p.$('capture-reference').onclick();
  assert.deepEqual(p.writes[0].joints,['right_shoulder_1','right_shoulder_2','right_elbow','right_wrist']);
});

test('real page starts right preset, calibration releases first and stays paused',async t=>{
  const p=await page(t,[6,7,8,9,12],true);
  assert.equal(p.writes[0].op,'visualization_drag_start');assert.equal(p.writes[0].scope,'right');
  await p.poll();assert.match(p.$('live-drag-status').textContent,/6 \/ 7 \/ 8 \/ 9/);
  p.$('calibration-confirm').checked=true;p.$('calibration-confirm').onchange();
  assert.equal(p.$('calibrate-zero').disabled,false);
  await p.$('calibrate-zero').onclick();await p.poll();await p.poll();
  const ops=p.writes.map(r=>r.op),cal=ops.indexOf('visualization_calibrate_zero');
  assert.equal(ops[cal-1],'control_release');
  assert.equal(ops.filter(op=>op==='visualization_drag_start').length,1);
  assert.match(p.$('live-drag-status').textContent,/校准完成/);
});
