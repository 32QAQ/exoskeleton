import assert from 'node:assert/strict';
import {LivePose,JOINTS,PERIOD_DEG} from '../live-pose.mjs';
import {motorToHuman,REST_ELBOW} from '../follow-mapping.mjs';
const close=(a,b)=>assert.ok(Math.abs(a-b)<1e-8,`${a} != ${b}`);
function packet(){
 const config={joints:{}},nodes=[];
 for(const [side,ids,direction] of [['left',[1,2,3,4],-1],['right',[6,7,8,9],1]])JOINTS.forEach((key,i)=>{
  config.joints[side+'_'+key]={port:0,motor_id:ids[i],direction,ratio:1,zero_motor_deg:0,offset_deg:key==='elbow'?-REST_ELBOW:0,reference_status:'verified',reference_model:'motor',reference_firmware:'1'};
  nodes.push({port:0,id:ids[i],position_deg:0,online:true,age_ms:20,fault:0,model:'motor',firmware:'1'});
 });
 return {source:'local',state:{app:'hightorque-console',backend:'socketcan',demo:false,connected:true,visualization_revision:'a',nodes,buses:{0:{fault:0,tx_errors:0,rx_errors:0}}},visualization:{revision:'a',config}};
}
const data=packet(),tracker=new LivePose();let result=tracker.update(data,10,0);
assert.equal(Object.keys(result.poses).length,8);
close(motorToHuman({shoulder_1:0,shoulder_2:0,elbow:result.poses.left_elbow,wrist:0}).elbow,0);
data.state.nodes[0].position_deg=30;data.state.nodes[4].position_deg=30;
result=tracker.update(data,10,100);close(result.poses.left_shoulder_1,-30);close(result.poses.right_shoulder_1,30);
data.state.nodes[0].age_ms=491;result=tracker.update(data,10,200);
assert.equal(Object.keys(result.poses).filter(n=>n.startsWith('left_')).length,0);assert.equal(Object.keys(result.poses).length,4);
data.state.nodes[0].age_ms=20;data.state.nodes[0].position_deg=80;result=tracker.update(data,10,300);close(result.poses.left_shoulder_1,-80);
for(const corrupt of [d=>d.state.nodes[0].fault=1,d=>d.state.nodes[0].position_deg=null,d=>d.visualization.config.joints.left_shoulder_1.ratio=0,d=>d.visualization.config.joints.left_shoulder_1.reference_status='uncertain',d=>d.state.nodes[0].firmware='2',d=>d.state.nodes.push({...d.state.nodes[0]})]){
 const d=packet();corrupt(d);assert.equal(Object.keys(new LivePose().update(d).poses).length,4);
}
for(const corrupt of [d=>d.state.connected=false,d=>d.state.buses[0].tx_errors=1]){const d=packet();corrupt(d);assert.equal(Object.keys(new LivePose().update(d).poses).length,0);}
for(const corrupt of [d=>d.state.demo=true,d=>d.visualization.revision='changed',d=>d.visualization.config_error='invalid']){const d=packet();corrupt(d);assert.throws(()=>new LivePose().update(d));}
const wrap=packet(),t=new LivePose();wrap.state.nodes[0].position_deg=PERIOD_DEG/2-1;
const before=t.update(wrap,0,0).poses.left_shoulder_1;wrap.state.nodes[0].position_deg=-PERIOD_DEG/2+1;
assert.ok(Math.abs(t.update(wrap,0,100).poses.left_shoulder_1-before+2)<1e-7);
wrap.visualization.revision=wrap.state.visualization_revision='b';wrap.state.nodes[0].position_deg=0;
close(t.update(wrap,0,200).poses.left_shoulder_1,0);
console.log('PASS: 8-axis mapping, arms-down pose, opposite directions, wrap, stale/fault freeze, recovery, reference and identity validation.');
