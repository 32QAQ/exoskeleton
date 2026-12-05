import {test} from 'node:test';
import assert from 'node:assert/strict';
import {LivePose,displayAngle} from '../static/robot/live-state.mjs';
import {armsDownHuman,humanToMotor,motorToHuman,REST_ELBOW} from '../static/robot/follow-mapping.mjs';
import {readFileSync} from 'node:fs';
const config=()=>({joints:{left_elbow:{port:0,motor_id:3,direction:1,ratio:1,zero_motor_deg:null,offset_deg:0,reference_model:null,reference_firmware:null},right_elbow:{port:0,motor_id:8,direction:1,ratio:1,zero_motor_deg:null,offset_deg:0,reference_model:null,reference_firmware:null}}});
const state=(position=0)=>({connected:true,nodes:[{port:0,id:3,online:true,age_ms:10,fault:0,position_deg:position,model:'4530_0',firmware:'0.6.5'}],buses:{0:{fault:0,tx_errors:0,rx_errors:0}}});
test('encoder drives only mapped arm around temporary reference',()=>{
 const p=new LivePose(),c=config();p.update(state(100),c,0);
 const r=p.update(state(130),c,100);assert.ok(Math.abs(r.poses.left_elbow-30)<1e-8);assert.equal(r.poses.right_elbow,undefined);assert.equal(r.rows.left_elbow.reference,'temporary');
});
test('direction, external ratio and reference convert correctly',()=>{
 const p=new LivePose(),c=config();Object.assign(c.joints.left_elbow,{direction:-1,ratio:2,zero_motor_deg:10,offset_deg:5});
 assert.ok(Math.abs(p.update(state(30),c,0).poses.left_elbow+5)<1e-8);
});
test('wire position rollover stays continuous',()=>{
 const p=new LivePose(),c=config();p.update(state(1179.612),c,0);
 assert.ok(Math.abs(p.update(state(-1179.648),c,100).poses.left_elbow-.036)<1e-7);
});
test('stale/disconnected samples hold position and reconnect does not jump',()=>{
 const p=new LivePose(),c=config();p.update(state(10),c,0);p.update(state(40),c,100);
 const stale=state(100);stale.nodes[0].age_ms=600;
 assert.equal(p.update(stale,c,200).rows.left_elbow.valid,false);
 assert.ok(Math.abs(p.update({connected:false},c,300).poses.left_elbow-30)<1e-8);
 assert.ok(Math.abs(p.update(state(500),c,500).poses.left_elbow-30)<1e-8);
 assert.ok(Math.abs(p.update(state(510),c,600).poses.left_elbow-40)<1e-8);
});
test('changed motor identity invalidates saved reference',()=>{
 const p=new LivePose(),c=config();Object.assign(c.joints.left_elbow,{zero_motor_deg:300,reference_model:'3532_0',reference_firmware:'0.6.6'});
 const r=p.update(state(40),c,0);assert.equal(r.rows.left_elbow.reference,'temporary');assert.equal(r.poses.left_elbow,0);
});
test('zeroed encoder maps to straight-down elbow and subsequent flexion',()=>{
 const p=new LivePose(),c=config();Object.assign(c.joints.left_elbow,{zero_motor_deg:0,offset_deg:-REST_ELBOW,reference_pose:'arms_down',reference_status:'verified'});
 const down=p.update(state(0),c,0);
 assert.equal(displayAngle(down.poses.left_elbow,c.joints.left_elbow),0);
 assert.ok(Math.abs(motorToHuman({shoulder_1:0,shoulder_2:0,elbow:down.poses.left_elbow,wrist:0}).elbow)<1e-8);
 const moved=p.update(state(30),c,100);
 assert.ok(Math.abs(displayAngle(moved.poses.left_elbow,c.joints.left_elbow)-30)<1e-8);
 assert.ok(Math.abs(moved.poses.left_elbow+REST_ELBOW-30)<1e-8);
});
test('uncertain hardware zero freezes pose instead of inventing a temporary reference',()=>{
 const p=new LivePose(),c=config();p.update(state(0),c,0);p.update(state(20),c,100);
 c.joints.left_elbow.reference_status='uncertain';
 const r=p.update(state(-100),c,200);assert.equal(r.rows.left_elbow.valid,false);assert.equal(r.rows.left_elbow.reason,'零位结果待核对');assert.ok(Math.abs(r.poses.left_elbow-20)<1e-8);
});
test('straight-down preset aligns actual rig forearms vertically',()=>{
 const rig=JSON.parse(readFileSync(new URL('../static/robot/preview/human_dual_rig.json',import.meta.url)));
 const motor=humanToMotor(armsDownHuman()),theta=-motor.elbow*Math.PI/180;
 for(const arm of ['Left','Right']){
  const [x,y,z]=rig.landmarks[arm].fore_direction;
  assert.ok(Math.abs(x)<1e-10);assert.ok(Math.abs(y*Math.cos(theta)-z*Math.sin(theta)+1)<1e-10);
  assert.ok(Math.abs(y*Math.sin(theta)+z*Math.cos(theta))<1e-10);
 }
});
