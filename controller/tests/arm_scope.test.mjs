import {test} from 'node:test';
import assert from 'node:assert/strict';
import {connectedScope,inScope} from '../static/robot/arm-scope.mjs';
const config={joints:{left_elbow:{port:0,motor_id:3},right_elbow:{port:0,motor_id:8},right_wrist:{port:0,motor_id:9}}};
const state=ids=>({connected:true,nodes:ids.map(id=>({id,port:0,online:true,age_ms:100}))});
test('unmapped nodes never choose an arm or prevent a right-only view',()=>{
 assert.equal(connectedScope(state([8,9,12]),config),'right');
 assert.equal(connectedScope(state([3,12]),config),'left');
 assert.equal(connectedScope(state([3,8,12]),config),'both');
 assert.equal(connectedScope(state([5,10,12]),config),null);
});
test('scope respects configured channel/ID and does not follow offline nodes',()=>{
 const s=state([8,12]);s.nodes[0].port=1;assert.equal(connectedScope(s,config),null);
 s.nodes[0].port=0;s.nodes[0].online=false;assert.equal(connectedScope(s,config),null);
 s.nodes[0].online=true;s.nodes[0].age_ms=1600;assert.equal(connectedScope(s,config),null);
 assert.equal(connectedScope({...state([8]),connected:false},config),null);
 assert.equal(inScope('right_elbow','right'),true);assert.equal(inScope('left_elbow','right'),false);
});
