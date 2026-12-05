import assert from 'node:assert/strict';
import {readFile,writeFile} from 'node:fs/promises';
import * as THREE from '../vendor/three.module.js';
import {REST_ELBOW,HUMAN_LIMITS,restHuman,humanToMotor,motorToHuman} from '../follow-mapping.mjs';
const output={purpose:'Illustrative bidirectional human/exoskeleton viewer, not dynamics',mappingSamples:0,rigs:[]};
const close=(a,b,t=1e-6)=>assert.ok(Math.abs(a-b)<t,a+' != '+b);
for(const key of Object.keys(HUMAN_LIMITS)){
 const [min,max]=HUMAN_LIMITS[key];
 for(const value of [min,(2*min+max)/3,(min+2*max)/3,max]){
  const h={...restHuman(),[key]:value},back=motorToHuman(humanToMotor(h));
  for(const k of Object.keys(h))close(back[k],h[k],1e-10);
  output.mappingSamples++;
 }
}
assert.deepEqual(humanToMotor(restHuman()),{shoulder_1:-0,shoulder_2:-0,elbow:0,wrist:0});
close(motorToHuman({shoulder_1:-25,shoulder_2:-30,elbow:35,wrist:-30}).elbow,REST_ELBOW+35);
for(const mode of ['single','dual']){
 const meta=JSON.parse(await readFile(new URL('../preview/human_'+mode+'_rig.json',import.meta.url),'utf8'));
 const bytes=await readFile(new URL('../preview/'+meta.binary,import.meta.url));
 const buffer=bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.byteLength);
 const geometry=new THREE.BufferGeometry(),types={float32:Float32Array,uint16:Uint16Array,uint32:Uint32Array};
 for(const [key,info] of Object.entries(meta.attributes)){
  const attribute=new THREE.BufferAttribute(new types[info.dtype](buffer,info.offset,info.count),info.itemSize);
  if(key==='index')geometry.setIndex(attribute);else geometry.setAttribute(key,attribute);
 }
 const mesh=new THREE.SkinnedMesh(geometry,new THREE.MeshBasicMaterial());
 const bones=meta.bones.map(info=>{const bone=new THREE.Bone();bone.name=info.name;bone.position.fromArray(info.position);return bone;});
 meta.bones.forEach((info,i)=>{if(info.parent<0)mesh.add(bones[i]);else bones[info.parent].add(bones[i]);});
 mesh.updateMatrixWorld(true);const skeleton=new THREE.Skeleton(bones);mesh.bind(skeleton);skeleton.update();
 const attr=geometry.attributes.position,rest=Array.from({length:attr.count},(_,i)=>new THREE.Vector3().fromBufferAttribute(attr,i));
 let maxRestError=0;for(let i=0;i<rest.length;i++)maxRestError=Math.max(maxRestError,mesh.applyBoneTransform(i,rest[i].clone()).distanceTo(rest[i]));
 assert.ok(maxRestError<1e-6);
 const cases=[];
 for(const side of mode==='single'?['left']:['left','right']){
  for(const segment of ['upper','forearm','hand']){
   const bone=bones.find(b=>b.name===side+'_'+segment);
   bone.quaternion.setFromAxisAngle(new THREE.Vector3(segment==='upper'?0:1,0,segment==='upper'?1:0),.45);
   mesh.updateMatrixWorld(true);skeleton.update();
   let moved=0,maxMove=0,otherSideMove=0,midlineMove=0;
   for(let i=0;i<rest.length;i++){
    const distance=mesh.applyBoneTransform(i,rest[i].clone()).distanceTo(rest[i]);
    if(distance>1e-5)moved++;maxMove=Math.max(maxMove,distance);
    if((side==='left'?rest[i].x<-.001:rest[i].x>.001))otherSideMove=Math.max(otherSideMove,distance);
    if(Math.abs(rest[i].x)<1e-6)midlineMove=Math.max(midlineMove,distance);
   }
   assert.ok(moved>30&&maxMove>.005,side+' '+segment+' did not deform');
   assert.ok(otherSideMove<1e-6&&midlineMove<1e-6,'Cross-arm deformation');
   cases.push({side,segment,movedVertices:moved,maxDisplacementM:maxMove,oppositeSideDisplacementM:otherSideMove,midlineDisplacementM:midlineMove});
   bone.quaternion.identity();mesh.updateMatrixWorld(true);skeleton.update();
  }
 }
 output.rigs.push({mode,vertices:rest.length,maxRestErrorM:maxRestError,cases});
}
output.passed=true;
await writeFile(new URL('./human_follow_validation.json',import.meta.url),JSON.stringify(output,null,2));
console.log(JSON.stringify({passed:true,mappingSamples:output.mappingSamples,rigs:output.rigs.map(r=>({mode:r.mode,vertices:r.vertices,motionCases:r.cases.length,maxRestErrorM:r.maxRestErrorM}))},null,2));
