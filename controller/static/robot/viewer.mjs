import * as THREE from './vendor/three.module.js';
import {OrbitControls} from './vendor/controls/OrbitControls.js';
import {STLLoader} from './vendor/STLLoader.js';
import {REST_ELBOW,HUMAN_LIMITS,MOTOR_LIMITS,restHuman,armsDownHuman,humanToMotor,motorToHuman,clamp} from './follow-mapping.mjs';

import {initLive} from './live-ui.mjs';
import {inScope,scopeLabel} from './arm-scope.mjs';

const $=s=>document.querySelector(s);
const renderer=new THREE.WebGLRenderer({antialias:true});
renderer.setPixelRatio(Math.min(devicePixelRatio,2));
renderer.setClearColor(0xedf2f7);
renderer.outputColorSpace=THREE.SRGBColorSpace;
renderer.toneMapping=THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure=1.05;
$('#view').append(renderer.domElement);
const scene=new THREE.Scene(),camera=new THREE.PerspectiveCamera(34,1,.01,30);
const controls=new OrbitControls(camera,renderer.domElement);
controls.enableDamping=true;controls.minDistance=.15;controls.maxDistance=5;
scene.add(new THREE.HemisphereLight(0xffffff,0x77838d,1.7));
for(const [xyz,intensity] of [[[1,3,3],2.7],[[-2,1,1],1.1],[[1,2,-2],1.6]]){
 const light=new THREE.DirectionalLight(0xffffff,intensity);light.position.set(...xyz);scene.add(light);
}
const stl=new STLLoader(),geometryCache=new Map(),models=new Map(),pendingModels=new Map();
const states={left:{human:restHuman(),slide:0,auto:false},right:{human:restHuman(),slide:0,auto:false}};
let mode='single',side='left',drive='motor',liveMode=true,current=null,serial=0,loading=true,uiRows=[],slideRow=null;
const armScope=()=>mode==='dual'?'both':mode==='right'?'right':'left';
const radians=THREE.MathUtils.degToRad;
const nums=(s,def='0 0 0')=>(s||def).trim().split(/\s+/).map(Number);
const X=new THREE.Vector3(1,0,0),Z=new THREE.Vector3(0,0,1);
const humanLabels={abduction:'肩 · 外展',forward:'肩 · 前抬',elbow:'肘 · 弯曲',wrist:'腕 · 屈伸'};
const motorLabels={shoulder_1:'肩关节 J1',shoulder_2:'肩关节 J2',elbow:'肘关节 J3',wrist:'腕关节 J4'};
const fmt=x=>(Math.abs(x)<.05?0:x).toFixed(1);
async function fetchOK(url){const response=await fetch(url);if(!response.ok)throw Error(url+' · HTTP '+response.status);return response;}
function getGeometry(url){if(!geometryCache.has(url))geometryCache.set(url,stl.loadAsync(url));return geometryCache.get(url);}

async function loadHuman(which){
 const metadata=await (await fetchOK('./preview/human_'+which+'_rig.json')).json();
 if(Math.abs(metadata.rest_elbow_deg-REST_ELBOW)>1e-5)throw Error('人体零位不一致');
 const buffer=await (await fetchOK('./preview/'+metadata.binary)).arrayBuffer();
 const geometry=new THREE.BufferGeometry(),types={float32:Float32Array,uint16:Uint16Array,uint32:Uint32Array};
 for(const [key,info] of Object.entries(metadata.attributes)){
  const attribute=new THREE.BufferAttribute(new types[info.dtype](buffer,info.offset,info.count),info.itemSize);
  if(key==='index')geometry.setIndex(attribute);else geometry.setAttribute(key,attribute);
 }
 const bones=metadata.bones.map(info=>{const b=new THREE.Bone();b.name=info.name;b.position.fromArray(info.position);return b;});
 const human=new THREE.SkinnedMesh(geometry,new THREE.MeshStandardMaterial({color:geometry.hasAttribute('color')?0xffffff:0xbccad0,vertexColors:geometry.hasAttribute('color'),roughness:.87,metalness:0}));
 for(let i=0;i<bones.length;i++){const parent=metadata.bones[i].parent;if(parent<0)human.add(bones[i]);else bones[parent].add(bones[i]);}
 human.updateMatrixWorld(true);
 const skeleton=new THREE.Skeleton(bones);human.bind(skeleton);human.frustumCulled=false;
 return {mesh:human,bones:Object.fromEntries(bones.map(b=>[b.name,b])),skeleton,metadata};
}
async function buildModel(which){
 const xml=await (await fetchOK('./'+(which==='single'?'single_arm':'dual_arm')+'_180.urdf')).text();
 const doc=new DOMParser().parseFromString(xml,'application/xml');if(doc.querySelector('parsererror'))throw Error('URDF XML 无法解析');
 const root=new THREE.Group(),basis=new THREE.Group();root.add(basis);
 basis.applyMatrix4(new THREE.Matrix4().set(0,1,0,0,0,0,1,0,1,0,0,0,0,0,0,1));
 const links={},joints={},arrows=[],tasks=[];let meshCount=0;
 for(const le of doc.querySelectorAll('robot > link')){
  const group=new THREE.Group();group.name=le.getAttribute('name');links[group.name]=group;
  for(const v of le.querySelectorAll(':scope > visual')){
   const me=v.querySelector('geometry > mesh'),origin=v.querySelector('origin'),rgba=nums(v.querySelector('color')?.getAttribute('rgba'),'0.2 0.4 0.5 1');
   tasks.push(getGeometry(new URL(me.getAttribute('filename'),location.href).href).then(geometry=>{
    const color=new THREE.Color().setRGB(...rgba.slice(0,3),THREE.SRGBColorSpace);
    const mesh=new THREE.Mesh(geometry,new THREE.MeshStandardMaterial({color,roughness:.62,metalness:.1}));
    mesh.position.fromArray(nums(origin?.getAttribute('xyz')));
    const r=nums(origin?.getAttribute('rpy'));mesh.rotation.set(r[0],r[1],r[2],'ZYX');
    mesh.scale.fromArray(nums(me.getAttribute('scale'),'1 1 1'));group.add(mesh);meshCount++;
   }));
  }
 }
 basis.add(links.base_link);
 for(const el of doc.querySelectorAll('robot > joint')){
  const type=el.getAttribute('type'),name=el.getAttribute('name'),origin=el.querySelector('origin');
  const axis=new THREE.Vector3(...nums(el.querySelector('axis')?.getAttribute('xyz'),'0 0 1')).normalize();
  const anchor=new THREE.Group(),motion=new THREE.Group();anchor.position.fromArray(nums(origin?.getAttribute('xyz')));
  const r=nums(origin?.getAttribute('rpy'));anchor.rotation.set(r[0],r[1],r[2],'ZYX');anchor.add(motion);
  links[el.querySelector('parent').getAttribute('link')].add(anchor);
  motion.add(links[el.querySelector('child').getAttribute('link')]);
  joints[name]={name,type,axis,anchor,motion,value:0};
  if(type!=='fixed'){
   const arrow=new THREE.ArrowHelper(axis,new THREE.Vector3(),.065,type==='prismatic'?0xf28d31:0xae4383,.015,.008);
   anchor.add(arrow);arrows.push(arrow);arrow.visible=$('#axes').checked;
  }
 }
 const rig=await loadHuman(which);await Promise.all(tasks);
 root.add(rig.mesh);rig.mesh.visible=$('#human').checked;root.updateMatrixWorld(true);
 const cuff={};
 for(const s of which==='single'?['left']:['left','right']){
  const offset=new THREE.Vector3(0,s==='left'?-.0754:.0754,0);
  cuff[s]={offset,rest:links[s+'_upper_arm'].localToWorld(offset.clone()),bindInverse:rig.bones[s+'_upper'].matrixWorld.clone().invert()};
 }
 root.visible=false;scene.add(root);
 const model={root,basis,links,joints,arrows,human:rig.mesh,rig,cuff,meshCount,mode:which};
 models.set(which,model);return model;
}
function loadModel(which){
 if(models.has(which))return Promise.resolve(models.get(which));
 if(!pendingModels.has(which))pendingModels.set(which,buildModel(which).catch(e=>{pendingModels.delete(which);throw e;}));
 return pendingModels.get(which);
}
function poseJoint(j,q){j.value=q;if(j.type==='prismatic')j.motion.position.copy(j.axis).multiplyScalar(q);else j.motion.quaternion.setFromAxisAngle(j.axis,q);}
function applyModel(model){
 for(const s of model.mode==='single'?['left']:['left','right']){
  const state=mode==='right'&&s==='left'?{human:armsDownHuman(),slide:0,auto:false}:states[s],h=state.human,motors=humanToMotor(h),bones=model.rig.bones;
  bones[s+'_upper'].quaternion.setFromAxisAngle(Z,radians((s==='left'?1:-1)*h.abduction))
   .multiply(new THREE.Quaternion().setFromAxisAngle(X,radians(-h.forward)));
  bones[s+'_forearm'].quaternion.setFromAxisAngle(X,radians(-(h.elbow-REST_ELBOW)));
  bones[s+'_hand'].quaternion.setFromAxisAngle(X,radians(-h.wrist));
  for(const [key,value] of Object.entries(motors))poseJoint(model.joints[s+'_'+key],radians(value));
  const slider=model.joints[s+'_slide'];poseJoint(slider,state.auto?0:state.slide/1000);
  model.root.updateMatrixWorld(true);
  if(state.auto){
   const cuff=model.cuff[s];
   const target=cuff.rest.clone().applyMatrix4(cuff.bindInverse).applyMatrix4(bones[s+'_upper'].matrixWorld);
   const actual=model.links[s+'_upper_arm'].localToWorld(cuff.offset.clone());
   const axis=slider.axis.clone().transformDirection(slider.anchor.matrixWorld);
   state.slide=clamp(target.sub(actual).dot(axis)*1000,[-36,60]);
   poseJoint(slider,state.slide/1000);
  }
 }
 model.root.updateMatrixWorld(true);model.rig.skeleton.update();
}
function applyAll(){for(const model of models.values())applyModel(model);refreshUI();if(current){$('#view').dataset.armScope=armScope();$('#view').dataset.renderedJoints=JSON.stringify(Object.fromEntries(Object.values(current.joints).filter(j=>j.type!=='fixed'&&inScope(j.name,armScope())).map(j=>[j.name,j.value])));}}
function controlledValues(){return drive==='human'?states[side].human:humanToMotor(states[side].human);}
function changeValue(key,value){
 if(!current||loading||!Number.isFinite(value))return;
 const limits=drive==='human'?HUMAN_LIMITS:MOTOR_LIMITS;
 const values={...controlledValues(),[key]:clamp(value,limits[key])};
 states[side].human=drive==='human'?values:motorToHuman(values);applyAll();status();
}
function makeRow(label,limits,unit,onChange,onReset){
 const element=document.createElement('div');element.className='joint';
 const head=document.createElement('div');head.className='joint-head';
 const caption=document.createElement('span');caption.className='joint-name';caption.textContent=label;
 const number=document.createElement('input');number.type='number';number.className='number';number.min=limits[0];number.max=limits[1];number.step='0.1';number.setAttribute('aria-label',label+'数值');
 const suffix=document.createElement('span');suffix.className='unit';suffix.textContent=unit;
 const reset=document.createElement('button');reset.className='zero';reset.textContent='复位';reset.setAttribute('aria-label',label+'复位');
 const range=document.createElement('input');range.type='range';range.className='range';range.min=Math.floor(limits[0]*10)/10;range.max=Math.ceil(limits[1]*10)/10;range.step='.1';range.setAttribute('aria-label',label+'滑块');
 range.oninput=()=>onChange(+range.value);
 const commit=()=>{if(number.value.trim()&&Number.isFinite(+number.value))onChange(+number.value);};
 number.oninput=commit;number.onchange=commit;number.onblur=()=>{commit();refreshUI();};
 number.onkeydown=e=>{if(e.key==='Enter'){commit();number.blur();}};reset.onclick=onReset;
 head.append(caption,number,suffix,reset);element.append(head,range);
 return {element,range,number,reset,set(value,disabled=false){
  range.value=value;if(document.activeElement!==number)number.value=fmt(value);range.setAttribute('aria-valuetext',fmt(value)+' '+unit);
  range.disabled=disabled;number.disabled=disabled;reset.disabled=disabled;
 }};
}
function buildControls(){
 $('#joints').replaceChildren();uiRows=[];if(!current)return;
 const labels=drive==='human'?humanLabels:motorLabels,limits=drive==='human'?HUMAN_LIMITS:MOTOR_LIMITS;
 for(const [key,label] of Object.entries(labels)){
  const row=makeRow(label,limits[key],'°',value=>changeValue(key,value),()=>changeValue(key,drive==='human'?restHuman()[key]:0));
  row.key=key;uiRows.push(row);$('#joints').append(row.element);
 }
 slideRow=makeRow('导轨滑移',[-36,60],'mm',value=>{states[side].slide=clamp(value,[-36,60]);applyAll();status();},()=>{states[side].slide=0;applyAll();status();});
 $('#slide-control').replaceChildren(slideRow.element);refreshUI();
}
function refreshUI(){
 if(!current)return;
 const humanMode=drive==='human',values=controlledValues(),label=side==='left'?'左臂':'右臂';
 $('#human-drive').classList.toggle('active',humanMode);$('#motor-drive').classList.toggle('active',!humanMode);
 $('#flow-source').textContent=humanMode?'人体关节':'模型关节角';$('#flow-target').textContent=humanMode?'外骨骼跟随':'人体跟随';
 $('#side-caption').textContent=label+' · '+(humanMode?'调整人体角度':'调整模型角度（URDF 坐标）');
 for(const row of uiRows)row.set(values[row.key],loading||liveMode);
 $('#slide-side').textContent=side==='left'?'左臂':'右臂';
 $('#auto-slide').checked=states[side].auto;$('#auto-slide').disabled=loading;
 slideRow?.set(states[side].slide,states[side].auto||loading);
 const readout=$('#readout');readout.replaceChildren();const title=document.createElement('b');
 title.textContent=humanMode?'外骨骼跟随角度':'人体跟随角度';readout.append(title);
 const mapped=humanMode?humanToMotor(states[side].human):states[side].human;
 const labels=humanMode?{shoulder_1:'J1',shoulder_2:'J2',elbow:'J3',wrist:'J4'}:{abduction:'肩外展',forward:'肩前抬',elbow:'肘弯曲',wrist:'腕屈伸'};
 for(const [key,text] of Object.entries(labels)){const span=document.createElement('span');span.textContent=text+' '+fmt(mapped[key])+'°';readout.append(span);}
}
function status(){
 if(liveMode){$('#status').textContent=scopeLabel(armScope())+' URDF · 编码器驱动显示 · 滑台位移未实测';return;}
 const s=states[side],atLimit=s.auto&&(s.slide<=-35.99||s.slide>=59.99);
 $('#status').textContent=scopeLabel(armScope())+' · '+(side==='left'?'左臂':'右臂')+' · '+(drive==='human'?'人体驱动 → 外骨骼跟随':'模型关节 → 人体跟随')+(atLimit?' · 滑台已到行程边界':'');
}
async function select(next){
 const ticket=++serial;loading=true;refreshUI();$('#status').textContent='正在载入人体骨架和外骨骼…';
 const loaded=await loadModel(next==='right'?'dual':next);if(ticket!==serial)return;
 mode=next;current=loaded;loading=false;
 for(const model of models.values())model.root.visible=model===current;
 for(const [name,link] of Object.entries(current.links))link.visible=mode!=='right'||!name.startsWith('left_');
 document.body.classList.toggle('dual',mode==='dual');document.body.classList.toggle('right-arm',mode==='right');
 if(mode!=='dual')side=mode==='right'?'right':'left';
 $('#single').classList.toggle('active',mode==='single');$('#right-arm').classList.toggle('active',mode==='right');$('#dual').classList.toggle('active',mode==='dual');
 applyAll();setSide(side);setView('overall');status();
}
function setSide(next){side=next;$('#left').classList.toggle('active',side==='left');$('#right').classList.toggle('active',side==='right');buildControls();status();}
function setDrive(next){drive=next;buildControls();status();}
function setView(name){
 const mirror=mode==='right'?-1:1;
 const views={overall:[mode==='dual'?[.95,1.55,2.35]:[mirror*1.30,1.55,1.85],mode==='dual'?[0,1.23,.10]:[mirror*.12,1.23,.10]],front:[[0,1.26,2.5],[0,1.23,.10]],side:[[mirror*1.8,1.32,.25],[mirror*.20,1.22,.13]]};
 const [eye,target]=views[name];camera.position.set(...eye);controls.target.set(...target);controls.update();
}
for(const [id,next] of [['single','single'],['right-arm','right'],['dual','dual']])$( '#'+id).onclick=()=>{$('#auto-arm').checked=false;select(next).catch(fail);};
$('#left').onclick=()=>setSide('left');$('#right').onclick=()=>setSide('right');
$('#slide-left').onclick=()=>setSide('left');$('#slide-right').onclick=()=>setSide('right');
$('#human-drive').onclick=()=>setDrive('human');$('#motor-drive').onclick=()=>setDrive('motor');
$('#reset').onclick=()=>{for(const state of Object.values(states)){state.human=restHuman();state.slide=0;}applyAll();status();};
$('#auto-slide').onchange=()=>{states[side].auto=$('#auto-slide').checked;applyAll();status();};
$('#human').onchange=()=>{for(const model of models.values())model.human.visible=$('#human').checked;};
$('#axes').onchange=()=>{for(const model of models.values())for(const arrow of model.arrows)arrow.visible=$('#axes').checked;};
document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>setView(b.dataset.view));
document.querySelectorAll('[data-preset]').forEach(b=>b.onclick=()=>{
 if(b.dataset.preset==='down'){for(const state of Object.values(states)){state.human=armsDownHuman();state.auto=false;state.slide=0;}applyAll();status();return;}
 states[side].human=b.dataset.preset==='raise'?{abduction:25,forward:30,elbow:90,wrist:0}:{abduction:0,forward:0,elbow:110,wrist:15};
 applyAll();status();
});
function resize(){const view=$('#view');renderer.setSize(view.clientWidth,view.clientHeight);camera.aspect=view.clientWidth/view.clientHeight;camera.updateProjectionMatrix();}
addEventListener('resize',resize);resize();
function fail(error){loading=false;refreshUI();$('#status').textContent='载入失败：'+error.message;console.error(error);}
select('single').then(()=>initLive({
 getScope:armScope,
 autoSelect:async scope=>{if($('#auto-arm').checked&&scope&&scope!==armScope())await select(scope==='both'?'dual':scope==='right'?'right':'single');},
 selectScope:async scope=>{$('#auto-arm').checked=false;await select(scope==='both'?'dual':scope==='right'?'right':'single');},
 showCalibrationPose:()=>{for(const state of Object.values(states)){state.human=armsDownHuman();state.auto=false;state.slide=0;}applyAll();setView('front');status();},
 setLive:enabled=>{liveMode=enabled;refreshUI();status();},
 setAngles:angles=>{for(const side of ['left','right']){const values=humanToMotor(states[side].human);for(const joint of Object.keys(values))if(Number.isFinite(angles[side+'_'+joint]))values[joint]=angles[side+'_'+joint];states[side].human=motorToHuman(values);}applyAll();status();}
})).catch(fail);
renderer.setAnimationLoop(()=>{controls.update();renderer.render(scene,camera);});
