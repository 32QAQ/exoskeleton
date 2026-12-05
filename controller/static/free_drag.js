'use strict';
let dragOptions='', dragSelection='';
const dragDrafts=new Map();
function dragNode(){return state.nodes.find(n=>key(n)===$('drag-motor').value);}
function dragIdentity(n){return n?`${key(n)}:${n.model||''}:${n.firmware||''}`:'';}
function rememberDragDraft(){
  const n=dragNode();if(!n)return;
  dragDrafts.set(dragIdentity(n),{duration:$('drag-duration').value,coulomb_nm:$('drag-friction').value,breakaway_nm:$('drag-breakaway').value});
}
function renderFreeDrag(){
  const d=state.free_drag||{}, active=d.active||[];
  const nodes=state.nodes.filter(n=>n.port===selectedPort);
  const signature=JSON.stringify(nodes.map(n=>[key(n),n.model,n.firmware,n.online,!!d.motors?.[key(n)]]));
  if(signature!==dragOptions){
    const previous=$('drag-motor').value;dragOptions=signature;
    $('drag-motor').innerHTML=nodes.length?nodes.map(n=>`<option value="${key(n)}">CAN${n.port} / ID ${n.id} · ${esc(n.model||'型号未读取')}${!n.online?' · 离线':!d.motors?.[key(n)]?' · 暂未适配':''}</option>`).join(''):'<option value="">当前通道未发现电机</option>';
    $('drag-motor').value=nodes.some(n=>key(n)===previous)?previous:nodes.length?key(nodes.find(n=>n.online&&d.motors?.[key(n)])||nodes[0]):'';
  }
  const n=dragNode(), limits=n?d.motors?.[key(n)]:null, identity=dragIdentity(n);
  if(identity!==dragSelection){
    dragSelection=identity;
    const values=dragDrafts.get(identity)||{duration:120,...(limits?.defaults||{coulomb_nm:.05,breakaway_nm:.20})};
    $('drag-duration').value=values.duration;
    $('drag-friction').value=values.coulomb_nm;
    $('drag-breakaway').value=values.breakaway_nm;
  }
  $('drag-friction').max=limits?.assist_cap_nm??.12;
  $('drag-breakaway').max=limits?.breakaway_cap_nm??.30;
  $('drag-breakaway').min=$('drag-friction').value||0;
  const run=active.find(c=>n&&key(c)===key(n)), model=n?d.models?.[key(n)]:null;
  const bus=state.buses?.[String(selectedPort)];
  const busOK=bus&&bus.fault===0&&bus.tx_errors===0&&bus.rx_errors===0;
  const ready=state.connected&&state.allow_control&&!state.demo&&limits&&n?.online&&n.fault===0&&busOK&&$('drag-ready').checked&&!busy;
  const blocked=!!state.motion?.active?.length||!!run||active.some(c=>c.kind==='calibrate');
  $('drag-calibrate').disabled=!ready||!limits?.calibration_available||blocked||!!active.length;
  $('drag-baseline').disabled=!ready||blocked||active.length>=2;
  $('drag-assist').disabled=!ready||!limits?.calibration_available||blocked||!model?.valid||active.length>=2;
  $('drag-tune').disabled=!ready||!!state.motion?.active?.length||(run?run.kind!=='tune':active.length>=2)||active.some(c=>c.kind==='calibrate');
  $('drag-stop').disabled=!state.connected||!active.length;
  $('drag-export').disabled=!n;
  $('drag-calibrate').title=limits?.calibration_available?'自动辨识期间不要施加手力':'该型号/固件使用手动调参；自动辨识暂限 3532 / 0.6.6';
  const last=d.last_result&&n&&key(d.last_result)===key(n)&&d.last_result.model_name===n.model?d.last_result:null;
  const calibration=n?d.calibration_results?.[key(n)]:null;
  const tuning=n?d.tuning?.[key(n)]:null;
  const label=n?`CAN${n.port} / ID ${n.id} · ${n.model||'型号未读取'}`:'';
  $('drag-profile').textContent=limits?`${label} · 固件 ${n.firmware||'未知'} · 编码器判向。持续补偿 0–${limits.assist_cap_nm.toFixed(2)} N·m；起步补偿最高 ${limits.breakaway_cap_nm.toFixed(2)} N·m / 100 ms；${limits.fade_start_rpm.toFixed(0)}–${limits.fade_stop_rpm.toFixed(0)} rpm 逐渐退出补偿。`:
    n?`${label} 尚未匹配型号参数；当前支持 3532、4530、5036。`:'支持 3532、4530、5036；连接后扫描当前通道即可选择电机。';
  $('drag-state').textContent=run?`${label} · ${run.phase} · ${run.follow?"随实机联动持续运行":`剩余 ${run.remaining_s}s`} · ${run.feedback.velocity_rpm.toFixed(3)} rpm · ${run.command===null?`速度指令 ${run.phase_target_rpm.toFixed(2)} rpm`:`力矩指令 ${run.command.toFixed(2)} N·m`} · 反馈 ${run.feedback.torque_nm.toFixed(2)} N·m · 周期 ${run.period_ms} ms`:
    !state.connected?'请先连接主控，再扫描当前通道。':!n?'当前通道尚未发现电机，请点击“扫描当前通道”。':!n.online?`${label} 已离线，请检查连接并重新扫描。`:!limits?'该电机已显示，型号尚未适配，暂不能启动减阻。':!busOK?'CAN 存在错误，请先清除 CAN 错误并重连。':!state.allow_control?'当前为读取模式，控制权限尚未开启。':
    `${label} · ${n.velocity_rpm.toFixed(3)} rpm · 反馈 ${n.torque_nm.toFixed(2)} N·m。${last?`上次：${last.reason}。`:''}${!$('drag-ready').checked?'勾选就绪后，可开启手动减阻。':'已就绪，可开启手动减阻并主动转动。'}`;
  const manual=tuning?{coulomb_nm:tuning.fc_positive_nm,breakaway_nm:tuning.breakaway_nm}:limits?.saved?limits.defaults:null;
  $('drag-model').textContent=(d.settings_error?`${d.settings_error}\n`:'')+(manual?`${label} 已保存：持续 ${Number(manual.coulomb_nm).toFixed(2)} N·m；起步 ${Number(manual.breakaway_nm).toFixed(2)} N·m。连续编码器位移确认方向后提供最多 100 ms 起步补偿；停下或回弹撤力，稳定 250 ms 后允许新起步。`:model?.valid?`ID ${n.id} 空载摩擦估计：正向 ${model.fc_positive_nm.toFixed(3)} / 反向 ${model.fc_negative_nm.toFixed(3)} N·m；粘性系数 ${model.viscous_nm_s_rad.toFixed(4)} N·m·s/rad。`:
    calibration&&!calibration.completed?`ID ${n.id} 自动辨识未通过：${calibration.reason}。可使用手动减阻现场调手感。`:limits?'当前数值为手动调参起点，尚未针对这台电机验证手感。':'选择已适配的在线电机后可调参。')+
    (limits?'\n启动或更新时，参数按 CAN 通道、ID、型号及固件保存到 RDK；刷新和重启后恢复参数；三维实机联动会自动使用固定关节参数。反馈力矩仅显示和监测，不参与方向判断。':'')+
    (limits&&!limits.calibration_available?'\n该型号/固件支持手动减阻及零力矩对照；自动辨识尚未开放。':'');
}
async function startDrag(kind){
  await task(async()=>{
    const n=dragNode();if(!n||!$('drag-ready').checked)throw new Error('请选择电机并确认就绪');
    const fields=kind==='tune'?['drag-duration','drag-friction','drag-breakaway']:['drag-duration'];
    for(const field of fields)if(!$(field).reportValidity())return;
    rememberDragDraft();
    const result=await api({op:'drag_start',kind,port:n.port,id:n.id,owner:controlOwner,ready:true,unloaded:kind==='calibrate',duration:Number($('drag-duration').value),coulomb_nm:Number($('drag-friction').value),breakaway_nm:Number($('drag-breakaway').value)});
    ownsMotion=true;toast(result.message);
  });
}
$('drag-calibrate').addEventListener('click',()=>startDrag('calibrate'));
$('drag-baseline').addEventListener('click',()=>startDrag('baseline'));
$('drag-assist').addEventListener('click',()=>startDrag('assist'));
$('drag-tune').addEventListener('click',()=>startDrag('tune'));
$('drag-stop').addEventListener('click',()=>stopMotion({op:'stop_all'}));
$('drag-motor').addEventListener('change',renderFreeDrag);
for(const field of ['drag-duration','drag-friction','drag-breakaway'])$(field).addEventListener('input',()=>{rememberDragDraft();renderFreeDrag();});
$('drag-ready').addEventListener('change',()=>{if(!$('drag-ready').checked)releaseControl();renderFreeDrag();});
$('drag-export').addEventListener('click',()=>task(async()=>{
  const n=dragNode();if(!n)return;
  const result=await api({op:'drag_report',port:n.port,id:n.id});
  if(!result.kind)throw new Error('该电机还没有完成的 demo 记录');
  const url=URL.createObjectURL(new Blob([JSON.stringify(result,null,2)],{type:'application/json'}));
  const a=document.createElement('a');a.href=url;a.download=`free-drag-can${n.port}-id${n.id}.json`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
}));
renderFreeDrag();
