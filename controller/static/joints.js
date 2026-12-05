'use strict';
function renderJoints(){
  const arm=state.arm;
  if(!arm)return;
  const joints=arm.joints||[], pending=joints.filter(j=>!j.calibration_complete).length;
  $('joint-title').textContent=(( {left:'左臂',right:'右臂',unassigned:'手臂'})[arm.side]||'手臂')+' · '+joints.length+' 轴映射';
  $('joint-readiness').textContent=arm.config_error?'配置需检查':pending?`${pending} 轴待标定`:arm.preview_ready?'计算预览可用 · 输出关闭':'预览等待有效反馈及任务停止';
  $('joint-summary').textContent=arm.config_error?`关节配置读取失败：${arm.config_error}`:`${arm.source==='simulation'?'模拟数据 · ':''}肩部 ${joints.filter(j=>j.region==='shoulder').length} 轴、肘部 ${joints.filter(j=>j.region==='elbow').length} 轴、腕部 ${joints.filter(j=>j.region==='wrist').length} 轴。有效原始反馈 ${joints.filter(j=>j.raw_valid).length}/${joints.length}；三维显示请进入“三维实机联动”。`;
  $('joint-rows').innerHTML=joints.map(j=>`<tr><td><b>${esc(j.label)}</b><small>CAN${j.port} / ID ${j.motor_id} · ${esc(j.model||j.expected_series)}</small></td><td>${j.raw.position_deg===null?'—':j.raw.position_deg.toFixed(2)+'°'}<small>${j.raw.age_ms===null?'无反馈':j.raw.age_ms+' ms · '+(j.raw_valid?'有效':'无效/过期')}</small></td><td>${j.valid?j.position_deg.toFixed(2)+'°':j.calibration_complete?'反馈无效':'待标定'}</td><td><span class="${j.valid?'state-ok':''}">${esc(j.issues.join('；')||'关节状态有效 · 仅预览')}</span></td></tr>`).join('');
  $('joint-capture').disabled=busy||!arm.raw_ready||arm.active_motor_tasks>0||joints.some(j=>Math.abs(j.raw.velocity_rpm)>.15);
  $('joint-capture').title='全部映射电机静止且反馈有效时，保存一份原始参考候选';
  $('joint-export').disabled=!joints.length;
}
$('joint-capture').addEventListener('click',()=>task(async()=>{
  const result=await api({op:'capture_joint_reference'});
  $('joint-capture-result').textContent=`已记录${result.source==='simulation'?'模拟':''}参考：${result.file}`;
  toast(result.message);
}));
$('joint-export').addEventListener('click',()=>{
  if(!state.arm)return;
  const blob=new Blob([JSON.stringify(state.arm,null,2)],{type:'application/json'});
  const url=URL.createObjectURL(blob),a=document.createElement('a');
  a.href=url;a.download=`${state.arm.rig_id||'arm'}-joints-${Date.now()}.json`;a.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
});
renderJoints();
