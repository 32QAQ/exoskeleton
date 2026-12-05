'use strict';
let impedanceOptions='';
let impedanceSelectedKey=null;
const impFields=Array.from(document.querySelectorAll('[data-imp-field]'));
function renderImpedance(){
  const nodes=state.nodes.filter(n=>n.port===selectedPort),n=selected();
  const motorChanged=impedanceSelectedKey!==(n?key(n):null);
  impedanceSelectedKey=n?key(n):null;
  const signature=nodes.map(n=>`${key(n)}:${n.model}:${n.joint?.label||''}`).join('|');
  if(signature!==impedanceOptions){
    impedanceOptions=signature;
    $('imp-motor').innerHTML=nodes.map(n=>`<option value="${key(n)}">${n.joint?.label?esc(n.joint.label)+' · ':''}CAN${n.port} · ID ${n.id} · ${esc(n.model||'未知型号')}…</option>`).join('');
  }
  if(n)$('imp-motor').value=key(n);
  const cmd=state.motion?.active?.find(c=>n&&key(c)===key(n));
  const last=(state.motion?.recent_runs||[]).filter(c=>n&&key(c)===key(n)&&c.mode==='impedance').at(-1);
  const imp=cmd?.mode==='impedance'?cmd:null;
  const ready=state.connected&&n?.online&&n?.fault===0&&n?.profile;
  const blocked=controlBlockReason(n)||(n?'':'请先选择电机');
  const startReason=blocked||(cmd&&!imp?'请先停止当前控制模式':busy?'正在处理上一项操作':!$('motion-ready').checked?'请先勾选就绪确认':'');
  $('imp-ready').checked=$('motion-ready').checked;
  $('imp-start').disabled=!!startReason;
  $('imp-start').title=startReason||'应用力位控制参数';
  $('imp-start').textContent=imp?'更新力位参数':'启动力位控制';
  $('imp-stop').disabled=!state.connected||!n;
  $('imp-capture').disabled=!ready||!!cmd;
  $('imp-reference').disabled=!!cmd;
  $('imp-state').textContent=imp?`CAN${n.port} / ID${n.id} · 运行中 · ${imp.remaining_s}s`:startReason||'已就绪 · 可以启动';
  if(!n){for(const id of ['imp-position','imp-error','imp-torque'])$(id).textContent='—';$('imp-preview').textContent='选择在线电机后显示预估初始力矩。';$('imp-preview').classList.remove('state-error');$('imp-effective').textContent='等待运行 · 实际下发参数会显示在这里';return;}
  const d=impedanceDraft(n);
  for(const field of impFields)if(motorChanged||document.activeElement!==field)field.value=d[field.dataset.impField];
  $('imp-target-label').textContent=d.position_reference==='relative'?'位置偏移 / °':'绝对位置 / °';
  const outputCap=Math.min(n.profile?.rated_torque_nm||.01,$('motion-policy').value==='custom'?Number($('motion-torque').value):Infinity);
  $('imp-output').max=outputCap;
  $('imp-ff').min=-(n.profile?.rated_torque_nm||0);$('imp-ff').max=n.profile?.rated_torque_nm||0;
  const target=Number(d.target)+(d.position_reference==='relative'?(imp?.anchor_position??n.position_deg):0);
  const estimate=Number(d.kp)*(target-n.position_deg)*Math.PI/180+Number(d.kd)*(Number(d.velocity_rpm)-n.velocity_rpm)*Math.PI/30+Number(d.feedforward_nm);
  const output=Number(d.output_limit_nm);
  const warning=output>outputCap?`请将下发力矩限幅降至 ${outputCap} N·m 以内（受型号额定与反馈保护共同限制）`:Math.abs(estimate)>output?'预估初始力矩超过下发限幅，请减小偏移、刚度或前馈':'';
  $('imp-preview').textContent=`待用目标 ${target.toFixed(3)}° · 预估初始力矩 ${estimate.toFixed(3)} N·m · ${n.profile?.series||'未知'} 额定 ${n.profile?.rated_torque_nm??'—'} N·m（下发力矩分辨率 0.01 N·m）${warning?' · '+warning:''}`;
  $('imp-preview').classList.toggle('state-error',!!warning);
  $('imp-position').textContent=n.online?`${n.position_deg.toFixed(2)}° / ${imp?imp.target.toFixed(2)+'°':'—'}`:'离线';
  $('imp-error').textContent=imp?`${imp.position_error_deg.toFixed(3)}°`:'—';
  $('imp-torque').textContent=n.online?`${n.torque_nm.toFixed(2)} / ${imp?imp.estimated_torque_nm.toFixed(3):'—'} N·m`:'离线';
  const p=imp?.impedance||last?.impedance;
  $('imp-effective').textContent=p?`${imp?'实际下发':'上次运行'}：位置 ${p.position_deg.toFixed(3)}° · 速度 ${p.velocity_rpm.toFixed(3)} rpm · Kp ${p.kp.toFixed(4)} · Kd ${p.kd.toFixed(4)} · τff ${p.feedforward_nm.toFixed(4)} N·m${imp?' · 下发 '+imp.commanded_torque_nm.toFixed(2)+' N·m'+(imp.limited?'（正在限幅）':'')+' · 周期约 '+state.motion.period_ms+' ms':' · '+last.reason}`:'等待运行 · 编辑参数后点击启动生效；不会随输入实时驱动';
}
$('imp-motor').addEventListener('change',()=>{selectedKey=$('imp-motor').value;render();});
for(const input of impFields)input.addEventListener('input',()=>{
  const n=selected();if(!n)return;
  impedanceDraft(n)[input.dataset.impField]=input.value;
  renderImpedance();renderMotion();
});
$('imp-capture').addEventListener('click',()=>{
  const n=selected();if(!n?.online)return;
  const d=impedanceDraft(n);d.target=d.position_reference==='relative'?0:Number(n.position_deg.toFixed(3));
  renderImpedance();renderMotion();
});
document.querySelectorAll('[data-imp-preset]').forEach(button=>button.addEventListener('click',()=>{
  const n=selected();if(!n)return;
  const trackingGains={3532:[1.5,.15],4530:[2,.3],5036:[4,.2]}[n.profile?.series]||[1,.1];
  const gains={soft:[1,.15],track:trackingGains,damping:[0,.3]}[button.dataset.impPreset];
  Object.assign(impedanceDraft(n),{kp:gains[0],kd:gains[1],velocity_rpm:0,feedforward_nm:0});
  renderImpedance();renderMotion();toast(`已填入 ${n.profile?.series||''} 参数：Kp ${gains[0]}、Kd ${gains[1]}，点击启动/更新后生效。`);
}));
$('imp-ready').addEventListener('change',()=>{$('motion-ready').checked=$('imp-ready').checked;if(!$('imp-ready').checked)releaseControl();renderMotion();renderImpedance();});
$('imp-start').addEventListener('click',()=>{const n=selected();if(n)startMotors([n],true);});
$('imp-stop').addEventListener('click',()=>{const n=selected();if(n)stopMotion({op:'stop',port:n.port,id:n.id});});
$('imp-chart').addEventListener('click',()=>{$('monitor').scrollIntoView({behavior:'smooth'});});
renderImpedance();
