'use strict';
const $ = id => document.getElementById(id);
const esc = text => String(text ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
let token = '', selectedPort = 0, selectedKey = null, metric = 'position_deg';
let state = {connected:false, nodes:[], buses:{}, events:[], sample_hz:0};
let busy = false, pending = null, toastTimer, lastSignature = '', lastTime = 0;
const history = [], references = new Map();
const key = n => `${n.port}:${n.id}`;
const selected = () => state.nodes.find(n => key(n) === selectedKey);
const metricInfo = {position_deg:['位置','°'], velocity_rpm:['转速','rpm'], torque_nm:['力矩','N·m']};

function toast(message, error=false) {
  clearTimeout(toastTimer); $('toast').textContent = message;
  $('toast').classList.toggle('error', error); $('toast').hidden = false;
  toastTimer = setTimeout(() => $('toast').hidden = true, error ? 9000 : 5500);
}
async function api(request) {
  if (!token) token = (await (await fetch('/api/session')).json()).token;
  const response = await fetch('/api/action', {method:'POST', headers:{'Content-Type':'application/json','X-Console-Token':token}, body:JSON.stringify(request)});
  const data = await response.json();
  if (!response.ok || !data.ok) throw new Error(data.error || '请求失败');
  return data.result;
}
async function task(fn) {
  if (busy) return;
  busy = true; renderControls();
  try { await fn(); } catch (error) { toast(error.message, true); }
  finally { busy = false; await refresh(); renderControls(); }
}
function renderChannels() {
  $('channels').innerHTML = (state.ports?.length ? state.ports : [0]).map(p => `<button class="channel ${p===selectedPort?'active':''}" data-port="${p}" aria-pressed="${p===selectedPort}">CAN${p}</button>`).join('');
}
function renderControls() {
  const n = selected(), online = !!(state.connected && n?.online);
  const active = !!state.motion?.active?.length || !!state.free_drag?.active?.length;
  const writable = state.allow_control && online && n.fault === 0 && Math.abs(n.velocity_rpm) <= .15 && !busy && !active;
  for (const id of ['change-id','zero-button','save-button']) $(id).disabled = !writable;
  $('scan-button').disabled = !state.connected || busy || active;
  $('scan-button').textContent = busy ? '正在处理…' : '⌕ 扫描当前通道';
  $('can-recover').disabled = busy || !!state.busy;
  const recovery=state.can_recovery;
  $('can-recovery-result').textContent=recovery?.message||'恢复会取消运动任务；不会自动重新启动电机。';
  $('can-recovery-result').classList.toggle('state-error',!!recovery&&!recovery.recovered);
  $('stop-channel').disabled = !state.connected;
  $('stop-selected').disabled = !state.connected || !n;
  $('reference-button').disabled = !online;
  $('export-button').disabled = !history.length;
  $('connect-submit').disabled = busy;
  $('disconnect-button').disabled = !state.connected || busy;
  if(typeof renderJoints==='function')renderJoints();
}
function render() {
  const ports = state.ports?.length ? state.ports : [0];
  if (!ports.includes(selectedPort)) { selectedPort = ports[0]; selectedKey = null; }
  renderChannels();
  $('readonly-banner').hidden = !state.connected || !!state.demo || !!state.allow_control;
  $('access-mode').textContent = !state.connected ? '连接后显示主控权限与设备状态。' : state.allow_control ? '控制权限已开启，启动前仍需确认就绪。' : '读取模式：运动和配置写入尚未开启。';
  $('port-title').textContent = `CAN${selectedPort}`;
  $('host-dot').classList.toggle('on', state.connected);
  const statusLabel = state.connected ? (state.demo ? '演示模式' : '已连接主控') : '未连接';
  $('connection-state').innerHTML = `<span class="dot ${state.connected?'on':''}"></span>${statusLabel}`;
  $('connection-button').textContent = state.connected ? '管理连接 ↗' : '连接设置 ↗';
  $('demo-banner').hidden = !state.demo;
  $('host-address').textContent = state.demo ? 'DEMO / 模拟主控' : (state.defaults?.host || 'RDK X5 / can0');
  $('footer-status').textContent = state.status || '本机服务已就绪';
  const list = state.nodes.filter(n => n.port === selectedPort);
  $('device-count').textContent = list.filter(n => n.online).length;
  if (selectedKey && !list.some(n => key(n) === selectedKey)) selectedKey = null;
  if (!selectedKey && list.length) selectedKey = key(list[0]);
  const bus = state.buses[String(selectedPort)];
  const names = {'-1':'状态未知',0:'总线正常',1:'错误警告',2:'被动错误',3:'总线关闭'};
  $('bus-summary').textContent = bus ? `${names[bus.fault] || '状态 '+bus.fault} · TX ${bus.tx_errors} / RX ${bus.rx_errors} · v${bus.version}` : (state.connected ? '尚未扫描该通道' : '等待连接主控');
  const signature = JSON.stringify([selectedKey, state.connected, list.map(n => [n.id,n.model,n.model_complete,n.online,n.fault,n.pending_save,n.joint?.label])]);
  if (signature !== lastSignature) {
    lastSignature = signature;
    $('device-list').innerHTML = list.length ? list.map(n => `<button class="device-card ${key(n)===selectedKey?'active':''}" data-key="${key(n)}" aria-pressed="${key(n)===selectedKey}"><div class="device-card-head"><div><span class="motor-symbol">⊙</span><strong>${esc(n.model || '未知型号')}${n.model_complete===false?'…':''}</strong></div><small>↗</small></div><div class="bottom"><span class="id-badge">ID ${String(n.id).padStart(2,'0')}</span><span class="${n.online&&n.fault===0?'state-ok':'state-error'}">${n.online ? (n.fault===0 ? '● 在线' : '故障 '+n.fault) : '○ 离线'}</span>${n.pending_save?'<span>待保存</span>':''}</div></button>`).join('') : `<div class="empty-state"><div class="empty-icon">⌁</div><b>${state.connected?'此通道尚未发现电机':'连接主控，发现你的电机'}</b><p>${state.connected?'检查电源与接线，再扫描当前通道。':'使用左侧连接设置，然后扫描所选 CAN 通道。'}</p>${state.connected?'':'<button class="text-button" id="demo-button">先体验演示模式 →</button>'}</div>`;
  }
  const n = selected();
  const online = state.connected && n?.online;
  $('selected-title').textContent = n ? `${n.joint?.label ? n.joint.label+' · ' : ''}ID ${String(n.id).padStart(2,'0')} · 实时反馈` : '实时反馈';
  $('live-caption').textContent = n ? (online ? '● 在线采样' : '数据已过期 · 操作已锁定') : '尚未选择电机';
  const ref = references.get(selectedKey) || 0;
  $('position-value').textContent = online ? (n.position_deg-ref).toFixed(2) : '—';
  $('velocity-value').textContent = online ? n.velocity_rpm.toFixed(3) : '—';
  $('torque-value').textContent = online ? n.torque_nm.toFixed(2) : '—';
  $('position-hint').textContent = references.has(selectedKey) ? '界面相对参考' : '电机坐标';
  $('clear-reference').hidden = !references.has(selectedKey);
  $('fault-value').textContent = online ? `${n.fault} / ${n.fault===0?'正常':'电机报错'}` : '—';
  $('firmware-value').textContent = n?.firmware || '—';
  $('hardware-value').textContent = n?.hardware || '—';
  $('age-value').textContent = online ? `${n.age_ms} ms` : '—';
  $('current-id').textContent = n ? n.id : '—';
  $('save-status').textContent = !n ? '尚未选择电机' : ({unverified:'本次连接尚未验证保存状态',unsaved:'● 已修改 · 尚未发送保存',unknown:'● 上次写入结果未知，请核对状态',saved:'已收到保存成功确认 · 断电保持待复核'})[n.config_status || 'unverified'];
  $('save-status').classList.toggle('pending', !!n?.pending_save);
  $('sample-rate').textContent = `采样 ${state.connected&&state.nodes.some(n=>n.online)?state.sample_hz || '—':'—'} Hz`;
  const events = state.events || [];
  $('log-list').innerHTML = events.length ? [...events].reverse().map(e => `<div class="log-row"><span class="log-time">${esc(e.time.slice(11,19))}</span><span class="log-level ${e.level==='error'?'error':''}">${({info:'信息',success:'完成',error:'异常'})[e.level]||'信息'}</span><span class="log-text">${esc(e.text)}</span></div>`).join('') : '<div class="log-empty">你的操作记录会显示在这里。</div>';
  renderControls(); renderMotion(); drawChart();
  if(typeof renderImpedance==='function')renderImpedance();
  if(typeof renderFreeDrag==='function')renderFreeDrag();
}
async function refresh() {
  try {
    const response = await fetch('/api/state', {cache:'no-store'});
    if (!response.ok) throw new Error('本地服务无响应');
    state = await response.json();
    if (state.connected && state.time && state.time !== lastTime) {
      lastTime = state.time;
      for (const n of state.nodes) if (n.online) {
        const cmd=state.motion?.active?.find(c=>key(c)===key(n));
        history.push({...n,sample_time:state.time,demo:state.demo,control_mode:cmd?.mode||'',
          target_position_deg:cmd?.mode==='impedance'?cmd.target:null,kp:cmd?.impedance?.kp??null,kd:cmd?.impedance?.kd??null,
          feedforward_nm:cmd?.impedance?.feedforward_nm??null});
      }
      if (history.length > 20000) history.splice(0, history.length-20000);
    }
  } catch(error) {
    state.connected = false; state.status = '本机服务中断，请重新启动上位机';
  }
  render();
}
async function polling() { await refresh(); setTimeout(polling, 250); }
function drawChart() {
  const canvas = $('chart'), rect = canvas.getBoundingClientRect(), dpr = Math.min(devicePixelRatio || 1, 2);
  if (!rect.width || !rect.height) return;
  canvas.width = Math.round(rect.width*dpr); canvas.height = Math.round(rect.height*dpr);
  const ctx = canvas.getContext('2d'); ctx.scale(dpr,dpr);
  const w=rect.width,h=rect.height,left=54,right=18,top=25,bottom=30;
  ctx.font='10px Segoe UI, Microsoft YaHei, sans-serif'; ctx.lineWidth=1;
  const now = state.time || Date.now()/1000;
  const points = history.filter(p => key(p)===selectedKey && p.sample_time>=now-30);
  const offset = metric==='position_deg' ? (references.get(selectedKey)||0) : 0;
  const values=points.map(p=>p[metric]-offset);
  if(metric==='position_deg')for(const p of points)if(p.target_position_deg!=null)values.push(p.target_position_deg-offset);
  const minimumSpan = metric==='position_deg' ? .2 : metric==='velocity_rpm' ? .1 : .05;
  let min=values.length?Math.min(...values):0,max=values.length?Math.max(...values):1;
  const margin=Math.max((max-min)*.18,minimumSpan); min-=margin; max+=margin;
  for(let i=0;i<=4;i++){
    const y=top+(h-top-bottom)*i/4;
    ctx.strokeStyle='#263246'; ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(w-right,y);ctx.stroke();
    ctx.fillStyle='#6f839e';ctx.textAlign='right';ctx.fillText((max-(max-min)*i/4).toFixed(2),left-10,y+3);
  }
  ctx.textAlign='center';ctx.fillStyle='#526b88';
  for(let i=0;i<=3;i++)ctx.fillText(i===3?'现在':`${30-i*10}s`,left+(w-left-right)*i/3,h-9);
  const xy=p=>[left+(p.sample_time-(now-30))/30*(w-left-right),top+(max-(p[metric]-offset))/(max-min)*(h-top-bottom)];
  $('chart-empty').hidden=points.length>1;
  if(points.length>1){
    ctx.strokeStyle='#58ddc2';ctx.lineWidth=1.8;ctx.beginPath();
    let previous=null;
    for(const p of points){const [x,y]=xy(p);if(!previous||p.sample_time-previous.sample_time>1)ctx.moveTo(x,y);else ctx.lineTo(x,y);previous=p;}
    ctx.stroke(); const [x,y]=xy(points.at(-1));ctx.fillStyle='#90f2da';ctx.beginPath();ctx.arc(x,y,3,0,2*Math.PI);ctx.fill();
    if(metric==='position_deg'){
      ctx.strokeStyle='#e1ba76';ctx.setLineDash([5,4]);ctx.beginPath();let prev=null;
      for(const p of points){if(p.target_position_deg==null){prev=null;continue;}const [tx,ty]=xy({...p,position_deg:p.target_position_deg});if(!prev||p.sample_time-prev.sample_time>1)ctx.moveTo(tx,ty);else ctx.lineTo(tx,ty);prev=p;}
      ctx.stroke();ctx.setLineDash([]);
    }
  }
  $('chart-legend').textContent=`${metricInfo[metric][0]} / ${metricInfo[metric][1]}${metric==='position_deg'?' · 金色虚线：力位目标':''}`;
}
async function scan() {
  const result=await api({op:'scan',port:selectedPort,full:$('full-scan').checked});
  toast(result.found.length ? `CAN${selectedPort} 找到 ${result.found.length} 台电机` : '未读到电机，请检查供电、接线和终端电阻。', !result.found.length);
}
$('channels').addEventListener('click', e=>{const button=e.target.closest('[data-port]');if(!button)return;selectedPort=Number(button.dataset.port);selectedKey=null;renderChannels();render();});
$('device-list').addEventListener('click', e=>{const card=e.target.closest('[data-key]');if(card){selectedKey=card.dataset.key;render();}if(e.target.closest('#demo-button'))startDemo();});
$('scan-button').addEventListener('click',()=>task(scan));
$('can-recover').addEventListener('click',()=>task(async()=>{
  $('motion-ready').checked=false;$('imp-ready').checked=false;
  $('drag-ready').checked=false;
  $('can-recover').textContent='正在恢复 CAN…';
  try{
    const result=await api({op:'recover_can',port:selectedPort});
    history.length=0;lastTime=0;selectedKey=null;
    toast(result.message,!result.recovered);
  }finally{$('can-recover').textContent='清除 CAN 错误并重连';}
}));
async function startDemo(){await task(async()=>{history.length=0;drafts.clear();impedanceDrafts.clear();motionSignature='';$('motion-ready').checked=false;await api({op:'connect',demo:true});await scan();});}
$('connection-button').addEventListener('click',()=>{$('connection-error').textContent='';$('connection-dialog').showModal();});
$('connection-form').addEventListener('submit',async e=>{
  e.preventDefault(); if(busy)return;
  busy=true;renderControls();$('connection-error').textContent='';$('connect-submit').textContent='正在连接…';
  try{await api({op:'connect'});await refresh();history.length=0;drafts.clear();impedanceDrafts.clear();motionSignature='';$('motion-ready').checked=false;selectedKey=null;$('connection-dialog').close();await scan();}
  catch(error){$('connection-error').textContent=error.message;toast(error.message,true);}
  finally{busy=false;$('connect-submit').textContent='连接并扫描';await refresh();}
});
$('disconnect-button').addEventListener('click',()=>task(async()=>{await api({op:'disconnect'});$('connection-dialog').close();toast('连接已释放');}));
document.querySelectorAll('[data-close]').forEach(b=>b.addEventListener('click',()=>{if(!busy)$(b.dataset.close).close();}));
function confirm(action){
  const n=selected();if(!n?.online||busy)return;
  const newId=Number($('new-id').value);
  if(action==='id'&&(!Number.isInteger(newId)||newId<1||newId>126||newId===n.id)){toast('请输入与当前不同的整数 ID（1–126）。',true);return;}
  pending={op:'configure',action,port:n.port,id:n.id,...(action==='id'?{new_id:newId}:{})};
  $('confirm-title').textContent=({id:'修改电机 ID',zero:'设置当前位置为零位',save:'保存当前电机设置'})[action];
  $('confirm-target').textContent=`CAN${n.port} / ID ${n.id} / ${n.model||'未知型号'}${n.model_complete===false?'…':''}${action==='id'?` → ID ${newId}`:''}`;
  $('confirm-description').textContent=({id:'将写入新地址，并检查新地址回应、旧地址不再回应。此次操作不额外发送保存指令；断电保持需复核。',zero:`当前原始角位置为 ${n.position_deg.toFixed(3)}°。这会改变电机坐标零点，不会驱动电机转到另一个位置。此次操作不额外发送保存指令。`,save:'将向这台电机发送保存当前设置指令。只有收到明确成功确认才显示已保存；断电保持需重新上电复核。'})[action];
  $('isolated-confirm').checked=false;$('confirm-error').textContent='';$('confirm-dialog').showModal();
}
$('change-id').addEventListener('click',()=>confirm('id'));
$('zero-button').addEventListener('click',()=>confirm('zero'));
$('save-button').addEventListener('click',()=>confirm('save'));
$('confirm-form').addEventListener('submit',async e=>{
  e.preventDefault();if(busy||!pending)return;
  busy=true;renderControls();$('confirm-submit').disabled=true;$('confirm-submit').textContent='写入并回读…';
  try{const result=await api({...pending,isolated:$('isolated-confirm').checked,confirmed:true});if(pending.action==='id')selectedKey=`${pending.port}:${pending.new_id}`;if(pending.action==='zero')references.delete(selectedKey);$('confirm-dialog').close();toast((state.demo?'[演示] ':'')+result.message);pending=null;}
  catch(error){$('confirm-error').textContent=error.message;}
  finally{busy=false;$('confirm-submit').disabled=false;$('confirm-submit').textContent='确认并回读验证';await refresh();}
});
$('stop-channel').addEventListener('click',()=>stopMotion({op:'stop',port:selectedPort}));
$('stop-selected').addEventListener('click',()=>{const n=selected();if(n)stopMotion({op:'stop',port:n.port,id:n.id});});
$('reference-button').addEventListener('click',()=>{const n=selected();if(n){references.set(selectedKey,n.position_deg);render();toast('仅改变界面相对读数，没有写入电机。');}});
$('clear-reference').addEventListener('click',()=>{references.delete(selectedKey);render();});
$('chart-tabs').addEventListener('click',e=>{const b=e.target.closest('[data-metric]');if(!b)return;metric=b.dataset.metric;for(const x of $('chart-tabs').children)x.classList.toggle('active',x===b);drawChart();});
$('export-button').addEventListener('click',()=>{
  const rows=[['timestamp','mode','can_port','motor_id','position_deg','velocity_rpm','torque_nm','fault','control_mode','target_position_deg','kp_nm_rad','kd_nm_s_rad','feedforward_nm']];
  for(const n of history)rows.push([new Date(n.sample_time*1000).toISOString(),n.demo?'DEMO':'LIVE',n.port,n.id,n.position_deg,n.velocity_rpm,n.torque_nm,n.fault,n.control_mode,n.target_position_deg,n.kp,n.kd,n.feedforward_nm]);
  const blob=new Blob(['\ufeff'+rows.map(row=>row.join(',')).join('\r\n')],{type:'text/csv;charset=utf-8'});
  const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download=`motor-feedback-${Date.now()}.csv`;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
});
const controlOwner = crypto.randomUUID(), drafts = new Map();
const impedanceDrafts = new Map();
function impedanceDraft(n){
  if(!impedanceDrafts.has(key(n)))impedanceDrafts.set(key(n),{target:0,duration:5,position_reference:'relative',kp:1,kd:.1,velocity_rpm:0,feedforward_nm:0,output_limit_nm:n.profile?.rated_torque_nm||.5});
  return impedanceDrafts.get(key(n));
}
let motionSignature = '', heartbeatBusy = false, ownsMotion = false;
const modeUnits = {impedance:'°',velocity:'rpm',position:'°',torque:'N·m'};
const modeNames = {impedance:'力位',velocity:'速度',position:'位置',torque:'力矩'};
function controlBlockReason(n=null){
  if(state.free_drag?.active?.length)return '减阻 demo 正在运行，请先停止 demo';
  if(!state.connected)return '请先连接主控';
  if(!state.allow_control)return '读取模式，运动权限尚未开启';
  const bus=state.buses[String(n?.port??selectedPort)];
  if(bus&&(bus.fault!==0||bus.tx_errors||bus.rx_errors))return '总线异常，请恢复通信后重连';
  if(n){
    if(!n.online)return '电机离线，请检查连接并扫描';
    if(n.fault!==0)return `电机故障 ${n.fault}，暂不可启动`;
    if(!n.profile)return '未匹配型号参数，暂不可启动';
  }
  return '';
}
function draft(n){
  if(!drafts.has(key(n)))drafts.set(key(n), {mode:'velocity',target:1,duration:10,checked:false});
  return drafts.get(key(n));
}
function motionItem(n,forceImpedance=false){
  const d=draft(n),mode=forceImpedance?'impedance':d.mode,values=mode==='impedance'?impedanceDraft(n):d;
  const numeric=(value,label)=>{if(String(value).trim()===''||!Number.isFinite(Number(value)))throw new Error(`ID ${n.id}：${label}不能为空，且必须是有效数字。`);return Number(value);};
  const policy=$('motion-policy').value;
  return {port:n.port,id:n.id,mode,target:numeric(values.target,'目标值'),duration:numeric(values.duration,'运行时长'),limit_policy:policy,
    ...(mode==='impedance'?{position_reference:values.position_reference,kp:numeric(values.kp,'刚度 Kp'),kd:numeric(values.kd,'阻尼 Kd'),velocity_rpm:numeric(values.velocity_rpm,'目标速度'),feedforward_nm:numeric(values.feedforward_nm,'前馈力矩'),output_limit_nm:numeric(values.output_limit_nm,'下发力矩限幅')}:{}),
    ...(policy==='custom'?{speed_limit:numeric($('motion-speed').value,'速度保护'),torque_limit:numeric($('motion-torque').value,'力矩保护')}:{}),
    acceleration:numeric($('motion-accel').value,'加速度')};
}
function renderMotion(){
  const nodes=state.nodes.filter(n=>n.port===selectedPort), active=state.motion?.active||[];
  const running=new Map(active.map(n=>[key(n),n]));
  const recent=new Map((state.motion?.recent_runs||[]).map(n=>[key(n),n]));
  const custom=$('motion-policy').value==='custom';
  for(const label of document.querySelectorAll('.custom-limit')){label.hidden=!custom;label.querySelector('input').disabled=!custom;}
  document.querySelector('.motion-limits').classList.toggle('custom',custom);
  $('motion-profile-note').textContent=custom?'自定义值对本次所选电机生效，后端逐台校验，不能超过各型号手册值。运行中的任务保留原阈值，点击更新才生效。':'每个 ID 自动使用自己的型号参数；具体阈值显示在各行。手册为 24 V 工况，按系列匹配，完整型号后缀待核对。';
  const signature=nodes.map(n=>key(n)).join('|');
  if(signature!==motionSignature){
    motionSignature=signature;
    $('motion-rows').innerHTML=nodes.map(n=>{
      const d=draft(n), k=key(n);
      return `<tr data-motor="${k}"><td><input type="checkbox" data-field="checked" aria-label="勾选 ID ${n.id}" ${d.checked?'checked':''}></td><td><b class="motion-id">ID ${n.id}</b><small class="motion-model"></small><span class="motion-state"></span></td><td class="motion-feedback"></td><td><select data-field="mode" aria-label="ID ${n.id} 控制模式">${Object.entries(modeNames).map(([v,t])=>`<option value="${v}" ${v===d.mode?'selected':''}>${t}控制</option>`).join('')}</select></td><td><div class="motion-target"><input type="number" data-field="target" value="${esc(d.target)}" step="any" aria-label="ID ${n.id} 目标值"><span class="motion-unit">${modeUnits[d.mode]}</span></div></td><td><input type="number" data-field="duration" min="0.5" max="60" step="0.5" value="${esc(d.duration)}" aria-label="ID ${n.id} 运行时长"></td><td><div class="motion-actions"><button class="button primary" data-command="start">启动</button><button class="button stop-outline" data-command="stop">停止</button><button class="text-button" data-command="view">曲线 ↗</button></div><small class="motion-running"></small></td></tr>`;
    }).join('');
  }
  let checked=0;
  for(const row of $('motion-rows').rows){
    const n=nodes.find(n=>key(n)===row.dataset.motor), d=draft(n), command=running.get(key(n));
    const values=d.mode==='impedance'?impedanceDraft(n):d;
    for(const field of ['target','duration']){const input=row.querySelector(`[data-field=${field}]`);if(document.activeElement!==input)input.value=values[field];}
    let config=row.querySelector('[data-command=impedance]');
    if(!config){config=document.createElement('button');config.className='text-button';config.dataset.command='impedance';config.textContent='力位参数 ↗';row.querySelector('[data-field=mode]').after(config);}
    config.hidden=d.mode!=='impedance';
    const blocked=controlBlockReason(n),ready=!blocked;
    row.querySelector('.motion-model').textContent=(n.joint?.label?n.joint.label+' · ':'')+(n.model||'未知型号')+(n.model_complete===false?'…':'');
    row.querySelector('.motion-state').textContent=!n.online?'离线':n.fault?`故障 ${n.fault}`:!n.profile?'缺少型号参数':command?'运行中':'在线';
    row.querySelector('.motion-state').className='motion-state '+(n.online&&n.fault===0&&n.profile?'state-ok':'state-error');
    row.classList.toggle('running',!!command);
    row.querySelector('.motion-feedback').innerHTML=n.online?`${n.position_deg.toFixed(2)}°<small>${n.velocity_rpm.toFixed(3)} rpm · ${n.torque_nm.toFixed(2)} N·m</small>`:'—';
    const p=n.profile;
    if(p){
      const speed=command?.speed_limit??(custom?$('motion-speed').value:p.no_load_speed_rpm);
      const torque=command?.torque_limit??(custom?$('motion-torque').value:p.stall_torque_nm);
      const hint=document.createElement('small');
      hint.className='motion-profile';hint.textContent=`${command?'运行':'待用'}保护 ${speed} rpm / ${torque} N·m`;
      hint.title=`${p.series} 系列 · 24 V · 手册 ${p.revision} 第 ${p.pages} 页；空载 ${p.no_load_speed_rpm} rpm，堵转 ${p.stall_torque_nm} N·m，额定 ${p.rated_torque_nm} N·m。完整后缀未确认。`;
      row.querySelector('.motion-feedback').append(hint);
      const target=row.querySelector('[data-field=target]');
      const limit=d.mode==='velocity'?p.no_load_speed_rpm:d.mode==='torque'?p.rated_torque_nm:d.mode==='impedance'?1170:1179.612;
      target.min=d.mode==='position'?-1179.648:-limit;target.max=limit;
      target.title=d.mode==='torque'?`额定目标范围 ±${limit} N·m；堵转值仅作反馈保护参考`:`目标范围 ${target.min}～${target.max} ${modeUnits[d.mode]}`;
      let range=row.querySelector('.motion-target-range');
      if(!range){range=document.createElement('small');range.className='motion-target-range';target.closest('td').append(range);}
      range.textContent=d.mode==='impedance'?(values.position_reference==='relative'?'相对启动位置偏移':'绝对位置目标'):d.mode==='torque'?`额定 ±${limit} N·m`:d.mode==='velocity'?`范围 ±${limit} rpm`:'电机原始坐标';
    }
    const start=row.querySelector('[data-command=start]');
    start.textContent=command?'更新':'启动';
    const startReason=blocked||(busy?'正在处理上一项操作':!$('motion-ready').checked?'请先勾选上方就绪确认':'');
    start.disabled=!!startReason;
    start.title=startReason||(command?'应用当前参数':'启动当前电机');
    row.querySelector('[data-command=stop]').disabled=!state.connected;
    const modeSelect=row.querySelector('[data-field=mode]');
    modeSelect.disabled=!!command;
    modeSelect.title=command?'运行中不能切换模式，请先停止此 ID':'选择模式后填写目标，点击启动才生效';
    row.querySelector('[data-field=checked]').disabled=!ready;
    let hint=row.querySelector('.motion-blocked');
    if(!hint){hint=document.createElement('small');hint.className='motion-blocked';start.closest('td').append(hint);}
    hint.textContent=startReason||(command?'切换模式前先停止此 ID':'');
    const last=recent.get(key(n)), status=row.querySelector('.motion-running');
    status.textContent=command?`${modeNames[command.mode]} ${command.target.toFixed(3)} ${modeUnits[command.mode]} · 剩余 ${command.remaining_s.toFixed(1)}s`:(last?.reason||'');
    status.classList.toggle('state-error',!command&&!!last?.detail);
    if(ready&&d.checked)checked++;
  }
  $('motion-empty').hidden=nodes.length>0;
  $('motion-count').textContent=`${active.length} 台运行`;
  $('motion-cycle').textContent=active.length?`主控轮询周期约 ${state.motion.period_ms} ms`:'等待控制任务';
  $('start-checked').textContent=`启动勾选电机${checked?' · '+checked:''}`;
  const selectedNodes=nodes.filter(n=>draft(n).checked);
  const invalidSelected=selectedNodes.find(n=>controlBlockReason(n));
  const batchReason=controlBlockReason()||(busy?'正在处理上一项操作':!$('motion-ready').checked?'请先勾选上方就绪确认':invalidSelected?`ID ${invalidSelected.id}：${controlBlockReason(invalidSelected)}`:!checked?'请勾选要启动的电机':'');
  $('start-checked').disabled=!!batchReason;
  $('start-checked').title=batchReason||'按各行目标启动勾选电机';
  const eligible=nodes.filter(n=>!controlBlockReason(n));
  $('motion-check-all').disabled=!eligible.length||busy;
  $('motion-check-all').checked=!!eligible.length&&eligible.every(n=>draft(n).checked);
  $('motion-check-all').indeterminate=checked>0&&checked<eligible.length;
  const access=controlBlockReason()||(!nodes.length?'请先扫描当前通道':!eligible.length?'当前没有可启动的电机，请查看各行状态':!$('motion-ready').checked?'控制已开启 · 选择模式与目标，再勾选下方就绪确认':'已就绪 · 可逐台启动，或勾选电机后批量启动');
  $('motion-access').textContent=access;
  $('motion-access').classList.toggle('blocked',!!controlBlockReason()||!!nodes.length&&!eligible.length);
  $('stop-all').disabled=!state.connected;
  $('motion-events').innerHTML=(state.motion?.events||[]).slice(-4).reverse().map(e=>`<div class="${e.level==='error'?'state-error':''}">${esc(new Date(e.time*1000).toLocaleTimeString('zh-CN',{hour12:false}))} · ${esc(e.text)}</div>`).join('');
  if(!state.connected)ownsMotion=false;
}
async function startMotors(nodes,forceImpedance=false){
  await task(async()=>{
    if(!nodes.length)throw new Error('请先选择要启动的电机。');
    for(const n of nodes){const reason=controlBlockReason(n);if(reason)throw new Error(`ID ${n.id}：${reason}`);}
    if(!$('motion-ready').checked)throw new Error('请先确认运动空间与 ID 唯一。');
    const result=await api({op:'control',owner:controlOwner,ready:true,items:nodes.map(n=>motionItem(n,forceImpedance))});
    if(forceImpedance){for(const n of nodes)draft(n).mode='impedance';motionSignature='';}
    ownsMotion=true;toast((state.demo?'[演示] ':'')+result.message);
  });
}
async function stopMotion(request){
  try{const result=await api(request);toast(result.message,!result.verified);}
  catch(error){toast('停止请求未确认：'+error.message,true);}
  await refresh();
}
$('motion-rows').addEventListener('input',e=>{
  const row=e.target.closest('[data-motor]'),field=e.target.dataset.field;if(!row||!field)return;
  const n=state.nodes.find(n=>key(n)===row.dataset.motor),d=draft(n);
  const values=d.mode==='impedance'&&['target','duration'].includes(field)?impedanceDraft(n):d;
  values[field]=field==='checked'?e.target.checked:e.target.value;
  if(field==='mode'){
    d.target=d.mode==='position'?Number(n.position_deg.toFixed(3)):d.mode==='torque'?0:1;
    row.querySelector('[data-field=target]').value=d.mode==='impedance'?impedanceDraft(n).target:d.target;
    row.querySelector('.motion-unit').textContent=modeUnits[d.mode];
  }
  renderMotion();
  if(typeof renderImpedance==='function')renderImpedance();
});
$('motion-rows').addEventListener('click',e=>{
  const b=e.target.closest('[data-command]'),row=e.target.closest('[data-motor]');if(!b||!row)return;
  const n=state.nodes.find(n=>key(n)===row.dataset.motor);
  if(b.dataset.command==='start')startMotors([n]);
  if(b.dataset.command==='stop')stopMotion({op:'stop',port:n.port,id:n.id});
  if(b.dataset.command==='view'){selectedKey=key(n);render();$('monitor').scrollIntoView({behavior:'smooth'});}
  if(b.dataset.command==='impedance'){selectedKey=key(n);render();$('impedance-control').scrollIntoView({behavior:'smooth'});}
});
$('motion-check-all').addEventListener('change',e=>{
  for(const n of state.nodes.filter(n=>n.port===selectedPort))draft(n).checked=e.target.checked&&!controlBlockReason(n);
  motionSignature='';renderMotion();
});
$('start-checked').addEventListener('click',()=>startMotors(state.nodes.filter(n=>n.port===selectedPort&&draft(n).checked)));
$('stop-all').addEventListener('click',()=>stopMotion({op:'stop_all'}));
$('motion-ready').addEventListener('change',()=>{if(!$('motion-ready').checked)releaseControl();renderMotion();renderImpedance();});
for(const id of ['motion-policy','motion-speed','motion-torque'])$(id).addEventListener('input',renderMotion);
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&state.connected)stopMotion({op:'stop_all'});});
function releaseControl(){
  if(!ownsMotion)return;
  ownsMotion=false;
  fetch('/api/action',{method:'POST',keepalive:true,headers:{'Content-Type':'application/json','X-Console-Token':token},body:JSON.stringify({op:'control_release',owner:controlOwner})}).catch(()=>{});
}
document.addEventListener('visibilitychange',()=>{if(document.hidden){releaseControl();$('motion-ready').checked=false;$('drag-ready').checked=false;renderMotion();}});
window.addEventListener('pagehide',releaseControl);
async function heartbeat(){
  if(!heartbeatBusy&&state.connected&&($('motion-ready').checked||$('drag-ready').checked)&&!document.hidden){
    heartbeatBusy=true;
    try{await api({op:'control_heartbeat',owner:controlOwner});}catch(error){$('motion-ready').checked=false;$('drag-ready').checked=false;releaseControl();toast('控制心跳中断，主控将停止本页任务。',true);}
    finally{heartbeatBusy=false;}
  }
  setTimeout(heartbeat,250);
}
heartbeat();
new ResizeObserver(drawChart).observe($('chart'));
renderChannels();polling();
