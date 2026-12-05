import {LivePose,displayAngle} from './live-state.mjs';
import {connectedScope,inScope,scopeLabel} from './arm-scope.mjs';
import {LiveDrag} from './live-drag.mjs';
const $=id=>document.getElementById(id);
const labels={shoulder_1:'肩部轴 1',shoulder_2:'肩部轴 2',elbow:'肘关节',wrist:'腕关节'};
const label=name=>(name.startsWith('left_')?'左':'右')+labels[name.replace(/^(left|right)_/,'')];
const readJSON=async url=>{const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),1800);try{const r=await fetch(url,{cache:'no-store',signal:controller.signal});if(!r.ok)throw Error('HTTP '+r.status);return await r.json();}finally{clearTimeout(timer);}};

export async function initLive(view){
  let config,revision='',lastReport=null,token='',latest=null,live=true,dirty=false,pending=false,stopped=false,calibrating=false;
  let lastScope=null;
  const tracker=new LivePose(),fields=new Map(),rows=new Map();
  const drag=new LiveDrag(action,text=>{$('live-drag-status').textContent=text;});
  async function action(request,keepalive=false){
    if(!token)token=(await readJSON('/api/session')).token;
    const r=await fetch('/api/action',{method:'POST',keepalive,headers:{'Content-Type':'application/json','X-Console-Token':token},body:JSON.stringify(request)});
    const data=await r.json();if(!r.ok||!data.ok)throw Error(data.error||'请求失败');return data.result;
  }
  function message(text,error=false){$('live-message').textContent=text;$('live-message').classList.toggle('error',error);}
  function acceptConfig(result){
    config=result.config;revision=result.revision;lastReport=result.last_calibration;tracker.reset();dirty=false;build();
    $('calibration-results').replaceChildren();
    if(lastReport){
      const summary=document.createElement('p');summary.textContent=lastReport.message;$('calibration-results').append(summary);
      for(const r of lastReport.results||[]){const row=document.createElement('div');row.textContent=`CAN${r.port} / ID ${r.id} · ${r.save_verified?'已设零并保存':r.zero_verified?'已设零，保存未确认':r.status==='not_started'?'未执行':'结果待核对'}${r.error?' · '+r.error:''}`;$('calibration-results').append(row);}
    }
    calibrationReady();
  }
  function calibrationNames(){const scope=$('calibration-scope').value;return Object.keys(config.joints).filter(n=>scope==='both'||n.startsWith(scope+'_'));}
  function calibrationReady(){
    if(!config)return;
    const names=calibrationNames();
    $('calibration-targets').textContent=names.map(n=>`ID ${config.joints[n].motor_id??'—'}`).join(' / ')+' · 按当前映射逐台设零';
    let issue=calibrating?'正在逐台设零、回读和保存，请保持姿势…':!latest?.connected?'请连接并扫描所选手臂的全部电机。':latest.demo?'演示数据不能写入真实零位。':!latest.allow_control?'当前连接未启用配置写入。':latest.motion?.active?.length||(latest.free_drag?.active?.length&&latest.free_drag.owner!==drag.owner)?'请先停止其他页面的综合控制和减阻任务。':dirty?'请先保存显示映射。':'';
    if(!issue)for(const name of names){
      const m=config.joints[name],nodes=(latest.nodes||[]).filter(n=>n.port===m.port&&n.id===m.motor_id),n=nodes[0],b=latest.buses?.[String(m.port)];
      if(nodes.length!==1||!n.online||!Number.isFinite(n.age_ms)||n.age_ms<0||n.age_ms>500||n.fault!==0||!Number.isFinite(n.position_deg)||!Number.isFinite(n.velocity_rpm)||Math.abs(n.velocity_rpm)>.15||!b||['fault','tx_errors','rx_errors'].some(k=>b[k]!==0)){issue=`等待 ${label(name)} / ID ${m.motor_id??'—'} 在线、静止且无错误。`;break;}
    }
    $('calibrate-zero').disabled=!!issue||pending||!$('calibration-confirm').checked;
    $('calibration-scope').disabled=calibrating;$('calibration-confirm').disabled=calibrating;$('preview-calibration').disabled=calibrating;
    $('calibration-status').textContent=issue||'已就绪：确认姿势后，写入并保存所选电机零位，同步垂臂显示参考。';
  }
  function build(){
    $('mapping').replaceChildren();$('live-joints').replaceChildren();fields.clear();rows.clear();
    for(const [name,map] of Object.entries(config.joints)){
      const row=document.createElement('div');row.className='live-joint '+(name.startsWith('right_')?'right-only':'left-only');
      const title=document.createElement('strong'),value=document.createElement('b'),status=document.createElement('small');
      title.textContent=label(name);value.textContent='0.0°';status.textContent=`CAN${map.port} / ID ${map.motor_id??'未映射'} · 等待反馈`;
      const stop=document.createElement('button');stop.textContent='停止此轴减阻';stop.disabled=true;
      stop.onclick=()=>guarded(()=>drag.stopAxis(map.port,map.motor_id));
      row.append(title,value,status,stop);$('live-joints').append(row);rows.set(name,{row,value,status,stop});
      const group=document.createElement('fieldset');group.className=name.startsWith('right_')?'right-only':'left-only';
      const legend=document.createElement('legend');legend.textContent=label(name);group.append(legend);
      const controls={};
      for(const [field,text,type,value,min,max,step] of [
        ['port','CAN','number',map.port,0,6,1],['motor_id','电机 ID','number',map.motor_id??'',1,126,1],
        ['direction','方向','select',map.direction],['ratio','外部倍率','number',map.ratio,.001,1000,.001],
        ['offset_deg','显示偏移 °','number',map.offset_deg,-3600,3600,.1]]){
        const container=document.createElement('label');container.textContent=text;
        const input=document.createElement(type==='select'?'select':'input');input.setAttribute('aria-label',label(name)+' '+text);
        if(type==='select')for(const [v,t] of [[1,'同向 +1'],[-1,'反向 −1']]){const option=document.createElement('option');option.value=v;option.textContent=t;input.append(option);}
        else{input.type=type;input.min=min;input.max=max;input.step=step;input.required=field!=='motor_id';}
        input.value=value;input.addEventListener('input',()=>{dirty=true;message('映射有未保存修改，点击“保存显示映射”后生效。');});
        container.append(input);group.append(container);controls[field]=input;
      }
      const zero=document.createElement('small');zero.className='zero-value';zero.textContent=map.reference_status==='uncertain'?'零位写入结果待核对；此轴暂不跟随':map.zero_motor_deg===null?'参考尚未对齐；首次反馈作为临时相对参考':`${map.reference_pose==='arms_down'?'垂臂校准 · ':''}已记录原始参考 ${map.zero_motor_deg.toFixed(3)}°`;
      group.append(zero);fields.set(name,controls);$('mapping').append(group);
    }
  }
  async function save(){
    const updated=structuredClone(config);
    for(const [name,controls] of fields)for(const [field,input] of Object.entries(controls)){
      if(!input.reportValidity())throw Error('请检查映射参数');
      updated.joints[name][field]=field==='motor_id'&&input.value===''?null:Number(input.value);
    }
    await drag.pause('映射已更新；点击“启用固定减阻”使用新映射');
    const result=await action({op:'visualization_save',config:updated});acceptConfig(result);message(result.message);
  }
  async function guarded(fn){if(pending)return;pending=true;calibrationReady();try{await fn();}catch(e){message(e.message,true);}finally{pending=false;calibrationReady();}}
  $('save-mapping').onclick=()=>guarded(save);
  $('capture-reference').onclick=()=>guarded(async()=>{
    if(dirty)await save();
    const names=Object.keys(config.joints).filter(n=>inScope(n,view.getScope()));
    const result=await action({op:'visualization_reference',joints:names});acceptConfig(result);
    message(result.message+(result.skipped.length?' 未在线或仍在移动的轴保持原参考。':''));
  });
  $('live-connect').onclick=()=>guarded(async()=>{
    await drag.pause('正在扫描电机…');
    if(!latest?.connected)await action({op:'connect'});
    const ports=[...new Set(Object.entries(config.joints).filter(([n,m])=>inScope(n,view.getScope())&&m.motor_id!==null).map(([,m])=>m.port))];
    for(const port of ports)await action({op:'scan',port});
    if(live)drag.resume();
    message('已连接并扫描；转动已映射电机即可查看模型跟随。');
  });
  function setSource(enabled){
    if(!enabled)drag.pause('离线预览 · 减阻已停止').catch(e=>message(e.message,true));
    else if(!live)drag.resume();
    live=enabled;view.setLive(enabled);
    if(live)view.setAngles(Object.fromEntries(Object.keys(config.joints).map(name=>[name,tracker.poses[name]??config.joints[name].offset_deg])));
    $('live-source').classList.toggle('active',live);$('offline-source').classList.toggle('active',!live);
    $('live-pane').hidden=!live;$('offline-pane').hidden=live;
    $('source-badge').textContent=live?'实机反馈 → 模型':'离线预览 · 不下发';
    if(!live)$('connection-status').textContent='离线预览 · 不发送电机目标';
  }
  $('live-source').onclick=()=>setSource(true);$('offline-source').onclick=()=>setSource(false);
  $('live-drag-start').onclick=()=>guarded(async()=>{await drag.pause();setSource(true);drag.resume();});
  $('live-drag-stop').onclick=()=>guarded(()=>drag.pause());
  $('preview-calibration').onclick=()=>{setSource(false);view.showCalibrationPose();$('source-badge').textContent='校准姿势示范 · 伸直向下';};
  $('calibration-scope').onchange=()=>{$('calibration-confirm').checked=false;calibrationReady();view.selectScope($('calibration-scope').value).catch(e=>message(e.message,true));};
  $('calibration-confirm').onchange=calibrationReady;
  $('calibrate-zero').onclick=()=>guarded(async()=>{
    calibrating=true;calibrationReady();
    try{
      await drag.pause('零位校准期间减阻暂停；完成后可重新启用');
      const result=await action({op:'visualization_calibrate_zero',pose:'arms_down',scope:$('calibration-scope').value,confirmed:$('calibration-confirm').checked});
      acceptConfig(result);latest=await readJSON('/api/state');tracker.update(latest,config);setSource(true);await drag.pause('校准完成；点击“启用固定减阻”继续');message(result.message,!result.complete);
    }catch(error){
      latest=null;try{acceptConfig(await readJSON('/api/visualization'));}catch{}throw error;
    }finally{calibrating=false;$('calibration-confirm').checked=false;calibrationReady();}
  });
  try{const result=await readJSON('/api/visualization');acceptConfig(result);if(result.config_error)message('映射文件需检查：'+result.config_error,true);}
  catch(error){message('无法读取三维映射：'+error.message,true);return;}
  setSource(true);
  async function poll(){
    if(stopped)return;
    try{
      if(calibrating)return;
      latest=await readJSON('/api/state');
      if(calibrating)return;
      if(!pending&&latest.visualization_revision&&latest.visualization_revision!==revision)acceptConfig(await readJSON('/api/visualization'));
      if(live&&!pending)await view.autoSelect(connectedScope(latest,config));
      const scope=view.getScope();
      if(scope!==lastScope){lastScope=scope;$('calibration-scope').value=scope;$('calibration-confirm').checked=false;}
      const names=Object.keys(config.joints).filter(n=>inScope(n,scope));
      $('live-scope').textContent=scopeLabel(scope)+'映射：'+names.map(n=>'ID '+(config.joints[n].motor_id??'—')).join(' / ');
      const result=tracker.update(latest,config);
      calibrationReady();
      if(live){
        view.setAngles(Object.fromEntries(Object.entries(result.rows).map(([name,info])=>[name,info.angle])));
        let valid=0,total=0;
        for(const [name,info] of Object.entries(result.rows)){
          const row=rows.get(name),map=config.joints[name];if(!row)continue;
          row.value.textContent=displayAngle(info.angle,map).toFixed(1)+'°';row.row.classList.toggle('fresh',info.valid);
          row.status.textContent=`CAN${map.port} / ID ${map.motor_id??'—'} · ${info.reason}${info.node?.age_ms!=null?' · '+Math.round(info.node.age_ms)+' ms':''}`;
          const assist=latest.free_drag?.active?.find(c=>c.follow&&c.port===map.port&&c.id===map.motor_id);
          if(assist?.phase)row.status.textContent+=' · '+assist.phase;
          row.stop.disabled=!latest.free_drag?.active?.some(c=>c.follow&&c.port===map.port&&c.id===map.motor_id)||pending;
          if(inScope(name,scope)){total++;if(info.valid)valid++;}
        }
        $('connection-status').textContent=latest.demo?`模拟数据 · ${valid}/${total} 轴有反馈`:latest.connected?`${scopeLabel(scope)}实机跟随 · ${valid}/${total} 轴有效`:'RDK 未连接 · 模型保持最近姿态';
        $('capture-reference').disabled=!valid||latest.demo||pending;
        if(!pending)await drag.sync(latest,scope);
      }
    }catch(error){
      latest=null;calibrationReady();
      await drag.pause('连接中断，减阻已停止；请重新启用').catch(()=>{});
      tracker.update({connected:false},config);
      if(live){$('connection-status').textContent='连接中断 · 模型保持最近姿态';for(const {row,status} of rows.values()){row.classList.remove('fresh');status.textContent='反馈中断 · 保持最近姿态';}}
      $('capture-reference').disabled=true;
    }finally{if(!stopped)setTimeout(poll,120);}
  }
  addEventListener('pagehide',()=>{stopped=true;drag.leave().catch(()=>{});});
  poll();
}
