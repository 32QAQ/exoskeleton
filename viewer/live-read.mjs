import {LivePose,MAX_AGE_MS} from './live-pose.mjs';
export function initLive(view){
 const $=id=>document.getElementById(id),tracker=new LivePose();
 let live=true,epoch=0,stopped=false,received=0,result=null,packet=null,error='',controller=null,requestMs=0,frames=0;
 const rows=new Map(),labels={shoulder_1:'肩轴 1',shoulder_2:'肩轴 2',elbow:'肘',wrist:'腕'};
 for(const side of ['left','right'])for(const [key,label] of Object.entries(labels)){
  const name=side+'_'+key,element=document.createElement('div');element.className='live-joint';
  const caption=document.createElement('span'),value=document.createElement('b'),detail=document.createElement('small');
  caption.textContent=(side==='left'?'左':'右')+label;value.textContent='—';detail.textContent='等待反馈';
  element.append(caption,value,detail);$('live-joints').append(element);rows.set(name,{element,value,detail});
 }
 function paint(){
  if(!live)return;
  let fresh=0;const elapsed=performance.now()-received;
  for(const [name,row] of rows){
   const data=result?.rows[name],age=(data?.age_ms??Infinity)+elapsed;
   const valid=!error&&data?.valid&&age<=MAX_AGE_MS;
   if(valid)fresh++;
   row.element.classList.toggle('fresh',!!valid);
   if(Number.isFinite(data?.angle))row.value.textContent=data.angle.toFixed(1)+'°';
   row.detail.textContent=data?`ID ${data.id??'—'} · ${error?'连接中断':age>MAX_AGE_MS?'反馈过期 · 保持':data.reason}`:'等待实机关节数据';
  }
  $('live-message').textContent=error?'连接中断 · 保持最近姿态':!packet?'正在读取机械臂…':!packet.state.connected?'主控未连接 · 请在工作台连接并扫描':`实机已连接 · ${fresh}/8 轴有效 · ${packet.state.sample_hz?.toFixed(1)??'—'} Hz`;
  $('live-message').classList.toggle('error',!!error||!!packet&&fresh!==8);
  $('live-message').title=error;
  $('view').dataset.liveValid=String(fresh);
  $('view').dataset.liveTiming=JSON.stringify({requestMs,elapsed,upstreamMs:packet?.request_ms,ageMs:result?.rows.left_shoulder_1?.age_ms,frames,error});
 }
 function setLive(enabled){
  epoch++;controller?.abort();live=enabled;result=null;packet=null;error='';tracker.reset();
  $('live-source').classList.toggle('active',live);$('offline-source').classList.toggle('active',!live);
  $('live-panel').hidden=!live;view.setLive(live);paint();
 }
 $('live-source').onclick=()=>setLive(true);$('offline-source').onclick=()=>setLive(false);
 async function poll(){
  const generation=epoch,started=performance.now();
  try{
   if(!live)return;
   controller=new AbortController();const timeout=setTimeout(()=>controller.abort(),2000);
   let response,data;
   try{response=await fetch('/api/live',{cache:'no-store',signal:controller.signal});data=await response.json();}finally{clearTimeout(timeout);}
   if(stopped||generation!==epoch)return;
   if(!response.ok||!data.ok)throw Error(data.error||'无法读取实机');
   const now=performance.now();
   requestMs=now-started;result=tracker.update(data,requestMs,now);packet=data;received=now;error='';frames++;
   $('console-link').href=data.source+'/';
   view.setAngles(result.poses);paint();
  }catch(e){if(generation===epoch){error=e.message;tracker.reset();paint();}}
  finally{if(!stopped)setTimeout(poll,Math.max(20,100-(performance.now()-started)));}
 }
 const timer=setInterval(paint,150);
 addEventListener('pagehide',()=>{stopped=true;controller?.abort();clearInterval(timer);});
 setLive(true);poll();
}
