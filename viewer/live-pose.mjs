// Encoder -> URDF conversion only. This module never sends motor commands.
export const MAX_AGE_MS=500, PERIOD_DEG=2359.296;
export const JOINTS=['shoulder_1','shoulder_2','elbow','wrist'];
const delta=(value,reference)=>((value-reference+PERIOD_DEG/2)%PERIOD_DEG+PERIOD_DEG)%PERIOD_DEG-PERIOD_DEG/2;
export class LivePose {
 constructor(){this.tracks=new Map();}
 reset(){this.tracks.clear();}
 update(packet,requestMs=0,now=performance.now()){
  const {state,visualization,source}=packet, rows={}, poses={};
  if(state?.app!=='hightorque-console'||state?.backend!=='socketcan'||state?.demo!==false)throw Error('未收到 RDK 实机数据');
  if(visualization?.config_error||!visualization?.revision||visualization.revision!==state.visualization_revision)throw Error('关节映射尚未同步');
  for(const side of ['left','right']){
   let armValid=true;const candidates=[];
   for(const key of JOINTS){
    const name=side+'_'+key,map=visualization.config?.joints?.[name];
    const matches=map?(state.nodes||[]).filter(n=>n.port===map.port&&n.id===map.motor_id):[],node=matches.length===1?matches[0]:null;
    const bus=state.buses?.[String(map?.port)],age=Number.isFinite(node?.age_ms)?node.age_ms+requestMs:Infinity;
    const mappingValid=map&&[map.zero_motor_deg,map.offset_deg,map.ratio,map.direction].every(Number.isFinite)&&map.ratio>0&&[-1,1].includes(map.direction)&&map.reference_status==='verified';
    let reason=!state.connected?'主控未连接':!map?'缺少关节映射':!node?'电机未在线':!node.online||node.age_ms<0||!Number.isFinite(age)||age>MAX_AGE_MS?'反馈过期':node.fault!==0?'电机故障':!bus||['fault','tx_errors','rx_errors'].some(k=>bus[k]!==0)?'CAN 异常':!Number.isFinite(node.position_deg)?'读数无效':!mappingValid?'零位待核对':map.reference_model!==node.model||map.reference_firmware!==node.firmware?'电机型号或固件与参考不符':null;
    rows[name]={valid:!reason,reason:reason||'实时',id:map?.motor_id,age_ms:age,raw:node?.position_deg};
    if(reason){armValid=false;continue;}
    const identity=JSON.stringify([source,visualization.revision,map,node.model,node.firmware]);
    const previous=this.tracks.get(name);
    const angle=previous&&previous.identity===identity&&now-previous.time<=1000
     ?previous.angle+map.direction*delta(node.position_deg,previous.raw)/map.ratio
     :map.direction*delta(node.position_deg,map.zero_motor_deg)/map.ratio+map.offset_deg;
    candidates.push({name,angle,raw:node.position_deg,identity,time:now});
   }
   // Keep the entire arm together when one joint drops out.
   for(const key of JOINTS){const name=side+'_'+key;if(!armValid){this.tracks.delete(name);if(rows[name].valid)rows[name].reason='同侧反馈不完整 · 保持';}}
   if(armValid)for(const track of candidates){this.tracks.set(track.name,track);poses[track.name]=track.angle;rows[track.name].angle=track.angle;}
  }
  return {poses,rows};
 }
}
