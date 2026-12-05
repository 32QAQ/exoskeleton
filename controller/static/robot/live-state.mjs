// Pure display conversion. Never generates motor commands.
export const PERIOD_DEG=2359.296;
export const deltaDegrees=(value,reference)=>((value-reference+PERIOD_DEG/2)%PERIOD_DEG+PERIOD_DEG)%PERIOD_DEG-PERIOD_DEG/2;
export const displayAngle=(angle,map)=>{
  const value=angle-(map.reference_pose==='arms_down'?map.offset_deg:0);
  return Math.abs(value)<.05?0:value;
};
export class LivePose {
  constructor(){this.tracks=new Map();this.poses={};}
  update(state,config,now=performance.now()){
    const rows={};
    for(const [name,map] of Object.entries(config.joints)){
      const nodes=(state.nodes||[]).filter(n=>n.port===map.port&&n.id===map.motor_id),node=nodes.length===1?nodes[0]:null;
      const bus=state.buses?.[String(map.port)];
      let reason=!map.motor_id?'未映射':!state.connected?'未连接':!node?'未发现 ID':!node.online||!Number.isFinite(node.age_ms)||node.age_ms<0||node.age_ms>500?'反馈过期':node.fault!==0?'电机故障':!bus||['fault','tx_errors','rx_errors'].some(k=>bus[k]!==0)?'CAN 异常':!Number.isFinite(node.position_deg)?'读数无效':null;
      const referenceMatches=map.zero_motor_deg!==null&&(!map.reference_model||map.reference_model===node?.model)&&(!map.reference_firmware||map.reference_firmware===node?.firmware);
      if(map.reference_status==='uncertain')reason='零位结果待核对';
      if(reason){this.tracks.delete(name);rows[name]={valid:false,reason,angle:this.poses[name]??0,node};continue;}
      const identity=JSON.stringify([state.demo,map,node.model,node.firmware]);
      let track=this.tracks.get(name);
      if(!track||track.identity!==identity||now-track.time>1000){
        const angle=referenceMatches?map.direction*deltaDegrees(node.position_deg,map.zero_motor_deg)/map.ratio+map.offset_deg:this.poses[name]??map.offset_deg;
        track={identity,raw:node.position_deg,angle,time:now};
      }else{
        track.angle+=map.direction*deltaDegrees(node.position_deg,track.raw)/map.ratio;
        track.raw=node.position_deg;track.time=now;
      }
      this.tracks.set(name,track);this.poses[name]=track.angle;
      rows[name]={valid:true,angle:track.angle,node,reference:referenceMatches?'saved':'temporary',
        reason:state.demo?'模拟数据':referenceMatches?(map.reference_pose==='arms_down'?'实时 · 垂臂零位':'实时 · 参考已对齐'):'实时 · 临时相对参考'};
    }
    return {poses:{...this.poses},rows};
  }
  reset(){this.tracks.clear();this.poses={};}
}
