export const inScope=(name,scope)=>scope==='both'||name.startsWith(scope+'_');
export const scopeLabel=scope=>({left:'左臂',right:'右臂',both:'双臂'})[scope];
export function connectedScope(state,config){
  if(!state.connected)return null;
  const present=new Set((state.nodes||[]).filter(n=>n.online&&Number.isFinite(n.age_ms)&&n.age_ms>=0&&n.age_ms<1500).map(n=>`${n.port}:${n.id}`));
  const has=side=>Object.entries(config.joints).some(([name,map])=>inScope(name,side)&&map.motor_id!==null&&present.has(`${map.port}:${map.motor_id}`));
  const left=has('left'),right=has('right');
  return left&&right?'both':left?'left':right?'right':null;
}
