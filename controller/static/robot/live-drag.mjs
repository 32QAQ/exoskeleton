// A browser session owns one set of fixed joint presets. Stopped axes stay stopped
// until an explicit new run; polling and heartbeats never restart them.
export class LiveDrag {
  constructor(action, status, owner=globalThis.crypto.randomUUID()) {
    this.action=action;this.status=status;this.owner=owner;
    this.enabled=true;this.scope=null;this.attempted=false;this.targets=[];this.chain=Promise.resolve();
  }
  queue(fn){const result=this.chain.then(fn);this.chain=result.catch(()=>{});return result;}
  async release(){
    if(this.targets.length){await this.action({op:'control_release',owner:this.owner});this.targets=[];}
  }
  pause(reason='减阻已停止；点击“启用固定减阻”可重新运行'){
    this.enabled=false;this.status(reason);
    return this.queue(()=>this.release());
  }
  resume(){this.enabled=true;this.attempted=false;this.scope=null;this.status('等待在线映射电机静止后启动固定减阻…');}
  sync(state,scope){return this.queue(async()=>{
    if(!this.enabled)return;
    if(!state?.connected){if(this.attempted){this.enabled=false;await this.release();this.status('连接中断，减阻已停止；请重新启用');}return;}
    if(state.demo||!state.allow_control){this.status('当前连接不启用真实电机减阻');return;}
    if(this.scope!==scope){await this.release();this.scope=scope;this.attempted=false;}
    const drag=state.free_drag||{};
    if(this.attempted){
      const running=drag.owner===this.owner?(drag.active||[]).filter(c=>c.follow):[];
      if(!running.length){this.enabled=false;this.targets=[];this.status('减阻已停止'+(drag.last_result?.reason?'：'+drag.last_result.reason:'')+'；请重新启用');return;}
      await this.action({op:'control_heartbeat',owner:this.owner});
      const settling=running.filter(c=>c.motion_state==='settling').length;
      const confirming=running.filter(c=>c.motion_state==='confirming').length;
      const rt=drag.realtime,axes=rt?.axes?.filter(a=>a.active)||[];
      const rate=axes.length?` · C++ 控制 ${Math.min(...axes.map(a=>a.tx_hz)).toFixed(0)} Hz / 反馈 ${Math.min(...axes.map(a=>a.rx_hz)).toFixed(0)} Hz · 目标 ${rt.target_hz} Hz`:'';
      this.status(`固定减阻运行中 · ID ${running.map(c=>c.id).join(' / ')} · 起步消抖 100 ms / 补偿最长 100 ms${rate}${confirming?` · ${confirming} 轴起步消抖中`:''}${settling?` · ${settling} 轴撤力等待稳定`:''}${running.length<this.targets.length?' · 已停止的轴保持停止':''}`);
      return;
    }
    // Wait for discovery and a quiet starting posture. Model/ID matching is
    // checked again by the server and the CAN process before actuation.
    const ids=scope==='left'?[1,2,3,4]:scope==='right'?[6,7,8,9]:[1,2,3,4,6,7,8,9];
    const nodes=(state.nodes||[]).filter(n=>n.port===0&&ids.includes(n.id)&&n.online);
    if(!nodes.length||!drag.motors)return;
    if(nodes.some(n=>Math.abs(n.velocity_rpm)>.15||n.age_ms>500)){this.status('等待映射电机静止后自动启动减阻…');return;}
    this.attempted=true;
    try{
      const result=await this.action({op:'visualization_drag_start',scope,owner:this.owner});
      this.targets=result.targets||[];
      if(!this.enabled){await this.release();return;}
      if(!this.targets.length)this.attempted=false;
      this.status(this.targets.length?`固定减阻已启动 · ID ${this.targets.map(t=>t.id).join(' / ')} · 起步消抖 100 ms / 补偿最长 100 ms`:result.message);
    }catch(error){this.enabled=false;this.status('自动减阻未启动：'+error.message+'；处理后点击“启用固定减阻”');}
  });}
  async stopAxis(port,id){
    await this.queue(async()=>{
      await this.action({op:'stop',port,id});
      this.status(`ID ${id} 减阻已停止，其他轴继续`);
    });
  }
  leave(){this.enabled=false;return this.action({op:'control_release',owner:this.owner},true);}
}
