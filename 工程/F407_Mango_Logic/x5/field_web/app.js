'use strict';
const $ = id => document.getElementById(id);
const meter=document.createElement('canvas');meter.width=32;meter.height=18;
const meterCtx=meter.getContext('2d',{willReadFrequently:true});
const txt = (id,value) => { $(id).textContent = value; };
const num = (v,unit='') => typeof v==='number' && Number.isFinite(v) ? Math.round(v*10)/10+unit : '—';
const words={READY:'待命',RUN:'运行中',STOPPING:'停车中',STOPPED:'已停',DONE:'已结束',OTHER_ACTIVE:'其他任务运行中',WAIT:'等待反馈',
  detected:'已识别',no_target:'当前画面没有绿果',awaiting_inference:'等待推理',camera_unavailable:'相机无新帧',
  unknown_height:'果心在两个已测高度窗之外',insufficient_support:'果面有效深度像素不足',mixed_depth:'果面深度不一致',
  depth_pending:'等待果面深度',out_of_reach:'当前行程够不到',no_measured_station_ahead:'前方还没有可达停车点',
  awaiting_observed_motion:'等待同一颗果的运动轨迹',reachable_on_route:'前方有可达停车点',
  unverified_grasp_window:'待对正爪心窗口',outside_depth_calibration:'超出当前深度标定区间',
  wait:'候车',scout:'巡查',approach:'驶向目标',station:'停车确认',picking:'采摘中',done:'完成',fault:'故障',
  SCANNING:'巡航找果中',SLOWDOWN_STOP:'准备降速',SLOW_APPROACH:'低速逼近观察',RESUME_STOP:'恢复巡航前停车',BRAKING:'制动停车中',
  SETTLING:'停稳静帧复核',ALIGN_MICRO_JOG:'点动微调对位',PICKING:'执行机械臂抓取',RESUMING:'恢复剩余横移',
  DONE:'已完成',ABORTED:'已停车中止',ERROR:'异常中止',
  success:'已摘下',empty:'抓空',pending:'待判定',skipped:'已跳过',unknown_result:'结果未知',IDLE:'待命',
  running:'训练中',starting:'准备训练',complete:'已完成',cancelled:'已取消',failed:'失败',
  LEFT:'车左',RIGHT:'车右',FORWARD:'车头正前',FRONT:'车头正前',RIDGES:'垄间',OPEN:'空地'};
const tr = s => words[s] || s || '—';
const mark = n => n===1||n==='high'?'上果':n===2||n==='low'?'下果':n===3||n==='intermediate'?'中间果':'高度待定';
function elem(tag,text,cls){const e=document.createElement(tag);if(text!=null)e.textContent=text;if(cls)e.className=cls;return e;}
const button=(label,fn)=>{const b=elem('button',label);b.onclick=fn;return b;};
let data=null, selectedRun=null, selectedTarget=0, viewDepth=false, displayed=null, targetIndex=0;
let control=null, controlAt=0, movementPending=false, stopRequests=0, controlUnavailable=true;
let powerPending=false, fwPending=false;
let clickVersion=0, spentGeneration=null, spentUntil=0, waitingGeneration=null, waitingUntil=0;
let frozen=null, boxes=[], drag=null, req=0, desired='', toastTimer;
function toast(text){txt('toast',text);$('toast').classList.add('show');clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').classList.remove('show'),5500);}
async function requestJSON(url,options,timeout){
  const controller=new AbortController(), timer=setTimeout(()=>controller.abort(),timeout);
  try{
    const response=await fetch(url,{cache:'no-store',...options,signal:controller.signal});
    const out=await response.json();
    if(!response.ok)throw Error(out.error||response.statusText);
    return out;
  }finally{clearTimeout(timer);}
}
async function send(name,body={}){
  const boot=document.documentElement.dataset;
  const embedded=boot.fieldSession&&!boot.fieldSession.startsWith('__')?boot.fieldSession:null;
  const token=control?.token||data?.token||embedded;
  if(!token)throw Error('工作台尚未连接，本次指令未发送');
  const motion=['start','jog','forward','train-loop','stop','torque'].includes(name);
  const sameSession=!control||control.token===embedded;
  const stopURL=control?.stop_url||(sameSession&&boot.stopUrl);
  const motionURL=control?.motion_url||(sameSession&&boot.motionUrl);
  const direct=motion&&(name==='stop'?stopURL:motionURL);
  const dedicated=direct&&/^http:\/\/127\.0\.0\.1:\d+\/actions(?:\/stop)?$/.test(direct);
  const url=dedicated?(name==='stop'?direct:direct+'/'+name):'/actions/'+name;
  const options=dedicated?
    {headers:{'Content-Type':'text/plain'},body:JSON.stringify({...body,token}),credentials:'omit'}:
    {headers:{'Content-Type':'application/json','X-Field-Session':token},body:JSON.stringify(body)};
  try{return await requestJSON(url,{method:'POST',priority:motion?'high':'auto',...options},motion?2200:12000);}
  catch(e){if(e.name==='AbortError'||e instanceof TypeError)
    throw Error(motion?'控制请求未收到回执，执行结果未知，请查看底盘状态或点停止':'工作台请求未收到回执，请刷新查看结果');
    throw e;}
}
function freshControl(){return control&&!controlUnavailable&&performance.now()-controlAt<2000;}
async function stopNow(){
  const version=++clickVersion;
  waitingGeneration=control?.ticket?.generation??null;
  waitingUntil=performance.now()+3000;
  ++stopRequests;
  try{
    const response=send('stop');
    toast('正在发送停车指令');
    const out=await response;
    if(version===clickVersion)toast(out.result?.message||'工作台已收到停车指令');
  }catch(e){if(version===clickVersion)toast(e.message);}
  finally{--stopRequests;controls();pollControl();}
}
function moveUnavailable(name,direction){
  if(!freshControl())return '没有新鲜的底盘状态，本次动作未发送';
  if(movementPending||stopRequests||blockedTicket())return '上一项操作正在处理，本次动作未发送';
  const c=control.chassis;
  if(!c.port_open||c.connected===false)return '底盘离线，本次动作未发送';
  if(name==='torque'){
    if(!c.jog_torque_max_ma)return '当前固件未报告电流调节能力';
    if(!$('torqueCurrent').checkValidity())return '请输入范围内的闭环堵转电流';
    return c.can_set_torque?'':c.torque_wait||'底盘尚不能设置闭环电流';
  }
  if(c.training_active)return c.training_message||'正在往返训练，可点立即停车结束';
  if(c.fw_ready===false&&(name==='start'||name==='jog'||name==='right2200'||name==='forward'||name==='train-loop'))
    return '底层四轮 X 固件参数尚未同步完成，请等待或点击「切 X 固件并写 5A 参数」';
  if(name==='start'&&!control.x5)return 'X5 离线，巡采未启动';
  if(name==='train-loop'&&!c.train_supported)return '当前底盘固件未报告往返训练能力';
  if(name==='train-loop'&&c.scored_training_supported!==true)return '等候支持五轮评分的底盘固件';
  if(name==='train-loop'&&c.train_adaptive_mm!==3000)return '等候支持 3 米逐趟调速的底盘固件';
  if(name==='train-loop'&&!c.can_set_torque)return c.torque_wait||'底盘尚未确认可以开始训练';
  const manualJog=name==='jog'||name==='right2200';
  if(manualJog&&!$('jogSpeed').checkValidity())return '请输入范围内的横移速度（整数 mm/s）';
  if(name==='jog'&&$('autoPick').checked){
    if($('autoPickMode').value==='align'){
      if(control.auto_pick?.active)return '对位试车正在运行中，请先点击停止';
      if(!control.x5)return 'X5 离线，无法启动对位试车';
      if(!$('jawOffset').checkValidity())return '请输入有效的爪心偏移（100～300 mm）';
    }else if(!c.jog_auto_pick)return '当前固件未报告 X5 横移自动抓取能力';
  }
  if((name==='train-loop'||name==='right2200')&&!$('rearOver').checkValidity())return '请填写车尾突出量（0～200 的整数，单位 mm）';
  if(name==='right2200'&&!c.jog_right2200_supported)return '当前固件未报告支持单次右移 2.2 米';
  if((name==='right2200'||(name==='jog'&&$('jogGuide').value==='ridge'))&&!c.ridge_jog_supported)return '当前固件未报告沿垄居中横移能力';
  const allowed=name==='start'?c.can_start:name==='forward'?c.can_calibrate_forward:name==='train-loop'?c.can_set_torque:c.can_jog;
  if(!allowed)return '当前底盘无法启动这项动作，'+(actionText(c)||tr(c.route?.state)||'请查看车辆状态');
  if(name==='jog'){
    const distance=$('mm').valueAsNumber;
    const [min,max]=jogBounds(c,direction);
    if(!Number.isInteger(distance)||distance<min||(max!=null&&distance>max))
      return max==null?'请输入至少 '+min+' mm 的整数横移距离':'请输入 '+min+'～'+max+' mm 的横移距离';
    if(jogNeedsRearOverhang(c,direction,distance)&&!$('rearOver').checkValidity())
      return '请填写车尾突出量（0～200 的整数，单位 mm）';
  }
  return '';
}
async function move(name,body={}){
  const reason=moveUnavailable(name,body.direction);
  if(reason){toast(reason);return;}
  const version=++clickVersion,ticket=control.ticket;
  movementPending=true;spentGeneration=ticket.generation;spentUntil=performance.now()+3000;
  try{const response=send(name==='right2200'?'jog':name,{...body,ticket});controls();
    const out=await response;
    if(version===clickVersion)toast(out.result?.message||'工作台已受理本次动作');
  }catch(e){if(version===clickVersion)toast(e.message);}
  finally{movementPending=false;controls();pollControl();}
}
function blockedTicket(){
  const g=control?.ticket.generation;
  const now=performance.now();
  return (g===waitingGeneration&&now<waitingUntil)||(g===spentGeneration&&now<spentUntil);
}
$('start').onclick=()=>move('start');$('forward').onclick=()=>move('forward');
$('stop').onclick=$('quickStop').onclick=stopNow;
$('readPower').onclick=async()=>{
  if(powerPending||!freshControl()||!control.chassis.can_read_power)return;
  powerPending=true;controls();
  try{await send('wheel-power');toast('已申请四轮电参，等候板端回读');}
  catch(e){toast(e.message);}finally{powerPending=false;controls();pollControl();}
};
$('torqueApply').onclick=()=>move('torque',{ma:$('torqueCurrent').valueAsNumber});
if($('fwSwitchX'))$('fwSwitchX').onclick=async()=>{
  if(fwPending||!freshControl())return;
  const val=$('fwTarget')?.value||'all';
  const body=val==='all'?{}:{id:Number(val)};
  fwPending=true;controls();
  try{const out=await send('wheel-fw-x',body);toast(out.result?.message||'已发送 X 固件切换指令');}
  catch(e){toast(e.message);}finally{fwPending=false;controls();pollControl();}
};
$('torqueCurrent').oninput=controls;
$('jogGuide').onchange=controls;
function jogBounds(chassis,direction){
  const [min,max]=chassis.jog_range_mm||[20,200];
  const shortMax=Math.min(1000,max);
  return [min,chassis.jog_long?null:chassis.jog_right_max_mm??shortMax];
}
function selectedJogSpeed(){
  const speed=$('jogSpeed');
  return speed.disabled||!speed.value?undefined:speed.valueAsNumber;
}
function jogNeedsRearOverhang(chassis,direction,distance){
  return $('jogGuide').value==='ridge' || selectedJogSpeed()>100 ||
    ((chassis.jog_long||chassis.jog_right_max_mm!=null)&&distance>1000);
}
function jogMode(){
  if(!$('autoPick').checked)return {};
  const mode=$('autoPickMode').value;
  return {auto_pick:true,auto_pick_mode:mode,
    jaw_offset_mm:mode==='align'?$('jawOffset').valueAsNumber:undefined};
}
for(const dir of ['left','right']) $(dir).onclick=()=>{
  const mm=$('mm').valueAsNumber;
  const body={direction:dir,mm,guide:$('jogGuide').value,speed_mm_s:selectedJogSpeed(),...jogMode()};
  const chassis=control?.chassis||{};
  if(jogNeedsRearOverhang(chassis,dir,mm))
    body.rear_mm=$('rearOver').valueAsNumber;
  return move('jog',body);
};
$('right2200').onclick=()=>{
  const body={direction:'right',mm:2200,guide:'ridge',rear_mm:$('rearOver').valueAsNumber,
    speed_mm_s:selectedJogSpeed()};
  return move('right2200',body);
};
$('autoPick').onchange=$('autoPickMode').onchange=$('jawOffset').oninput=controls;
if($('rollingPickToggle'))$('rollingPickToggle').onchange=async e=>{
  const enabled=e.target.checked;
  try{const r=await send('rolling-pick',{enabled});toast(r.result?.message||(enabled?'已开启移动中连续采摘':'已关闭移动中连续采摘'));}
  catch(err){e.target.checked=!enabled;toast(err.message);}
  finally{pollControl();}
};
if($('leanApply'))$('leanApply').onclick=async()=>{
  try{const mm=Math.max(0,Math.min(80,Math.round($('leanMm').valueAsNumber||0)));
    const r=await send('chassis-lean',{mm});toast(r.result?.message||'已应用靠垄偏置 '+mm+' mm');}
  catch(e){toast(e.message);}finally{pollControl();}
};
if($('leanReset'))$('leanReset').onclick=async()=>{
  if($('leanMm'))$('leanMm').value='0';
  try{const r=await send('chassis-lean',{mm:0});toast(r.result?.message||'已回中靠垄偏置');}
  catch(e){toast(e.message);}finally{pollControl();}
};
$('trainLoop').onclick=()=>move('train-loop',{rear_mm:$('rearOver').valueAsNumber,adaptive:true});
$('rearOver').oninput=controls;
$('jogSpeed').oninput=controls;
function controls(){
  const c=control?.chassis||{};
  if(c.connected&&c.ridge_jog_supported===false&&$('jogGuide').value==='ridge')$('jogGuide').value='auto';
  $('readPower').disabled=powerPending||!freshControl()||!c.can_read_power;
  $('torqueCurrent').max=c.jog_torque_max_ma||5000;
  const torqueReason=moveUnavailable('torque');
  $('torqueApply').disabled=Boolean(torqueReason);
  $('torqueApply').title=torqueReason;
  renderTorque(c);
  if($('fwSwitchX')){
    const sel=$('fwTarget')?.value||'all';
    const fwAllowed=sel==='all'?c.can_switch_fw_all:c.can_switch_fw;
    $('fwSwitchX').disabled=fwPending||!freshControl()||!fwAllowed;
  }
  renderFwSync(c);
  const [min,rightMax]=jogBounds(c,'right');
  const [,leftMax]=jogBounds(c,'left');
  $('mm').min=min;$('mm').max=rightMax??'';
  $('jogSpeed').disabled=c.jog_speed_max_mm_s==null;
  if(c.jog_speed_max_mm_s!=null)$('jogSpeed').max=c.jog_speed_max_mm_s;
  txt('jogBounds',rightMax==null?'左右横移最小 '+min+' mm':'左移 '+min+'～'+leftMax+' mm，右移 '+min+'～'+rightMax+' mm');
  const slip=c.slip_milli;
  const heading=c.training_active&&c.training_heading?.active?c.training_heading:null;
  txt('loopStatus',[c.training_message,heading&&('锁定航向 '+num(heading.yaw_deg,'°')),
      slip&&('侧滑系数（毫米/米）　左移 '+slip[0]+'　右移 '+slip[1])].filter(Boolean).join(' · '));
  renderTrials(c.trials);
  renderAutoPick(c,control?.auto_pick||data?.auto_pick,data?.vision);
  if($('rollingPickToggle')){
    $('rollingPickToggle').disabled=!freshControl()||!c.rolling_pick_supported||!c.can_start;
    if(c.rolling_pick_enabled!=null)$('rollingPickToggle').checked=Boolean(c.rolling_pick_enabled);
  }
  if($('leanApply'))$('leanApply').disabled=!freshControl()||!c.lean_supported;
  if($('leanReset'))$('leanReset').disabled=!freshControl()||!c.lean_supported;
  if(typeof renderStaticControls==='function')renderStaticControls(c);
  for(const [id,action] of [['start','start'],['left','jog'],['right','jog'],['right2200','right2200'],['forward','forward'],['trainLoop','train-loop']]){
    const reason=moveUnavailable(action, id);
    $(id).dataset.available=String(!reason);
    $(id).title=reason;
  }
}
function renderAutoPick(c,ap,v){
  const el=$('autoPickStatus'), enabled=$('autoPick').checked;
  const align=enabled&&$('autoPickMode').value==='align';
  $('alignOffset').hidden=!align;
  if(!align){
    const r=c.route;
    const phase=['idle','scout','approach','station','picking','done','fault','wait'][r?.phase];
    el.textContent=enabled&&r?.fresh&&r.kind==='patrol'&&r.run_id?
      tr(phase)+' · '+num(r.s_mm)+' / '+num(r.goal_mm,' mm'):
      enabled?'横移启动后由 X5 自主识别和抓取':'';
    return;
  }
  const mr=v?.motor_ref;
  const offset=$('jawOffset')?.valueAsNumber||200;
  const mx=mr?.motor_x_mm??ap?.motor_x_mm;
  const jx=Number.isFinite(mx)?Math.round((mx+offset)*10)/10:ap?.jaw_x_mm;
  const refText=Number.isFinite(mx)?('电机 X='+(mr?.motor_measured?'实测 ':'默认 ')+mx+'mm → 爪心 X='+(jx>=0?'+':'')+jx+'mm'):'等待电机参照';
  const rs=ap?.ridge_status;
  const ridgeText=(rs&&(rs.front_mm!=null||rs.rear_mm!=null))?(' · 沿垄 F/B='+(rs.front_mm??'—')+'/'+(rs.rear_mm??'—')+'mm'+(rs.arm_phase?' · 臂 '+tr(rs.arm_phase):'')):'';
  if(!ap||ap.phase==='IDLE'){
    el.textContent=refText+ridgeText;
    return;
  }
  const tgt=ap.last_target?(' · 目标 '+mark(ap.last_target.mark)+' dx='+num(ap.last_target.dx_jaw_mm,'mm')+' st='+num(ap.last_target.stroke_mm,'mm')):'';
  el.textContent=tr(ap.phase)+' · '+num(ap.traveled_mm,'/')+ap.total_mm+'mm · 对位 '+ap.aligned_count+' / 跳过 '+ap.skipped_count+tgt+ridgeText+' · '+ap.last_message;
}
function renderTrials(trial){
  const box=$('trialScores');
  if(!trial){box.textContent='';return;}
  const seconds=ms=>Number.isFinite(ms)?(ms/1000).toFixed(3)+' s':'—';
  const degrees=angle=>Number.isFinite(angle)?angle.toFixed(2)+'°':'—';
  const targetMs=trial.target_ms??trial.ranking?.target_ms??8000;
  const yawTarget=trial.yaw_target_deg??trial.ranking?.yaw_target_deg;
  const deadline=ms=>(ms/1000)+' 秒';
  const lines=trial.reports.map((r,i)=>{
    const m=r.metrics||{};
    const p=r.params||{};
    const legTarget=deadline(r.target_ms??m.target_ms??targetMs);
    const why={'YAW LIMIT':'实测航向超限','YAW RECOVERY':'行进纠偏未恢复','ALIGN YAW LIMIT':'对正时航向超限',
      'RIDGE CLEARANCE':'垄边净距不足','ALIGN CLEARANCE':'对正时未确认两侧净距',
      'ALIGN RANGE':'对正超过允许时间或行程','ALIGN RANGES':'缺少成对激光测距',
      'START NO TRACTION':'底盘已发起步指令，四轮实测运动未达到起步条件','RIDGE COVERAGE':'垄边净距测量不足',
      'IMU':'航向数据过期','CAN':'轮驱动回报异常','OVERSHOOT':'轮里程越过终点','END':'评分采样不足'};
    const setting=Number.isFinite(p.speed_mm_s)?'　限速 '+p.speed_mm_s+' mm/s，侧滑 '+num(p.slip_milli)+'‰，航向补偿 '+num(p.trim_cdeg_s/100,'°/s'):'';
    const overtime=r.excluded?.includes('overtime');
    const stopReason=r.reason&&r.reason!=='END'?' · '+(why[r.reason]||r.reason):'';
    const result=r.eligible?num(r.score)+' 分':overtime?'无效 · 超过 '+legTarget+stopReason:'未计分 · '+(why[r.reason]||r.reason);
    const legYawTarget=r.yaw_target_deg??m.yaw_target_deg??yawTarget;
    const yawMiss=(r.within_yaw_target??m.within_yaw_target)===false&&Number.isFinite(legYawTarget)?
      '（超过 '+num(legYawTarget,'°')+'）':'';
    return elem('p','第 '+(Math.floor(i/2)+1)+' 轮 '+tr(r.direction)+'　'+
      result+'　'+seconds(m.duration_ms)+
      (!overtime&&(r.within_target??m.within_target)===false?'（超过 '+legTarget+'）':'')+
      '　最大偏航 '+degrees(m.yaw_peak_deg)+yawMiss+'　前后净距差 RMS '+num(m.gap_diff_rms_mm,' mm')+
      '　最小测得净距 '+num(m.min_gap_mm,' mm')+setting);
  });
  if(trial.adaptive&&trial.completed_pairs!=null){
    const yawGoal=Number.isFinite(yawTarget)?' · 偏航目标 ±'+num(yawTarget,'°'):'';
    lines.unshift(elem('p','已记录 '+trial.completed_pairs+'/5 轮 · 每程 '+trial.goal_mm+' mm / '+deadline(targetMs)+yawGoal+' · 闭环电流 '+trial.current_ma+' mA'));
    for(const side of ['RIGHT','LEFT']){
      const best=trial.ranking?.best?.[side]||trial.ranking?.directions?.[side]?.best_so_far;
      if(best?.params?.speed_mm_s)lines.push(elem('p',tr(side)+'当前最佳 · 限速 '+best.params.speed_mm_s+' mm/s · '+
        (best.replicates>=2?'重复达标':'待复测')));
    }
    const predicted=[...(trial.plans||[])].reverse().find(p=>p.prediction);
    if(predicted)lines.push(elem('p','最近一次参数预测 · '+tr(predicted.direction)+' · 预计 '+seconds(predicted.prediction.duration_ms)+
      (Number.isFinite(predicted.prediction.yaw_peak_deg)?'，峰值偏航 '+degrees(predicted.prediction.yaw_peak_deg):'')+
      (Number.isFinite(predicted.prediction.score)?'，约 '+num(predicted.prediction.score)+' 分':'')+'。实测结果见逐趟记录。'));
  }
  if((trial.ranking?.attempts_complete||trial.ranking?.complete)&&'target_met' in trial.ranking){
    const goalLabel=Number.isFinite(yawTarget)?deadline(targetMs)+'、偏航 ±'+num(yawTarget,'°'):deadline(targetMs);
    if(!trial.ranking.target_met)lines.push(elem('p','十趟已记录。尚未取得左右两个方向均能重复满足 '+goalLabel+'的参数。'));
    for(const dir of ['RIGHT','LEFT']){
      const group=trial.ranking.directions[dir], best=trial.ranking.best[dir];
      if(best){
        lines.push(elem('p',tr(dir)+(trial.applied?'已选用':'复测达标')+'　同参数 '+best.replicates+
          ' 趟，最慢 '+seconds(best.slowest_ms)+'，最小测得净距 '+num(best.minimum_clearance_mm,' mm')+'，平均 '+num(best.mean_score)+' 分。'));
      }else if(group?.yaw_outside){
        lines.push(elem('p',tr(dir)+' · 超过偏航目标 '+group.yaw_outside+' 趟。'));
      }else if(group?.overtime){
        lines.push(elem('p',tr(dir)+' · 超过 '+deadline(targetMs)+'的无效成绩 '+group.overtime+' 趟。'));
      }else if(group?.best_scored){
        const reason=group.on_target?'同一组参数尚未重复稳定达标':'五趟均超过 '+deadline(targetMs);
        lines.push(elem('p',tr(dir)+'　'+reason+'。得分最高组平均 '+num(group.best_scored.mean_score)+
          ' 分，最慢 '+seconds(group.best_scored.slowest_ms)+'。'));
      }
    }
  }else if(trial.applied){
    lines.push(elem('p','历史记录已选用参数。逐趟时间与净距见上方。'));
  }
  box.replaceChildren(...lines);
}
function renderFwSync(c){
 const box=$('fwSyncStatus');
 if(!box)return;
 const f=c.fw_sync;
 const rescues=Object.entries(c.can_rescue||{}).map(([id,s])=>'ID'+id+' '+s);
 const parts=[];
 if(rescues.length)parts.push('开机 CAN1 救援：'+rescues.join('，'));
 if(c.fw_ready!=null){
   const mask=c.fw_verified_mask!=null?' · 校验掩码 0x'+c.fw_verified_mask.toString(16).toUpperCase():'';
   parts.push((c.fw_ready?'底盘 X 固件参数就绪':'底盘 X 固件同步中')+mask+(c.fw_active?' · 正在校准 ID'+c.fw_active:''));
 }
 if(!f){
   if(!c.connected)parts.push('底盘连接中断');
   else if(c.fw_ready==null)parts.push(c.can_switch_fw?'待机可切换 X 固件并写入 5000 mA / 无保护 / vkp=22000 / stiff=1900':'等待底盘待机后同步');
   box.textContent=parts.join(' · ');
   return;
 }
 const names={syncing:'同步中',switching:'正在切换',done:'已确认 X 固件',partial:'部分轮未确认',refused:'底盘拒绝切换'};
 if(f.verified_mask!=null)parts.push('在线确认掩码 0x'+f.verified_mask.toString(16).toUpperCase());
 const wheels=Object.entries(f.wheels||{}).sort(([a],[b])=>Number(a)-Number(b)).map(([id,st])=>'ID'+id+':'+st);
 box.textContent=[names[f.state]||f.state,f.target?('目标 '+f.target):'',...parts,...wheels].filter(Boolean).join(' · ');
}
function renderTorque(c){
 const t=c.torque;
 if(!t){
   txt('torqueStatus',c.jog_torque_max_ma?'当前允许 1000～'+c.jog_torque_max_ma+' mA。停稳后设置，数值写入驱动器。':
     '等待支持四轮闭环堵转电流调节的固件。');
   return;
 }
 const status={awaiting:'等待 F407 接收',reading:'正在逐轮设置并回读',done:'四轮读回一致',
   partial:'部分轮未确认',refused:'F407 拒绝本次设置',timeout:'等待回读超时',disconnected:'连接中断'};
 const readings=Object.entries(t.wheels||{}).map(([id,w])=>{
    const ok=w.result==='VERIFIED'||w.result==='ALREADY';
    return 'ID'+id+' '+(w.ma?w.ma+' mA':'无读数')+(ok?'':'（'+w.result+'）');
 });
 txt('torqueStatus',[status[t.state],t.requested_ma+' mA',t.reason,...readings].filter(Boolean).join(' · '));
}
function renderPower(c){
 const p=c.power, stateNames={queued:'已排队',awaiting:'等待驱动器',reading:'读取中',done:'四轮已读完',
   partial:'部分电参未读到',timeout:'本次读取超时',cancelled:'读取已取消',busy:'底盘占用'};
 const title=p?(stateNames[p.state]||p.state)+' · 最近回包 '+num(p.age_s,' s')+' 前':
   c.power_supported?'底盘待机时可读一次':'等候带四轮读电参能力的固件';
 txt('powerStatus',!c.connected?'底盘连接中断，当前电参未知':c.power_fault_stop?
   '故障停车期间，当前标志与轮速见实时诊断。下列电参为上次读取。':title);
 const unit=(r,key,suffix)=>typeof r[key]==='number'?r[key]+suffix:'—';
 const wheels=p?.wheels||{};
 const lines=[];
 for(let id=1;id<=4;id++){
   const r=wheels[String(id)]||{};
   const errors=Object.entries(r.errors||{}).map(([op,s])=>op+' '+(s==='TIMEOUT'?'超时':'回包不符')).join('、');
   lines.push(elem('p','ID'+id+'　相电流 '+unit(r,'phase_mA',' mA')+'　母线 '+unit(r,'bus_mV',' mV')+
      '　闭环堵转最大电流设置 '+unit(r,'closed_stall_max_mA',' mA')+
      '　读电参时的使能 / 堵转 / 保护 '+[r.enabled,r.stall,r.protected].map(n=>n===1?'是':n===0?'否':'—').join(' / ')+
      (r.fw==null?'':'　'+r.fw+' 固件 · '+(r.loop?'闭环':'开环')+(r.fw==='EMM'?' · 每 rpm 编码 '+r.raw_per_rpm:'')+
        ' · '+(r.fw==='X'?(r.loop===1?'符合当前 X 固件设置':'X 固件当前非闭环'):(r.loop===1?'EMM 闭环（可切为 X 固件）':'EMM 参数待同步')))+
      (r.stall_guard==null?'':'　堵转保护 '+['关闭（不触发保护）','触发后关闭电机','触发后清零保持'][r.stall_guard]+
        '，检测阈值 '+r.stall_rpm+' rpm / '+r.stall_mA+' mA / '+r.stall_ms+' ms')+
      (errors?'　'+errors:'')));
 }
 $('wheelPower').replaceChildren(...lines);
 const live=c.live_load, liveBox=$('liveLoadBars');
 if(liveBox){
   const lw=live?.wheels||{};
   if(!live||!Object.keys(lw).length){
     txt('liveLoadStatus',c.connected?'运行横移/巡采时自动轮询四轮相电流与母线电压':'等待底盘连接');
     liveBox.replaceChildren();
   }else{
     txt('liveLoadStatus','趟次 '+(live.run_id??'—')+(live.fresh?' · 实时采集中':' · 本趟历史峰值'));
     const names={1:'左前 ID1',2:'左后 ID2',3:'右前 ID3',4:'右后 ID4'};
     const cards=[];
     for(let id=1;id<=4;id++){
       const r=lw[String(id)]||{};
       const lowVolt=(r.bus_mV!=null&&r.bus_mV<12800)||(r.min_mV!=null&&r.min_mV<12800);
       const card=elem('div',null,'liveLoadCard'+(lowVolt?' warn':''));
       const cur=r.phase_mA??0, peak=r.peak_mA??0, maxMa=c.jog_torque_max_ma||5000;
       const pct=Math.min(100,Math.max(0,Math.round(cur*100/maxMa)));
       card.append(elem('div',names[id]+' · '+(r.phase_mA!=null?r.phase_mA+' mA':'—')+' (峰 '+peak+' mA)'));
       const meter=elem('div',null,'loadMeter');
       const bar=elem('i');bar.style.width=pct+'%';meter.append(bar);
       card.append(meter,elem('div','母线 '+(r.bus_mV!=null?(r.bus_mV/1000).toFixed(2)+' V':'—')+' (低 '+(r.min_mV!=null?(r.min_mV/1000).toFixed(2)+' V':'—')+')'));
       cards.push(card);
     }
     liveBox.replaceChildren(...cards);
   }
 }
}
$('mm').oninput=controls;
const metrics=(id,items)=>$(id).replaceChildren(...items.map(([k,v])=>{const e=elem('div');e.append(elem('label',k),elem('strong',v));return e;}));
function moduleCard(title,ok,detail){const e=elem('div',null,'module');e.append(elem('i',null,'dot '+(ok===true?'yes':ok===false?'warn':'')),elem('b',title),elem('p',detail));return e;}
function faultText(c){
 const r=c.route||{},f=c.fault;
 const run=r.kind==='jog'?r.jog_run_id:r.run_id;
 if(!r.fresh||!run||!f?.cause||f.run_id!==run)return '';
 const names=['','左前','左后','右前','右后'];
 const desc={
   ACK_REJECTED:f.op==='F6'?'拒绝速度指令':'拒绝指令',
   DRIVE_FLAGS:'驱动状态异常',REPLY_TIMEOUT:'应答超时',COMMAND_AGE:'速度指令超时',
   TX_SUBMIT:'总线发送失败',ODOM_JUMP:'轮里程跳变'
 };
 let msg='本趟首错记录　'+(names[f.id]?names[f.id]+'轮 ID'+f.id+' ':'')+(desc[f.cause]||f.cause)+'（'+(f.frame||f.op)+'，趟 '+run+'）';
 const d=f.drive_sample;
 if(d){
   const flags=d.flags,conditions=flags==null?[]:[flags&1?'使能':'失能',flags&4?'堵转检测':'堵转检测未置位',flags&8?'堵转保护':'堵转保护未置位'];
   msg+=' · 故障后首读 '+(flags==null?'状态位未回报':'0x'+flags.toString(16).padStart(2,'0').toUpperCase()+' '+conditions.join(' / '));
   if(d.rpm!=null)msg+='，'+d.rpm+' rpm';
   if(d.bus_mV!=null)msg+='，'+(d.bus_mV/1000).toFixed(2)+' V';
 }
 return msg;
}
const wheelLabels=['左前 ID1','右前 ID3','左后 ID2','右后 ID4'];
function wheelStatusText(c,detail=false){
 const state=c.wheel_status;
 if(!state?.fresh)return detail?'四轮当前状态未知':'';
 const flags=state.flags;
 if(detail)return wheelLabels.map((wheel,i)=>{
   const f=flags[i];
   const status=f==null?'状态位未知':'0x'+f.toString(16).toUpperCase().padStart(2,'0')+' '+((f&8)?'堵转保护':(f&4)?'堵转检测':'无堵转标志');
   return wheel+' '+status+'，'+(state.rpm[i]==null?'转速未知':state.rpm[i]+' rpm');
 }).join('　');
 const protectedWheels=wheelLabels.filter((_,i)=>flags[i]!=null&&(flags[i]&8));
 const stalled=wheelLabels.filter((_,i)=>flags[i]!=null&&(flags[i]&4)&&!(flags[i]&8));
 const unknown=wheelLabels.filter((_,i)=>flags[i]==null);
 return [protectedWheels.length?'当前堵转保护　'+protectedWheels.join('、'):'',
   stalled.length?'当前堵转检测　'+stalled.join('、'):'',
   unknown.length?'当前状态未知　'+unknown.join('、'):'',
   flags.every(f=>f!=null&&!(f&12))?'当前四轮均无堵转标志':''].filter(Boolean).join('。');
}
function actionText(c){
 const action=c.last_action==='ROWJOG REFUSED measured rearover required'?
   '沿垄横移启动失败，指令缺少车尾突出量':c.last_action;
 return [wheelStatusText(c),faultText(c),c.error||action||c.route?.reason].filter(Boolean).join('。');
}
function jogTime(state,ms,direction,goal){
 const finished=state==='DONE'||state==='STOPPED';
 const label=Number.isFinite(ms)?(ms/1000).toFixed(3)+' s':'时间未知';
 const time=(finished?'发车至停稳　':'已行驶　')+label;
 if(!finished||!['RIGHT','LEFT'].includes(direction)||goal!==2200)return time;
 if(state==='STOPPED')return time+' · 行程未完成';
 if(!Number.isFinite(ms))return time+' · 8 秒成绩未知';
 return time+(ms<=8000?' · 轮里程 8 秒达标':' · 轮里程超过 8 秒');
}
function hardware(){
 const c=data.chassis, r=c.route?.fresh?c.route:{}, d=c.drive?.fresh?c.drive:{};
 txt('fw',c.revision||'F407');txt('routeTag',c.connected?tr(r.state):'底盘离线');
 const guided=r.state==='RUN'&&c.laser?.have_line===true&&d.pose_valid&&Number.isFinite(d.line_x_mm);
 const offset=guided?' · 距中线 '+num(Math.abs(d.line_x_mm-d.x_mm),' mm')+' · 航向偏差 '+num(d.yaw_deg,'°'):'';
 txt('routeText', r.kind==='jog'?tr(r.direction)+' · 定距横移'+offset:(tr(c.mode)+' · 右相机 AY4J53100HG · ID1 升降 / ID3 伸缩 / ID5 夹爪'));
 const s=r.s_mm,g=r.goal_mm||(r.kind==='jog'?null:2200);
 txt('motionName',r.kind==='jog'?'定距移动 · '+tr(r.direction):'右移巡采');txt('motionGoal',g?(g/1000).toFixed(2)+' m':'—');
 txt('mileage','轮里程 '+num(s)+' / '+num(g)+' mm');$('progress').style.width=(g?Math.min(100,Math.max(0,Math.abs(s||0)/g*100)):0)+'%';
 txt('jogTime',r.kind==='jog'?jogTime(r.state,r.duration_ms,r.direction,g):'');
 txt('actionState',actionText(c));
 txt('connection',(c.port||'—')+' · X5 Wi-Fi');
 const can=c.can1?.fresh?c.can1:{},imu=c.imu?.fresh?c.imu:{},eth=c.ethernet?.fresh?c.ethernet:{},arm=c.arm?.fresh?c.arm:{},laser=c.laser||{};
 const devices=data.vision.devices||{};
 const onlineCamera=data.x5 && data.age!=null && data.age<3 && !!data.frame && devices.camera===true;
 $('modules').replaceChildren(
   moduleCard('F407 主控',c.connected,c.connected?(c.revision||'已连接'):'等待无线 DAP'),
   moduleCard('X5 无线连接',data.x5,data.x5?'SSH 已连接':'等待 X5 Wi-Fi'),
   moduleCard('X5 ↔ F407 网口',eth.peer,eth.link||'未收到状态'),
   moduleCard('右侧深度相机',onlineCamera,onlineCamera?(data.vision.camera_serial||'右目'):'尚无新画面'),
   moduleCard('底盘 CAN1',can.valid,'轮速反馈年龄 '+num(can.wheel_age_ms,' ms')),
   moduleCard('上层 CAN2 采摘任务',c.upper_fault?false:null,c.upper_fault||(arm.phase?tr(arm.phase)+' · ID1/3/5；ID6 停用':'单轴状态未知')),
   moduleCard('航向陀螺仪',imu.valid,'航向 '+num(imu.yaw_deg,'°')),
   moduleCard('四向激光',laser.fresh&&laser.valid?.every(x=>x===true)?true:laser.valid?.some(x=>x===false)?false:null,
      '前 / 后 / 左 / 右　'+(laser.distance_mm||[null,null,null,null]).map(v=>num(v)).join(' / ')+' mm'));
 txt('diagnostics',[
   '轮序　左前 / 右前 / 左后 / 右后','指令转速　'+(d.wheel_goal||[]).join(' / ')+' rpm',
   '反馈转速　'+(d.rpm||[]).join(' / ')+' rpm','前向 / 左向速度　'+(can.velocity_mm_s||[]).join(' / ')+' mm/s',
   '激光帧龄　'+(laser.age_ms||[]).map(v=>num(v)).join(' / ')+' ms',
   '当前四轮回读　'+wheelStatusText(c,true),
   faultText(c)||('本趟首错记录　'+(c.fault?.fresh&&!c.fault.cause?'无':'未知')),
   '相机与推理　'+JSON.stringify(devices)
 ].join('\n'));controls();
}
function paint(canvas,img,rects,selected=-1,vision=null){
 if(!img)return;
 if(canvas.width!==img.naturalWidth||canvas.height!==img.naturalHeight){canvas.width=img.naturalWidth;canvas.height=img.naturalHeight;}
 const ctx=canvas.getContext('2d');ctx.drawImage(img,0,0);
 const drawLabel=(text,x,y,bg,fg='#102a20')=>{
   ctx.font='12px Microsoft YaHei, sans-serif';const w=ctx.measureText(text).width+8,yy=Math.max(0,y-19);
   ctx.fillStyle=bg;ctx.fillRect(x,yy,w,18);ctx.fillStyle=fg;ctx.fillText(text,x+4,yy+13);
 };
 for(const s of (vision?.scene_boxes||[])){
   if(s.class_name==='green_mango')continue;
   const [x,y,a,b]=s.bbox||[];if(a==null)continue;
   const col=s.class_name==='yellow_mango'?'#ffd166':'#38bdf8';
   ctx.save();ctx.strokeStyle=col;ctx.lineWidth=1.5;ctx.setLineDash([5,4]);ctx.strokeRect(x,y,a-x,b-y);ctx.restore();
   drawLabel((s.class_name==='yellow_mango'?'黄果 ':'绿树 ')+Math.round((s.confidence||0)*100)+'%',x,b+18,col,'#0c1e24');
 }
 for(let i=0;i<rects.length;i++){
   const t=rects[i],box=t.bbox||t;if(!Array.isArray(box)||box.length!==4)continue;
   const [x,y,a,b]=box;ctx.strokeStyle=i===selected?'#ffee78':'#71faad';ctx.lineWidth=2;ctx.strokeRect(x,y,a-x,b-y);
   const dxStr=t.dx_jaw_mm!=null?' dx='+(t.dx_jaw_mm>=0?'+':'')+Math.round(t.dx_jaw_mm):'';
   const title=t.confidence!=null?'绿果 '+Math.round(t.confidence*100)+'% '+num(t.depth_mm,'mm')+dxStr:String(i+1);
   drawLabel(title,x,y,ctx.strokeStyle);
 }
 const mr=vision?.motor_ref;
 if(mr&&vision?.jaw_u_px!=null){
   const uMotor=mr.motor_u_px;
   const offset=($('jawOffset')?.valueAsNumber||mr.jaw_offset_mm||184.4);
   const jawX=mr.motor_x_mm+offset;
   const zRef=rects[selected]?.camera_center_mm?.[2]||rects[0]?.camera_center_mm?.[2]||255;
   const uJaw=Math.max(0,Math.min(canvas.width-2,321.13+jawX*359.6/Math.max(150,zRef)));
   ctx.save();ctx.setLineDash([4,4]);ctx.lineWidth=2;
   ctx.strokeStyle='#fb923c';ctx.beginPath();ctx.moveTo(uMotor,0);ctx.lineTo(uMotor,canvas.height);ctx.stroke();
   drawLabel('电机X '+(mr.motor_x_mm)+'mm',Math.max(2,uMotor+4),22,'#fb923c','#1c1917');
   ctx.strokeStyle='#22d3ee';ctx.beginPath();ctx.moveTo(uJaw,0);ctx.lineTo(uJaw,canvas.height);ctx.stroke();
   drawLabel('爪心 +'+(offset/10)+'cm ('+(jawX>=0?'+':'')+Math.round(jawX)+'mm)',Math.max(2,uJaw-140),44,'#22d3ee','#082f49');
   ctx.restore();
 }
}
function paintAllCanvases(img,targets,idx,vision){
  paint($('camera'),img,targets,idx,vision);
  if($('staticCamera'))paint($('staticCamera'),img,targets,idx,vision);
}
function showVision(){
 const v=data.vision||{},stale=!data.x5||data.age==null||data.age>3||v.state==='camera_unavailable';
 const t=(v.targets||[])[targetIndex]||(v.targets||[])[0];
 const fpsLabel=v.detection_fps!=null?' · '+num(v.detection_fps,' FPS'):'';
 const camLabel=stale?'画面未更新':tr(v.state)+fpsLabel+' · '+num(data.age,' s');
 txt('camState',camLabel);
 if($('staticCamState'))txt('staticCamState',camLabel);
 const required=t?.required_stroke_mm??t?.stroke_mm;
 const excess=t?.excess_mm??(Number.isFinite(required)?Math.max(0,required-(t?.stroke_limit_mm??200)):null);
 txt('depth',stale?'—':num(t?.depth_mm,' mm'));txt('mark',stale||!t?'—':mark(t.mark));txt('stroke',stale?'—':num(required,' mm'));
 if($('staticDepth')){
   txt('staticDepth',stale?'—':num(t?.depth_mm,' mm'));
   txt('staticMarkRead',stale||!t?'—':mark(t.mark));
   txt('staticStrokeRead',stale?'—':num(required,' mm'));
   txt('staticDxRead',stale||t?.dx_jaw_mm==null?'—':(t.dx_jaw_mm>=0?'+':'')+num(t.dx_jaw_mm,' mm'));
 }
 let msg=stale?'等待新的 X5 画面':t?tr(t.reason||t.range_status):tr(v.state);
 if(t&&!stale&&t.height_mm!=null)msg+=' · 离地 '+num(t.height_mm,' mm');
 if(t&&!stale&&t.dx_jaw_mm!=null)msg+=' · 距爪心 '+(t.dx_jaw_mm>=0?'+':'')+num(t.dx_jaw_mm,' mm');
 if(!stale&&excess>0)msg+=' · ID3 所需 '+num(required,' mm')+'，超出 '+num(t.stroke_limit_mm??200,' mm')+' 行程 '+num(excess,' mm');
 if(t&&!stale&&t.reason==='unknown_height')msg+=' · 已测上果 462 mm／下果 369 mm';
 txt('decision',msg);
 $('targetList').replaceChildren(...(v.targets||[]).map((_,i)=>button('果 '+(i+1),()=>{targetIndex=i;desired='';showVision();})));
 if($('staticDecision')){
   txt('staticDecision',msg);
   $('staticTargetList').replaceChildren(...(v.targets||[]).map((_,i)=>button('果 '+(i+1),()=>{targetIndex=i;desired='';showVision();})));
 }
 $('viewDepth').disabled=stale||!v.depth_file;
 txt('viewDepth',viewDepth?'彩色图':'深度图');$('freeze').disabled=stale||!data.frame;
 if($('staticViewDepth')){
   $('staticViewDepth').disabled=stale||!v.depth_file;
   txt('staticViewDepth',viewDepth?'彩色图':'深度图');
 }
 const notice=$('frameNotice'), sNotice=$('staticFrameNotice');
 notice.hidden=false;if(sNotice)sNotice.hidden=false;
 if(!data.frame){
   txt('frameNotice','等待 X5 相机画面');if(sNotice)txt('staticFrameNotice','等待 X5 相机画面');
   txt('luma','');desired='';displayed=null;
   $('camera').getContext('2d').clearRect(0,0,640,360);
   if($('staticCamera'))$('staticCamera').getContext('2d').clearRect(0,0,640,360);
   return;
 }
 const key=data.frame, mode=viewDepth&&v.depth_file?'depth':'frames', dest=mode+key+targetIndex;
 const noticeMsg=stale?'最后一帧 · 已过期':'深度 150–800 mm · 黑色为无读数';
 if(displayed?.dest===dest){
   if(mode==='frames')paintAllCanvases(displayed.img,v.targets||[],targetIndex,v);
   notice.hidden=!stale&&mode!=='depth';txt('frameNotice',noticeMsg);
   if(sNotice){sNotice.hidden=notice.hidden;txt('staticFrameNotice',noticeMsg);}
   return;
 }
 if(desired===dest)return;desired=dest;
 const img=new Image();img.onload=()=>{if(desired!==dest)return;displayed={dest,key,v,img,mode};paintAllCanvases(img,v.targets||[],targetIndex,mode==='frames'?v:null);
  if(mode==='frames'&&!stale){meterCtx.drawImage(img,0,0,32,18);const buf=meterCtx.getImageData(0,0,32,18).data;
   let lum=0;for(let i=0;i<buf.length;i+=4)lum+=.299*buf[i]+.587*buf[i+1]+.114*buf[i+2];
   txt('luma','亮度 '+Math.round(lum/(32*18))+'/255');}else txt('luma','');
  notice.hidden=!stale&&mode!=='depth';txt('frameNotice',noticeMsg);
  if(sNotice){sNotice.hidden=notice.hidden;txt('staticFrameNotice',noticeMsg);}
 };
 img.onerror=()=>{if(desired===dest){desired='';txt('frameNotice','等待配对画面');if(sNotice)txt('staticFrameNotice','等待配对画面');}};
 img.src='/'+mode+'/'+key;
}
$('viewDepth').onclick=()=>{viewDepth=!viewDepth;showVision();};
if($('staticViewDepth'))$('staticViewDepth').onclick=()=>{viewDepth=!viewDepth;showVision();};
function runTable(){
 const rows=data.runs||[], done=rows.filter(r=>r.phase==='done'), wins=rows.reduce((s,r)=>s+r.wins,0), empty=rows.reduce((s,r)=>s+r.empty,0);
 metrics('runMetrics',[['已记录巡采',rows.length+' 趟'],['正常完赛',done.length+' 趟'],['已摘下 / 抓空',wins+' / '+empty]]);
 if(selectedRun===null&&rows.length)selectedRun=rows[0].run_id;
 $('history').replaceChildren(...rows.map(r=>{const el=elem('tr',null,'pickable'+(r.run_id===selectedRun?' chosen':''));
   const when=new Date(r.at*1000).toLocaleString('zh-CN',{month:'2-digit',day:'2-digit',hour:'2-digit',minute:'2-digit'});
   [when+' · '+r.run_id,tr(r.phase),num(r.s,' mm'),r.detections+' / '+r.frames,r.wins+' / '+r.empty,
    num(r.duration,' s')+(r.timing==='capture'?'（帧间）':'（整趟）')].forEach((x,i)=>{let td=elem('td');if(!i)td.append(button(x,()=>{selectedRun=r.run_id;runTable();}));else td.textContent=x;el.append(td);});
   el.onclick=()=>{selectedRun=r.run_id;runTable();};return el;}));
 const row=rows.find(r=>r.run_id===selectedRun);txt('detailId',row?row.run_id:'—');
 const detail=$('runDetail');detail.replaceChildren();
 if(row){detail.append(elem('p','识别到绿果的帧数 '+row.detections+'，巡查平均轮速 '+num(row.mean_speed,' mm/s')+'。'));
   if(!row.targets.length)detail.append(elem('p','这趟没有已建档的果实轨迹。'));
   for(const t of row.targets){const el=elem('div',null,'target');
     const stroke=t.required_stroke_mm??t.stroke,excess=t.excess_mm??(Number.isFinite(stroke)?Math.max(0,stroke-200):null);
     el.append(elem('span','#'+t.id+'　'+mark(t.mark)+'　'+tr(t.reason||t.status)+'　果面 '+num(t.surface,' mm')
       +(Number.isFinite(stroke)?'　所需伸长 '+num(stroke,' mm'):'')+(excess>0?'　超程 '+num(excess,' mm'):'')
       +(t.reviewed==null?'':t.reviewed?'　人工确认已摘下':'　人工确认抓空')));
     if(['success','empty','unknown','unknown_result','fault'].includes(t.status))
       el.append(button('确认摘下',()=>review(row,t,true)),button('确认抓空',()=>review(row,t,false)));
     detail.append(el);
   }
 }
 const options=[...Object.entries(data.jogs||{}).filter(([,v])=>v.end).sort((a,b)=>b[1].start-a[1].start)
     .map(([k,v])=>[k,tr(v.direction)+'　轮里程 '+num(v.s,' mm')+'　'+jogTime(v.state,v.duration_ms,v.direction,v.goal)+'　'+new Date(v.start*1000).toLocaleTimeString()]),
     ...rows.filter(r=>r.s>0&&['fault','done'].includes(r.phase)).map(r=>[String(r.run_id),'车右巡采 '+r.run_id+'　'+r.s+' mm'])];
 const prev=$('measureTrip').value;
 $('measureTrip').replaceChildren(...options.map(([k,v])=>{const o=elem('option',v);o.value=k;return o;}));
 if(options.some(([k])=>k===prev))$('measureTrip').value=prev;
 ground();
}
function ground(){
  const m=data.measured?.[$('measureTrip').value];
  txt('groundResult',m?'轮里程 '+num(m.wheel_mm,' mm')+'，地面实测 '+num(m.mm,' mm')+'，本趟比例 '+m.ratio+'。':'尚无这趟地面尺量。前进、横移分别记录。');
  const s=data.chassis?.scale||{};
  txt('scaleStatus','当前 F407 系数：左 '+(s.left_milli??'—')+'‰ / 右 '+(s.right_milli??'—')+'‰');
}
$('measureTrip').onchange=ground;
$('measure').onclick=async()=>{try{await send('measure',{id:$('measureTrip').value,mm:Number($('groundMm').value)});toast('尺量已保存');await poll();}catch(e){toast(e.message);}};
$('applyScale').onclick=async()=>{try{const r=await send('calibrate_lateral',{id:$('measureTrip').value,mm:Number($('groundMm').value)});toast(r.result?.message||'已写入 F407 横移标定');await poll();}catch(e){toast(e.message);}};
async function review(r,t,success){try{await send('review',{run:r.run_id,target:t.id,success});toast('已记入抓取反馈');await poll();}catch(e){toast(e.message);}}
function training(){
 const motor=data.motor_learning||{}, report=motor.result||{}, arm=report.arm||{},drive=report.drive||{};
 $('trainControl').disabled=motor.status==='running';
 txt('motorStatus',motor.message || (report.stamp?'最近训练 '+report.stamp:'可以使用已有实车记录进行训练'));
 const facts=[], a=arm.summary||{}, val=arm.validation||{};
 if(a.episodes!=null){
   facts.push('机械臂 '+a.episodes+' 趟，驱动已应答 '+a.decisions+' 个动作，实际摘下 '+(a.outcomes.detached||0)+' 次，抓空 '+(a.outcomes.missed||0)+' 次。');
   facts.push('独立留出验证有可比数据 '+val.supported+' / '+val.decisions+' 个动作，可比较两种参数的状态 '+a.ranked_states+' 个。');
 }
 if(drive.summary)facts.push('底盘 '+drive.summary.runs+' 个行驶段，'+drive.summary.transitions+' 条动作转移；独立留出有同类动作支持 '+drive.validation.supported_held_rows+' / '+drive.validation.held_rows+' 条。');
 if(report.stamp)facts.push('本次训练用于参数对照。车辆执行已发布的电控参数。');
 $('motorEvidence').replaceChildren(...facts.map(s=>elem('p',s)));
 txt('motorDetails',report.stamp?JSON.stringify({底盘:drive,机械臂实测:a.stages,机械臂验证:val},null,2):'等待首次电控训练');
 const l=data.learning,j=l.job||{},cur=l.curve||[],last=cur.at(-1),busy=['starting','running'].includes(j.state);
 txt('jobState',tr(j.state)||'待训练');txt('jobText',last?'第 '+last.epoch+' / '+j.epochs+' 轮 · 验证 mAP50 '+last.map50.toFixed(3)+' · 召回率 '+last.recall.toFixed(3):'等待首轮结果');
 $('train').disabled=busy;$('cancelTrain').disabled=j.state!=='running';txt('jobLog',(l.folder||'')+'\n'+(l.log||'').replace(/\x1b\[[0-9;]*m/g,''));
 txt('labelStatus','工作台已审核 '+l.reviewed+' 张'+(frozen?' · 当前 '+boxes.length+' 个绿果框':''));
 const c=$('curve'),ctx=c.getContext('2d');ctx.clearRect(0,0,c.width,c.height);
 for(const [metric,col] of [['map50','#39723d'],['recall','#5687a5']]){
   ctx.beginPath();ctx.strokeStyle=col;ctx.lineWidth=2;
   cur.forEach((r,i)=>{const x=5+i*(c.width-10)/Math.max(1,cur.length-1),y=6+(1-r[metric])*(c.height-12);if(i)ctx.lineTo(x,y);else ctx.moveTo(x,y);});ctx.stroke();
 }
 $('grasp').replaceChildren(...l.grasps.map(r=>{const e=elem('div',null,'graspRow');e.append(elem('b',mark(r.mark)),elem('span',r.x_min+' 至 '+r.x_max+' mm · 平滑估计 '+Math.round(r.value*100)+'%'),elem('span',r.wins+' / '+r.n+' 次'));return e;}));
 const old=$('samples').value;
 $('samples').replaceChildren(...data.samples.map(s=>{const o=elem('option',s.run+' · '+tr(s.state)+' · '+s.key.split('-').at(-1));o.value=s.key;return o;}));
 if(data.samples.some(s=>s.key===old))$('samples').value=old;
 $('openSample').disabled=!data.samples.length;
 if(!data.samples.length)$('samples').append(elem('option','等待巡采自动采样'));
 $('policies').replaceChildren(...(data.policy.length?data.policy.map(p=>elem('p',p.revision+' · '+p.done+' 趟完赛 / '+p.other+' 趟中断 · '+num(p.per_min,' 果/分'))):
  [elem('p','等待带完整计时和固件版本的巡采记录。可在“趟次复盘”查看此前实车记录。')]));
 txt('cycleFit','已纳入 '+data.cycle_times.trials+' 次有结论的试抓，其中 '+data.cycle_times.complete+' 次有完整机械动作计时。');
}
$('score').onclick=async()=>{try{
 const run=selectedRun??data.runs[0]?.run_id;
 const p=(await send('score',{run,position:Number($('evalPos').value),speed:Number($('evalSpeed').value),
   overhead:Number($('evalStop').value)})).result;
 let msg=p.selected_id==null?'没有已验证可达的候选。':(p.selection==='offline_rate'?'预计收益排序':'按最先可达站点排序')+'，先抓目标 '+p.selected_id+'。';
 for(const a of p.ranking||[])if(a.expected_fruit_per_min!=null)msg+=' 目标 '+a.id+' 预计 '+num(a.expected_fruit_per_min,' 果/分')+'。';
 txt('scoreResult','趟号 '+run+' · '+msg);
 }catch(e){toast(e.message);}};
$('train').onclick=async()=>{try{await send('train',{epochs:Number($('epochs').value)});toast('已启动候选训练');await poll();}catch(e){toast(e.message);}};
$('trainControl').onclick=async()=>{try{await send('train-control');toast('电控离线训练已开始');await poll();}catch(e){toast(e.message);}};
$('cancelTrain').onclick=async()=>{try{await send('cancel-train');toast('已发送停止训练');}catch(e){toast(e.message);}};
async function openFrame(key){
 try{if(!key)throw Error('等待新画面');await send('freeze',{frame:key});const im=new Image();im.src='/frames/'+key;await im.decode();
   frozen={key,im};boxes=[];paint($('labelCanvas'),im,[]);$('labelHint').hidden=true;
   $('negative').disabled=false;$('saveLabel').disabled=true;$('undo').disabled=true;training();
 }catch(e){toast(e.message);}
}
$('freeze').onclick=()=>openFrame(displayed?.key||data.frame);
$('openSample').onclick=()=>openFrame($('samples').value);
function coords(ev){const c=$('labelCanvas'),r=c.getBoundingClientRect();return [Math.round(Math.max(0,Math.min(c.width,(ev.clientX-r.left)*c.width/r.width))),
 Math.round(Math.max(0,Math.min(c.height,(ev.clientY-r.top)*c.height/r.height)))];}
function box(a,b){return [Math.min(a[0],b[0]),Math.min(a[1],b[1]),Math.max(a[0],b[0]),Math.max(a[1],b[1])];}
const labelCanvas=$('labelCanvas');
labelCanvas.onpointerdown=e=>{if(!frozen)return;drag=coords(e);labelCanvas.setPointerCapture(e.pointerId);};
labelCanvas.onpointermove=e=>{if(drag)paint(labelCanvas,frozen.im,[...boxes,box(drag,coords(e))]);};
labelCanvas.onpointercancel=()=>{drag=null;if(frozen)paint(labelCanvas,frozen.im,boxes);};
function redrawLabel(){paint(labelCanvas,frozen.im,boxes);$('saveLabel').disabled=$('undo').disabled=!boxes.length;$('negative').disabled=!!boxes.length;training();}
labelCanvas.onpointerup=e=>{if(!drag)return;const b=box(drag,coords(e));drag=null;if(b[2]-b[0]>=4&&b[3]-b[1]>=4)boxes.push(b);redrawLabel();};
$('undo').onclick=()=>{boxes.pop();redrawLabel();};
async function label(){try{await send('save-boxes',{frame:frozen.key,boxes});toast('已保存人工标注');await poll();}catch(e){toast(e.message);}}
$('saveLabel').onclick=label;$('negative').onclick=label;
let page='live',inFlight=null,controlFlight=null;
document.querySelectorAll('.nav').forEach(b=>b.onclick=()=>{
 page=b.dataset.page;document.querySelectorAll('.nav').forEach(x=>x.classList.toggle('active',x===b));
 document.querySelectorAll('.page').forEach(x=>x.classList.toggle('active',x.id===page));controls();render();
});
function render(){if(!data)return;hardware();renderErrors();if(page==='static')renderStatic();if(page==='runs')runTable();if(page==='learn')training();showVision();}
const UPPER_META=[
  [1,'左组升降 (57步进)'],[2,'另一轴升降 (57步进)'],
  [3,'左组伸缩 (42步进)'],[4,'右组伸缩 (42步进)'],
  [5,'左组夹爪 (28步进)'],[6,'右组夹爪 (28步进·停用)'],
];
function buildErrorNodes(active,recent){
  const nodes=[];
  for(const e of active){
    const row=elem('div',null,'errorRow'+(e.level==='warn'?' warn':''));
    row.append(elem('span','[活跃] '+e.source+' · '+e.message),elem('span','实时','mono'));
    nodes.push(row);
  }
  for(const e of recent.slice(0,18)){
    const row=elem('div',null,'errorRow'+(e.level==='warn'?' warn':''));
    const when=e.last_at?new Date(e.last_at*1000).toLocaleTimeString('zh-CN',{hour12:false}):'—';
    const cnt=e.count>1?' ×'+e.count:'';
    row.append(elem('span',e.source+' · '+e.message+cnt),elem('span',when,'mono'));
    nodes.push(row);
  }
  if(!nodes.length)nodes.push(elem('p','当前无运行故障或报错记录。','muted'));
  return nodes;
}
function renderErrors(){
  const errs=data?.errors||{active:[],recent:[],count:0};
  const active=errs.active||[], recent=errs.recent||[];
  const banner=$('errorBanner');
  if(banner){
    banner.hidden=active.length===0;
    if(active.length){
      const first=active[0];
      banner.classList.toggle('warn',active.every(x=>x.level==='warn'));
      txt('errorBannerTitle','当前 '+active.length+' 项运行异常');
      txt('errorBannerMsg',first.source+'：'+first.message);
    }
  }
  if($('errorCountTag'))txt('errorCountTag',active.length?active.length+' 项活跃故障':'无活跃故障');
  if($('errorList'))$('errorList').replaceChildren(...buildErrorNodes(active,recent));
  if($('staticErrorList'))$('staticErrorList').replaceChildren(...buildErrorNodes(active,recent));
}
async function clearAllErrors(){try{await send('clear-errors');toast('已清空错误记录');await poll();}catch(e){toast(e.message);}}
$('clearErrors')?.addEventListener('click',clearAllErrors);
$('staticClearErrors')?.addEventListener('click',clearAllErrors);
$('errorBannerClear')?.addEventListener('click',clearAllErrors);
$('errorBannerJump')?.addEventListener('click',()=>{
  const card=$(page==='static'?'staticErrorList':'liveErrorsCard');
  card?.scrollIntoView({behavior:'smooth',block:'center'});
});
function updateStaticReach(){
  const v=$('staticStroke')?.valueAsNumber;
  txt('staticReachRead',Number.isFinite(v)?
    '含爪总长：'+(240+v).toFixed(1)+' mm（固定爪长 240 mm + 外伸 '+v.toFixed(1)+' mm）':
    '请输入 0～200 mm 的外伸长度');
}
$('staticStroke')?.addEventListener('input',updateStaticReach);
function renderStaticControls(c){
  const sp=data?.static_pick||{};
  const ap=control?.auto_pick||data?.auto_pick||{};
  const busy=Boolean(sp.busy)||Boolean(ap.active);
  const x5ok=Boolean(control?.x5??data?.x5);
  const moving=c.route?.fresh&&['RUN','STOPPING'].includes(c.route.state);
  const blocked=!x5ok||moving||busy||Boolean(c.upper_fault);
  for(const id of ['staticPickHigh','staticPickLow','staticSendTarget']){
    const el=$(id);if(!el)continue;
    el.disabled=blocked;
    el.title=c.upper_fault||(busy?'抓取进行中':!x5ok?'X5 未在线':moving?'请先停止底盘移动':'');
  }
  const canUpper=Boolean(c.upper_read_supported&&c.can_read_upper&&!(data?.upper_scan?.running));
  if($('upperReadAll')){
    $('upperReadAll').disabled=!canUpper;
    $('upperReadAll').title=!c.upper_read_supported?'当前 F407 固件未报告 upper_read=1 能力':
      !c.can_read_upper?'需等待 F407 待机、四轮静止及 CAN2 空闲':'';
  }
}
function renderUpperAxes(){
  const c=data?.chassis||{}, scan=data?.upper_scan||{}, axes=data?.upper_axes||{};
  if($('upperCapTag'))txt('upperCapTag',c.upper_read_supported?(c.can_read_upper?'CAN2 就绪':'底盘/CAN2 忙'):'固件未开放单轴读');
  if($('upperScanStatus'))txt('upperScanStatus',scan.message||'等待读取上层 CAN2 电机');
  const tbody=$('upperTableBody');if(!tbody)return;
  const rows=UPPER_META.map(([id,label])=>{
    const r=axes[String(id)];
    const trEl=elem('tr');
    const stCell=elem('td');
    if(!r)stCell.append(elem('span','未读取','badgeIdle'));
    else if(r.ok)stCell.append(elem('span','正常','badgeOk'));
    else stCell.append(elem('span',r.error||'异常','badgeErr'));
    const btn=button(scan.current_node===id?'读取中':'读取',()=>readUpperAxes({node:id}));
    btn.disabled=!c.upper_read_supported||!c.can_read_upper||Boolean(scan.running);
    const actCell=elem('td');actCell.append(btn);
    trEl.append(
      elem('td','ID'+id+' '+label),
      stCell,
      elem('td',r?.ok?r.q.toFixed(1):'—','mono'),
      elem('td',r?.ok?r.target.toFixed(1):'—','mono'),
      elem('td',r?.ok?r.rpm.toFixed(1):'—','mono'),
      elem('td',r?.ok?String(r.mA):'—','mono'),
      elem('td',r?.ok?(r.bus_mV/1000).toFixed(2):'—','mono'),
      elem('td',r?.ok?(r.flags_text||'—'):(r?.error||'—')),
      elem('td',r?.ok?('0x'+r.home.toString(16).padStart(2,'0').toUpperCase()+' / '+r.firmware):'—','mono'),
      actCell,
    );
    return trEl;
  });
  tbody.replaceChildren(...rows);
}
function renderStatic(){
  const c=data?.chassis||{}, sp=data?.static_pick||{}, arm=c.arm||{};
  const armPhase=arm.fresh?arm.phase:'IDLE';
  txt('staticArmPhase',armPhase);
  const tagMap={idle:'待机',running:'抓取中',done:'已完成',empty:'抓空',error:'失败'};
  txt('staticTag',tagMap[sp.state]||'待机');
  txt('staticStatus',sp.message||'待机');
  const evs=(sp.events||[]).map(e=>new Date(e.at*1000).toLocaleTimeString('zh-CN',{hour12:false})+'  '+e.msg);
  txt('staticEvents',evs.length?evs.join('\n'):'暂无静态抓取事件');
  updateStaticReach();
  renderStaticControls(c);
  renderUpperAxes();
}
async function runStaticPick(markVal,strokeVal){
  try{
    const res=await send('static-pick',{mark:markVal,stroke_mm:strokeVal});
    toast(res.result?.message||'已下发静态抓取');
    await poll();
  }catch(e){toast(e.message);await poll();}
}
async function readUpperAxes(payload){
  try{
    const res=await send('upper-read',payload);
    toast(res.result?.message||'已发起读取');
    await poll();
  }catch(e){toast(e.message);await poll();}
}
$('staticStop')?.addEventListener('click',stopNow);
$('staticPickHigh')?.addEventListener('click',()=>runStaticPick(1,null));
$('staticPickLow')?.addEventListener('click',()=>runStaticPick(2,null));
$('staticSendTarget')?.addEventListener('click',()=>{
  const m=Number($('staticMark').value), st=$('staticStroke').valueAsNumber;
  return runStaticPick(m,st);
});
$('staticFillTarget')?.addEventListener('click',()=>{
  const v=data?.vision||{}, t=(v.targets||[])[targetIndex]||(v.targets||[])[0];
  if(!t){toast('当前画面无识别目标');return;}
  if(t.mark===1||t.mark===2)$('staticMark').value=String(t.mark);
  const st=t.required_stroke_mm??t.stroke_mm;
  if(Number.isFinite(st))$('staticStroke').value=st.toFixed(1);
  if(Number.isFinite(t.depth_mm))$('staticDepthInput').value=t.depth_mm.toFixed(1);
  updateStaticReach();
  toast(Number.isFinite(st)?'已填入目标参数':'当前目标暂无有效外伸量，已填入可见参数');
});
$('staticCalcDepth')?.addEventListener('click',async()=>{
  try{
    const m=Number($('staticMark').value), d=$('staticDepthInput').valueAsNumber;
    const out=(await send('static-depth-calc',{mark:m,depth_mm:d})).result;
    $('staticStroke').value=out.stroke_mm.toFixed(1);
    updateStaticReach();
    txt('staticCalcMsg','倾角 '+out.tilt_deg+'° · 减去偏移 '+out.offset_mm+' mm → 外伸 '+out.stroke_mm+' mm，含爪总长 '+out.reach_mm+' mm'+(out.in_range?'':'（超出 0～200 mm 安全范围）'));
  }catch(e){toast(e.message);}
});
$('upperReadAll')?.addEventListener('click',()=>readUpperAxes({all:true}));
function renderCapture(capture={}){
  const n=capture.frames??0, prefix='X5 随车录像 · ';
  const reason={superseded:'收到下一条移动指令',duration_limit:'达到单段时限',missing_route:'底盘回报中断',
    start_unconfirmed:'未收到本次移动回报',board_refused:'底盘拒绝执行',board_reset:'底盘重启',
    uart_disconnected:'串口中断',link_closed:'连接中断',done:'本趟结束',stopped:'本趟停车',
    no_motion_frames:'指令发出后未取得 RGB-D 帧',camera_frame_gap:'相机帧中断'};
  let message;
  if(capture.state==='error')message='保存失败 · '+(reason[capture.reason]||capture.reason||'请检查 X5');
  else if(!capture.link)message='等待连接';
  else if(capture.state==='recording')message=capture.camera?'录制中 · '+n+' 对 RGB-D 帧':'录制中 · 等待相机帧';
  else if(capture.state==='saved')message='已保存 '+n+' 对 RGB-D 帧';
  else if(capture.state==='partial')message='已保存 '+n+' 对 RGB-D 帧 · 数据不完整'+
    (reason[capture.reason]?'（'+reason[capture.reason]+'）':'');
  else message=capture.camera?'就绪，随移动指令录制':'等待右相机 RGB-D 帧';
  if(capture.link&&!capture.camera&&['saved','partial'].includes(capture.state))message+=' · 相机画面未更新';
  txt('captureState',prefix+message);
  txt('captureFolder',capture.folder?'X5 目录　'+capture.folder.split('/').at(-1):'');
  $('captureFolder').title=capture.folder||'';
}
function pollControl(){
 if(controlFlight)return controlFlight;
 controlFlight=(async()=>{
   try{
     const next=await requestJSON('/api/control',{priority:'high'},1500);
     if(control&&next.token!==control.token)waitingGeneration=spentGeneration=null;
     control=next;controlAt=performance.now();controlUnavailable=false;
     if(data){data.chassis=control.chassis;data.x5=control.x5;}
     txt('actionState',actionText(control.chassis));
     renderPower(control.chassis);
     renderCapture(control.capture);
   }catch(e){controlUnavailable=true;txt('actionState','控制链路未收到回包，底盘状态未知');txt('powerStatus','控制连接中断，显示上次读数');renderCapture();}
   finally{controlFlight=null;controls();}
 })();return controlFlight;
}
function poll(){
 if(inFlight)return inFlight;
 inFlight=(async()=>{try{
     const next=await requestJSON('/api/state',{},4000);
     if(freshControl()){next.chassis=control.chassis;next.x5=control.x5;}
     data=next;
     try{render();}catch(e){txt('camState','工作台画面刷新失败：'+e.message);}
   }catch(e){if(data)data.age=999;txt('camState','画面与记录未刷新，车辆控制单独连接');}
   finally{inFlight=null;}})();return inFlight;
}
setInterval(()=>txt('clock',new Date().toLocaleTimeString('zh-CN',{hour12:false})),500);
pollControl();setInterval(pollControl,500);
poll();setInterval(poll,850);
