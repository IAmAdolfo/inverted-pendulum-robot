import {courseLabel,protectionStatus,createStageCue} from './course_status.js';
import {Parser,encode,Pendulum} from './model.js';
import {simulationFrame,simulationRequest} from './simulation.js';
import {recordTrajectory,recordHardwareTrajectory,clearTrajectory,renderTrajectoryCharts} from './trajectory_charts.js';
const simulation=new URLSearchParams(location.search).get('mode')!=='hardware';
let simState=null,simBusy=false,simPolling=false,switching=false,retryAt=0;
const yawSamples=[];
let synchronizedFrame=null;
let channelPeak=[0,0],channelSample=null,protectionFrame=null,loadedFrame=null,timingFrame=null,watchdogFrame=null;
const protectionRows=[];
let hardwareCourseStage=null;
let hardwareYaw=null,hardwareCourseRows=[],coursePose=[0,0,0,0],courseStamp=null;
function clearHardwareCourse(){hardwareCourseStage=null;synchronizedFrame=null;channelPeak=[0,0];channelSample=null;protectionFrame=null;loadedFrame=null;timingFrame=null;watchdogFrame=null;protectionRows.length=0;hardwareYaw=null;hardwareCourseRows=[];coursePose=[0,0,0,0];courseStamp=null;yawSamples.length=0;}
const $=id=>document.getElementById(id),rad=180/Math.PI;
const faults={26:'Motor tracking watchdog: position or velocity error persisted',27:'No feasible modeled current interval',1:'PC state timed out',2:'STM32 control timing missed',3:'Encoder speed/count invalid',4:'Invalid virtual state',7:'Firmware is monitor-only',8:'UART error',9:'Board STOP latched; reset board',20:'Encoder/odometry fault latched; reset board',21:'Odometry sample exceeded 20 ms; reset board',22:'Left encoder sample rejected; reset board',23:'Right encoder sample rejected; reset board',24:'Automatic stop: voltage headroom',25:'Automatic stop: virtual balance failed',11:'Invalid C configuration',12:'Invalid C input',13:'C timing check',14:'Tilt limit',15:'No feasible modeled force; output is zero-PWM brake, not coast',16:'Normal stop timed out; output is zero-PWM brake'};
const metrics=[['rmsModel',simulation?'Modeled RMS current L / R':'Unloaded command RMS estimate L / R','A'],['trackingTarget','Corrected left velocity target','m/s'],['trackingResidual','Left velocity tracking error','m/s'],['trackingPosition','Left position tracking error','m'],['pitchCorrection','Balance velocity correction','m/s'],['leftGPIO','Left encoder PA0 / PA1 levels',''],['leftEdges','PA0 / PA1 sampled transitions',''],['leftTimer','TIM2 register readback',''],['rightGPIO','Right encoder PA6 / PA7 levels',''],['rightEdges','PA6 / PA7 sampled transitions',''],['rightTimer','TIM3 register readback',''],['rightRawCount','Raw TIM3 counter','counts'],['sideCounts','Raw TIM2 / TIM3','counts'],['sidePositions','Run-relative encoder position L / R','m'],['sideSpeeds','Encoder speed L / R','m/s'],['sideApplied','Applied PWM L / R','%'],['sideWatchdog','Tracking watchdog L / R','s'],['rawEncoderSpeed','Raw encoder speed (reconstructed)','m/s'],['encoderCountDelta','Encoder count change / sample','counts'],['encoderVelocityResidual','Raw − filtered encoder speed','m/s'],['position','Encoder travel','m'],['speed','Encoder speed','m/s'],['rpm','Wheel speed','RPM'],['count','Raw TIM2 counter','counts'],['theta','Virtual lean','°'],['omega','Virtual lean rate','°/s'],['duty','Applied PWM','%'],['forceValue','Requested / limited force','N'],['current',simulation?'Loaded model · left current':'Estimated unloaded motor current · L','A'],['loadedLeftCurrent','Estimated loaded motor current · L','A'],['accel','Filtered base acceleration','m/s²'],['disturbance','Virtual disturbance','N'],['rate','Telemetry rate','Hz'],['voltage','PWM-equivalent voltage L / R','V'],['requestedPWM','Requested PWM L / R','%'],['plantForce','Predicted wheel force','N'],['rightCurrent',simulation?'Loaded model · right current':'Estimated unloaded motor current · R','A'],['loadedRightCurrent','Estimated loaded motor current · R','A'],['physicalPWM','Physical output',''],['torque','Modeled shaft torque','N·m'],['measuredPosition','Measured encoder travel','m'],['measuredSpeed','Measured encoder speed','m/s'],['availableForce','Force range / tracking status',''],['commandCurrent',simulation?'Command current L / R':'Unloaded command current estimate L / R','A'],['peakCurrent',simulation?'Peak modeled current L / R':'Unloaded modeled peak L / R','A'],['brakeCurrent',simulation?'Zero-PWM brake estimate L / R':'Unloaded zero-PWM brake estimate L / R','A'],['measuredCurrent','Measured motor current','A']];
const metricGroups=[
 ['Balance and motion',['theta','omega','position','speed','rpm','accel','disturbance']],
 ['Encoder feedback',['sidePositions','sideSpeeds','sideCounts','measuredPosition','measuredSpeed','rawEncoderSpeed','encoderCountDelta','encoderVelocityResidual']],
 ['Motor control',['requestedPWM','sideApplied','duty','voltage','forceValue','plantForce','torque','availableForce']],
 ['Electrical protection',simulation?['current','rightCurrent','rmsModel','peakCurrent','commandCurrent','brakeCurrent','measuredCurrent']:['loadedLeftCurrent','loadedRightCurrent','current','rightCurrent','rmsModel','peakCurrent','commandCurrent','brakeCurrent','measuredCurrent']],
 ['Safety and timing',['physicalPWM','sideWatchdog','rate']],
 ['Hardware diagnostics',['trackingTarget','trackingResidual','trackingPosition','pitchCorrection','leftGPIO','leftEdges','count','leftTimer','rightGPIO','rightEdges','rightRawCount','rightTimer']]
];
const metricRoot=$('metrics');metricRoot.className='';
for(const [heading,groupIds] of metricGroups){
 const ids=simulation&&heading==='Encoder feedback'?[...groupIds,'count']:simulation&&heading==='Hardware diagnostics'?groupIds.filter(id=>id!=='count'):groupIds;
 const section=document.createElement(heading==='Hardware diagnostics'?'details':'section');
 section.className='data-summary';if(heading==='Hardware diagnostics')section.id='hardwareDiagnostics';
 const title=document.createElement(heading==='Hardware diagnostics'?'summary':'h3');title.textContent=heading;
 const grid=document.createElement('div');grid.className='grid';
 for(const id of ids){const [,label,unit]=metrics.find(m=>m[0]===id);const box=document.createElement('div');box.className='metric';const l=document.createElement('label');l.textContent=label;const strong=document.createElement('strong');strong.id=id;strong.textContent='—';const span=document.createElement('span');span.textContent=' '+unit;box.append(l,strong,span);grid.append(box);}
 section.append(title,grid);metricRoot.append(section);
}
const safetyStrip=document.createElement('section');safetyStrip.style.cssText='padding:4px 8px;margin:4px 0;font-size:11px;height:52px;box-sizing:border-box;overflow:hidden';
const safetyStatus=document.createElement('div');safetyStatus.id='motorSafetyState';safetyStatus.style.cssText='height:16px;line-height:16px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis';const safetyBar=document.createElement('progress');safetyBar.id='motorSafetyBar';safetyBar.max=1;safetyBar.className='safety-progress';safetyBar.style.cssText='width:100%;height:6px;display:block;margin:3px 0';safetyBar.setAttribute('aria-label','Protection headroom utilization');const loadedNumbers=document.createElement('div');loadedNumbers.style.cssText='font-size:11px;height:16px;line-height:16px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;font-variant-numeric:tabular-nums';safetyStrip.append(safetyStatus,safetyBar,loadedNumbers);$('scene').insertAdjacentElement('afterend',safetyStrip);
let port=null,reader=null,writer=null,reading=null,parser=new Parser(),last=null,config=null,lastAt=0;
let hardwareTrajectory={mode:0,distance:5,duration:8};
let fallVisual=null, interruption=null;
let lastPlotPaint=-Infinity,lastWriteAt=null,writeGapMs=0,writeDurationMs=0;
const timingRows=[];
let feedback='encoder',boardState=null,trajectoryFrame=null,electricalFrame=null,viewState=null,encoderDiagnostic=null,priorHardwareSpeed=null;
// Pure diagnostic reconstruction from existing board telemetry; never feeds motor control.
function reconstructEncoderSample(previous,current){
  const invalid={valid:false,deltaCounts:null,rawSpeedMps:null,residualMps:null,reason:'gap'};
  if(!previous||!current||previous.type!==2||current.type!==2)return invalid;
  const sequenceDelta=(current.seq-previous.seq)>>>0;
  const boardMs=(current.ms-previous.ms)>>>0;
  const dt=current.v[9],countsPerRev=current.v[7],radius=current.v[8];
  if(sequenceDelta!==1||boardMs<8||boardMs>12||
     !Number.isFinite(dt)||dt<=0||Math.abs(dt-boardMs/1000)>.002||
     !Number.isFinite(countsPerRev)||countsPerRev<=0||
     !Number.isFinite(radius)||radius<=0||
     !Number.isFinite(current.v[1]))return invalid;
  const unsignedDelta=(current.count-previous.count)>>>0;
  if(unsignedDelta===0x80000000)return invalid;
  const deltaCounts=unsignedDelta>0x7fffffff?unsignedDelta-0x100000000:unsignedDelta;
  const rawSpeedMps=deltaCounts*2*Math.PI*radius/(countsPerRev*dt);
  if(!Number.isFinite(rawSpeedMps)||Math.abs(rawSpeedMps/radius)>50)
    return {...invalid,reason:'implausible'};
  return {valid:true,deltaCounts,rawSpeedMps,residualMps:rawSpeedMps-current.v[1],reason:''};
}

const controllerActive=()=>mode===1||mode===3||mode===4||mode===7;
const displayedPosition=()=>viewState?viewState.v[3]:(last?last.v[0]-origin:0);
const displayedSpeed=()=>viewState?viewState.v[4]:(last?last.v[1]:0);
let jogSide=0,jogDuration=200;
let autoCharacterization=null,autoInternal=false,autoSideFrame=null;
let mode=0,jog=0,origin=0,battery=11.1,pendulum=new Pendulum(),force=0,forceUntil=0;
let history=[],elapsed=0,pending=null,writing=false,connecting=false,disconnecting=false,runAt=0,boardArmed=false;
let rateN=0,rateAt=performance.now(),rate=0;
const BASE_CSV_HEADER='source,time_s,board_ms,raw_count,selected_travel_m,selected_speed_m_s,virtual_lean_deg,virtual_rate_deg_s,applied_pwm_percent,requested_force_N,limited_force_N,estimated_current_A,virtual_force_N,fault,requested_pwm_left_percent,requested_pwm_right_percent,voltage_left_V,voltage_right_V,predicted_right_current_A,predicted_wheel_force_N,measured_encoder_travel_m,measured_encoder_speed_m_s,modeled_shaft_torque_Nm,command_current_left_A,command_current_right_A,interval_peak_current_A,run_peak_current_A,model_current_limit_A,run_current_limit_exceeded,brake_estimate_left_A,brake_estimate_right_A,current_sample_basis,measured_motor_current_A,automatic_slowdown,headroom_policy,headroom_warning,headroom_warning_time_s,headroom_warning_speed_m_s,balance_assist_force_N,balance_assist_active,trajectory_enabled,trajectory_nominal_duration_s,trajectory_configured_distance_m,trajectory_virtual_time_s,trajectory_clock_rate,quintic_position_m,quintic_velocity_m_per_virtual_s,quintic_acceleration_m_per_virtual_s2,effective_lqr_position_ref_m,effective_lqr_velocity_ref_m_s,effective_ref_acceleration_diagnostic_m_s2,trajectory_completed';
const ENCODER_DIAGNOSTIC_HEADER='encoder_count_delta,encoder_raw_speed_m_s,encoder_raw_minus_filtered_m_s,board_base_acceleration_m_s2,encoder_diagnostic_reason';
const STANDARD_CSV_EXTRA='headroom_warning_count,headroom_warning_active,balance_assist_phase,schema_version,environment,feedback_mode,trajectory_mode,trajectory_reference_kind,physical_motor_current_est_A,virtual_loaded_motor_current_pred_A,measured_motor_current_A_sensor,physical_pwm_fraction,virtual_loaded_pwm_fraction,trajectory_nominal_position_m,trajectory_nominal_velocity_m_s,trajectory_nominal_acceleration_m_s2,trajectory_effective_position_m,trajectory_effective_velocity_m_s,trajectory_effective_acceleration_m_s2';
const YAW_CSV_EXTRA='plant_inertia_scale,plant_damping_scale,plant_scrub_scale,course_offset_m,course_phase_elapsed_s,trajectory_local_position_ref_m,course_phase,yaw_enabled,yaw_target_deg,yaw_duration_s,yaw_reference_deg,yaw_encoder_deg,yaw_true_deg,yaw_reference_rate_deg_s,yaw_encoder_rate_deg_s,yaw_true_rate_deg_s,yaw_requested_moment_Nm,yaw_applied_moment_Nm,yaw_x_m,yaw_y_m,yaw_left_force_N,yaw_right_force_N,actual_left_voltage_V,actual_right_voltage_V,yaw_lateral_acceleration_m_s2,yaw_lateral_force_N,yaw_scrub_Nm,yaw_traction_limited,yaw_lateral_grip_saturated,yaw_longitudinal_grip_per_side_N,yaw_limited,run_peak_lean_deg,run_traction_limited_samples,run_control_samples,run_yaw_limited_samples,run_peak_lateral_force_N';
function yawExportValues(s){
  const y=s.yaw_odometry,m=s.yaw_balance_metrics||{};
  if(!y)return Array(YAW_CSV_EXTRA.split(',').length).fill('');
  return [y.plant_inertia_scale,y.plant_damping_scale,y.plant_scrub_scale,s.course_offset_m,s.course_phase_elapsed_s,s.trajectory_local_position_ref_m,s.course_phase?.startsWith('slalom_')?s.course_stage:s.course_phase==='off'?0:({stabilize:1,leg1:2,turn:3,leg2:4,hold:5}[s.course_phase]),Number(!!y.enabled),
    y.target_heading_deg,
    y.duration_s,
    y.reference_heading_deg,
    y.heading_deg,
    y.true_heading_deg,
    y.reference_yaw_rate_deg_s,
    y.yaw_rate_rad_s*180/Math.PI,
    y.true_yaw_rate_deg_s,
    y.requested_yaw_moment_Nm,
    y.applied_yaw_moment_Nm,
    y.x_m,
    y.y_m,
    y.left_wheel_force_N,
    y.right_wheel_force_N,
    s.applied_voltages?.[0],
    s.applied_voltages?.[1],
    y.lateral_acceleration_m_s2,
    y.estimated_chassis_lateral_force_N,
    y.modeled_scrub_resistance_Nm,
    Number(!!y.traction_limited),
    Number(!!y.lateral_grip_saturated),
    y.longitudinal_grip_per_side_N,
    Number(!!y.turning_limited),
    m.max_abs_lean_deg,
    m.traction_limited_samples,
    m.total_control_samples,
    m.yaw_limited_samples,
    m.max_abs_lateral_force_N].map(v=>v==null||!Number.isFinite(v)?'':v);
}
const csvBaseFields=BASE_CSV_HEADER.split(',');
const csvExtraFields=STANDARD_CSV_EXTRA.split(',');
const csvValue=(row,name)=>row[csvBaseFields.indexOf(name)];
let lastWarningEvent=0;
const eventEntries=[];
function logEvent(message){
  const text=String(message||'').trim();
  if(!text||eventEntries[0]?.message===text)return;
  const stamp=new Date().toLocaleTimeString();
  eventEntries.unshift({stamp,message:text});if(eventEntries.length>60)eventEntries.length=60;
  $('eventLog').textContent=eventEntries.map(e=>'['+e.stamp+'] '+e.message).join('\n');
}
const say=text=>{const old=$('message').textContent;$('message').textContent=text;if(old!==text)logEvent(text);};
$('clearLog').onclick=()=>{eventEntries.length=0;$('eventLog').textContent='Events cleared.';};
function finiteInput(id,min,max){const v=$(id).valueAsNumber;if(!Number.isFinite(v)||v<min||v>max)throw Error(`${id}: enter a value from ${min} to ${max}`);return v;}
function command(){return !simulation&&last?encode({type:1,seq:last.seq,ms:last.ms,flags:mode,v:[mode===5?0:pendulum.theta,mode===5?0:pendulum.omega,battery,origin,jog,controllerActive()&&pendulum.time<forceUntil?force:0,mode===2?jogSide:hardwareTrajectory.mode,mode===2?((config?.flags&1024)?jogDuration:0):hardwareTrajectory.distance,hardwareTrajectory.duration,hardwarePolicy==='auto_stop'?1:0]}):null;}
// At most one write in flight plus one newest packet. Never queue old states.
async function send(){
  pending=command();if(writing||!writer||!pending)return;
  writing=true;
  try{while(pending&&writer){const packet=pending;pending=null;const started=performance.now();await writer.write(packet);const finished=performance.now();writeDurationMs=finished-started;writeGapMs=lastWriteAt===null?0:finished-lastWriteAt;lastWriteAt=finished;}}
  catch(e){if(mode&&!interruption)interruption={message:'Serial write failed: '+e.message,boardMs:last?.ms,elapsed};mode=0;pending=null;say('Serial write failed: '+e.message);}
  finally{writing=false;}
}
function stop(message='Stopped. Encoder monitoring continues.'){
  if(simulation){void simAction({action:'pause'}).catch(e=>say(e.message));return;}
  if(mode && /fault|stale|gap|restart|disarmed|acknowledge/i.test(message) && !interruption)interruption={message,boardMs:last?.ms,elapsed};
  if(autoCharacterization&&!autoInternal&&message!=='Direction-check pulse complete.')autoCharacterization.cancelled=true;
  mode=0;force=0;forceUntil=0;jog=0;boardArmed=false;say(message);void send();
}
function reset(){
  if(simulation)return simAction(simSetup('configure_reset'));
  const lean=finiteInput('initial',-Infinity,Infinity);battery=finiteInput('battery',10,12.7);
  if(config&&config.v[6]>0&&Math.abs(lean/rad)>=config.v[6])throw Error('Initial lean exceeds the compiled tilt limit');
  clearHardwareCourse();
  stop();fallVisual=null;interruption=null;timingRows.length=0;lastWriteAt=null;writeGapMs=0;writeDurationMs=0;viewState=null;boardState=null;electricalFrame=null;origin=last?last.v[0]:0;pendulum.reset(lean);history=[];sideHistory=[];trackingHistory=[];elapsed=0;clearTrajectory();priorHardwareSpeed=null;
  say('Reset. Travel origin is the current encoder position.');
}
function ready(){
  if(switching||!last||performance.now()-lastAt>100||!config)throw Error('Wait for fresh encoder samples and board settings');
  if(!(last.flags&2))throw Error('Monitor-only firmware. Follow README before enabling the motor setting.');
  if(!$('reviewed').checked)throw Error('Complete the motor commissioning checks first');
  if(mode||last.flags&1)throw Error('Stop the motor first');
  if(fallVisual||interruption)throw Error('Reset the interrupted or failed experiment before running again');
  if(last.flags>>>8)throw Error('Clear the board fault before starting');
}
function simSetup(action){return {action,slalom_enabled:$('courseEnabled').checked,course_enabled:$('courseEnabled').checked,initial:finiteInput('initial',-Infinity,Infinity),battery:finiteInput('battery',8,12.7),trajectory:{enabled:$('trajectoryEnabled').checked,time_warp_enabled:$('trajectoryEnabled').checked&&$('trajectoryTimeWarp').checked,distance_m:finiteInput('trajectoryDistance',-20,20),duration_s:finiteInput('trajectoryDuration',1,120)},yaw:{wheelbase_m:finiteInput('wheelbaseM',.15,.8),tire_mu:finiteInput('tireMu',.05,1.5),inertia_scale:finiteInput('yawInertiaScale',.25,3),damping_scale:finiteInput('yawDampingScale',.25,3),scrub_scale:finiteInput('yawScrubScale',.25,3),enabled:$('yawEnabled').checked,target_deg:finiteInput('yawTarget',-180,180),duration_s:finiteInput('yawDuration',2,60)}};}
function start(next,jogDuty=0){
  if(simulation){if(next!==1)throw Error('Motor pulses are Hardware-only');return simAction(simSetup('configure_run'));}
  if(autoCharacterization&&!autoInternal)throw Error('Stop automated characterization first');
  ready();
  if(next===1){
    if(!config || (config.flags&3)!==3)throw Error('Controller firmware required; this board is monitor-only or pulse-only');
    if(hardwareTrajectory.mode && !(config.flags&128))throw Error('Trajectory-capable STM32 firmware required. Build and flash the updated controller.');
    if(feedback==='emulation' && !(config.flags&64))throw Error('Updated emulation firmware required: build and flash the new controller image.');
    if(hardwareTrajectory.mode===4 && !(config.flags&8192))throw Error('Slalom-capable firmware required; rebuild and flash first.');
    if(hardwareTrajectory.mode>=3 && (!(config.flags&256)||feedback==='encoder'))throw Error('Course requires updated firmware and Ideal or Unloaded Motor feedback mode.');
    next=feedback==='ideal'?3:feedback==='emulation'?7:4;
  }
  reset();mode=next;jog=jogDuty;runAt=performance.now();boardArmed=false;
  say(next!==2?'Starting controller on STM32…':'Starting bounded direction-check pulse…');void send();
}
const commissioningHeader='event,host_elapsed_ms,board_ms,sequence,pulse_id,selected_side,requested_pwm_percent,board_armed,fault,left_raw_count,right_raw_count,left_position_m,right_position_m,left_speed_m_s,right_speed_m_s,left_applied_pwm_percent,right_applied_pwm_percent,PA0_edges,PA1_edges,PA6_edges,PA7_edges,left_estimated_current_A,supply_config_V,right_estimated_current_A,requested_duration_ms'.split(',');
let commissioningRows=[],commissioningStart=null,commissioningPulse=0,commissioningSide='',commissioningDuty='',sideHistory=[],trackingHistory=[];
function commissioningRecord(event,f=null){
  if(commissioningStart===null)return;
  const row=[event,performance.now()-commissioningStart,f?.ms??'',f?.seq??'',commissioningPulse,commissioningSide,commissioningDuty,...Array(18).fill('')];
  if(f?.type===2){row[7]=Number(!!(f.flags&1));row[8]=f.flags>>>8;row[21]=f.v[5];row[22]=f.v[6];}
  if(f?.type===9){row.splice(9,8,f.count,f.flags&65535,...f.v.slice(0,4),f.v[4]*100,f.v[5]*100);if(mode===2&&(config?.flags&1024)){row[21]=f.v[6];row[23]=f.v[7];row[22]=battery;}}
  row[24]=jogDuration;
  if(f?.type===11){row[17]=f.v[0];row[18]=f.v[1];}
  if(f?.type===10){row[19]=f.v[0];row[20]=f.v[1];}
  if(commissioningRows.length<60000)commissioningRows.push(row);
}
function sample(f){
  if(f.type===9&&f.v.every(Number.isFinite))autoSideFrame={f,at:performance.now()};
  if(autoCharacterization&&f.type===2&&(f.flags&1)&&mode===2)autoCharacterization.ack=true;
  if([2,9,10,11].includes(f.type)&&f.v.every(Number.isFinite))commissioningRecord('packet_'+f.type,f);
  if(f.type===9&&f.v.every(Number.isFinite)){sideHistory.push([f.ms,f.count,f.flags&65535,...f.v.slice(0,4),f.v[4]*100,f.v[5]*100]);if(sideHistory.length>24000)sideHistory.shift();}
  if(f.type===12){if(!f.v.every(Number.isFinite)||f.v[0]<0||f.v[1]<0)return;trackingHistory.push([f.ms,...f.v.slice(0,10)]);if(trackingHistory.length>24000)trackingHistory.shift();$('rmsModel').textContent=`${Math.sqrt(f.v[0]).toFixed(3)} / ${Math.sqrt(f.v[1]).toFixed(3)}`;for(const [id,i] of [['trackingTarget',2],['trackingResidual',3],['trackingPosition',4],['pitchCorrection',5]])$(id).textContent=f.v[i].toFixed(3);return;}
  if(f.type===11){if(!f.v.every(Number.isFinite))return;$('leftGPIO').textContent=`${f.flags&1} / ${(f.flags>>1)&1}`;$('leftEdges').textContent=`${f.v[0]} / ${f.v[1]}`;const hex=n=>'0x'+(n>>>0).toString(16);$('leftTimer').textContent=`MODE ${hex(f.v[2])} AF ${hex(f.v[3])} SMCR ${hex(f.v[4])} CCMR1 ${hex(f.v[5])} CCER ${hex(f.v[6])} CR1 ${hex(f.v[7])} ARR ${f.v[8]}`;return;}
  if(f.type===10){if(!f.v.every(Number.isFinite))return;$('rightGPIO').textContent=`${f.flags&1} / ${(f.flags>>1)&1}`;$('rightEdges').textContent=`${f.v[0]} / ${f.v[1]}`;const hex=n=>'0x'+(n>>>0).toString(16);$('rightTimer').textContent=`MODE ${hex(f.v[2])} AF ${hex(f.v[3])} SMCR ${hex(f.v[4])} CCMR1 ${hex(f.v[5])} CCER ${hex(f.v[6])} CR1 ${hex(f.v[7])} ARR ${f.v[8]}`;return;}
  if(f.type===15){if(f.v.every(Number.isFinite)){synchronizedFrame=f;protectionRows.push([f.ms,15,...f.v]);}return;}
  if(f.type===14){if(!f.v.every(Number.isFinite))return;loadedFrame=f;protectionRows.push([f.ms,14,...f.v]);return;}
  if(f.type===13){if(!f.v.every(Number.isFinite))return;protectionFrame=f;protectionRows.push([f.ms,13,...f.v]);return;}
  if(f.type===9){if(!f.v.every(Number.isFinite))return;watchdogFrame=f;const pair=(a,b,n=3)=>`${a.toFixed(n)} / ${b.toFixed(n)}`;$('rightRawCount').textContent=f.flags&65535;$('sideCounts').textContent=`${f.count} / ${f.flags&65535}`;$('sidePositions').textContent=pair(f.v[0],f.v[1]);$('sideSpeeds').textContent=pair(f.v[2],f.v[3]);$('sideApplied').textContent=pair(f.v[4]*100,f.v[5]*100,1);$('sideWatchdog').textContent=pair(f.v[6],f.v[7]);return;}
  if(f.type===8){timingFrame=f;let el=document.getElementById('timingDiagnostic');if(!el){el=document.createElement('div');el.id='timingDiagnostic';$('age').parentElement.append(el);}el.textContent=`STM32 timing: interval ${f.v[0]} ms | compute ${f.v[1]} µs | peak ${f.v[2]} µs | missed interval ${f.v[3]} ms | TX skips ${f.v[4]} | odometry peak ${f.v[5]} µs | core peak ${f.v[6]} µs | output/TX peak ${f.v[7]} µs | RX peak ${f.v[8]} µs`;return;}
  if(f.type===3){
    if(!f.v.every(Number.isFinite)||f.v[6]<0)return;
    config=f;
    const pulse=f.count>0 && f.count<=2500 ? f.count/100 : null;
    $('jogLeft').textContent=pulse ? (f.flags&512?`Left motor +${pulse}% · selected duration`:`−${pulse}% pulse · selected duration`) : 'Update firmware for pulses';
    for(const [id,side] of [['jogLeftReverse','Left'],['jogRightReverse','Right']]){ $(id).hidden=!(f.flags&512); $(id).textContent=pulse?`${side} motor −${pulse}% · selected duration`:'Update firmware for pulses'; }
    $('jogRight').textContent=pulse ? (f.flags&512?`Right motor +${pulse}% · selected duration`:`+${pulse}% pulse · selected duration`) : 'Update firmware for pulses';
    $('config').textContent=`K = [${f.v.slice(0,4).map(v=>v.toFixed(3)).join(', ')}] · ${(1/f.v[7]).toFixed(0)} Hz · ${(100*f.v[4]).toFixed(0)}% PWM cap · force range derived from voltage, speed and current · ${f.v[8].toFixed(3)} A/motor model cap · ${f.v[9]} modeled motors / 1 physical demo motor`;return;
  }
  if(f.type===7){
    if(!f.v.every(Number.isFinite)){stop('Invalid course telemetry');return;}
    const applied=!!(f.flags&64);
    if(applied&&(f.flags&16)){channelSample={ms:f.ms,pwm:f.v.slice(4,6),current:f.v.slice(6,8)};if(mode)channelPeak=channelPeak.map((p,i)=>Math.max(p,Math.abs(channelSample.current[i])));}
    const stage=(f.flags>>>16)||(f.flags&15), dual=!!(f.flags&16), deg=x=>(x*180/Math.PI).toFixed(1);
    if(stage&&mode){
      const v=(f.count|0)/1e6,rate=f.v[2],dt=courseStamp===null?0:((f.ms-courseStamp)>>>0)/1000;
      if(dt>0&&dt<.15){coursePose[0]+=v*Math.cos(f.v[0])*dt;coursePose[1]+=v*Math.sin(f.v[0])*dt;if(dual){const speed=(f.v[8]+f.v[9])/2;coursePose[2]+=speed*Math.cos(f.v[3])*dt;coursePose[3]+=speed*Math.sin(f.v[3])*dt;}}
      courseStamp=f.ms;
      hardwareYaw={x_m:coursePose[0],y_m:coursePose[1],heading_rad:f.v[0],heading_deg:f.v[0]*180/Math.PI};
      const point={t:f.ms/1000,ref:f.v[1]*180/Math.PI,heading:hardwareYaw.heading_deg,x:coursePose[0],y:coursePose[1],ex:dual?coursePose[2]:null,ey:dual?coursePose[3]:null,lt:v-rate*.2032,rt:v+rate*.2032,lm:dual?f.v[8]:null,rm:dual?f.v[9]:null,lv:f.v[4]*battery,rv:f.v[5]*battery,la:f.v[6],ra:f.v[7],lp:f.v[4]*100,rp:f.v[5]*100};
      yawSamples.push(point);
      hardwareCourseRows.push([f.ms,stage,point.ref,point.heading,dual?f.v[3]*180/Math.PI:null,point.lt,point.rt,point.lm,point.rm,applied?null:point.lv,applied?null:point.rv,point.la,point.ra,applied?null:point.lp,applied?null:point.rp,point.x,point.y,point.ex,point.ey]);if(hardwareCourseRows.length>24000)hardwareCourseRows.shift();
    }
    const stageLabel=((config?.flags&8192)&&hardwareTrajectory.mode===4?(stage?courseLabel(stage):'Idle / stopped'):([ 'Idle','Forward 5 m','Right turn 1','Forward 5 m','Right turn 2','Forward 3 m','Final hold'][stage]||courseLabel(stage)));
    hardwareCourseStage={stage,label:stageLabel,at:performance.now()};
    $('hardwareCourseLive').textContent=stageLabel+
      ' | Virtual heading '+deg(f.v[0])+'° / '+deg(f.v[1])+'° | yaw '+deg(f.v[2])+'°/s'+
      (dual?' | Encoder heading '+deg(f.v[3])+'° | L/R speed '+f.v[8].toFixed(2)+' / '+f.v[9].toFixed(2)+' m/s':' | No dual feedback')+
      (applied?' | Applied PWM ':' | Requested PWM ')+(100*f.v[4]).toFixed(1)+' / '+(100*f.v[5]).toFixed(1)+'% | Modeled current '+f.v[6].toFixed(2)+' / '+f.v[7].toFixed(2)+' A';
    return;
  }
  if(f.type===6){if(!f.v.every(Number.isFinite)){stop('Invalid electrical telemetry');return;}electricalFrame=f;return;}
  if(f.type===5){if(!f.v.every(Number.isFinite)){stop('Invalid trajectory telemetry');return;}trajectoryFrame=f;return;}
  if(f.type===4){if(!f.v.every(Number.isFinite)){stop('Invalid board state');return;}boardState=f;return;}
  if(f.type!==2)return;
  if(!f.v.every(Number.isFinite)||f.v[7]<=0||f.v[8]<=0){stop('Invalid telemetry');return;}
  const now=performance.now();let dt=0;
  const priorModeCActive=!!(last?.flags&64);
  if(last){
    const ds=(f.seq-last.seq)>>>0;
    if(ds===0)return;
    if(ds>=0x80000000){stop('Board restarted or out-of-order telemetry. Reset the virtual pendulum.');config=null;last=null;}
    else dt=((f.ms-last.ms)>>>0)/1000;
  }
  if(mode&&last&&(now-lastAt>100||dt<=0||dt>.05))stop('Telemetry gap. Motor stopped; reset before continuing.');
  if(!simulation && (f.flags&16) && (f.flags&1) && mode && mode!==5) {
    mode=5;force=0;forceUntil=0;jog=0;
    say(f.flags&32?'Balance failed: controlled motor slowdown in progress.':'Automatic slowdown: measured motor speed leaves too little voltage headroom. Balancing disengaged.');
  }
  if((mode===3||mode===4||mode===7) && (!boardState || boardState.flags!==mode || ((f.ms-boardState.ms)>>>0)>60)){if(viewState || now-runAt>100){stop('Board state telemetry stale: motor stopped.');return;}}
  if((mode===3||mode===4||mode===7||mode===5) && boardState && (boardState.flags===mode || (mode===5 && boardState.flags===7) || (boardState.flags===0 && boardArmed && !(f.flags&1))) && ((f.ms-boardState.ms)>>>0)<=60){
    viewState=boardState;pendulum.theta=boardState.v[0];pendulum.omega=boardState.v[1];pendulum.accel=boardState.v[2];pendulum.time=boardState.v[9];
  }
  encoderDiagnostic=reconstructEncoderSample(last,f);
  last=f;lastAt=now;rateN++;
  if(now-rateAt>=1000){rate=rateN*1000/(now-rateAt);rateN=0;rateAt=now;}
  const fault=f.flags>>>8;
  timingRows.push([f.ms,now,dt*1000,writeGapMs,writeDurationMs,mode,Number(!!(f.flags&1)),fault]);
  if(!simulation && (f.flags&32) && !fallVisual && (mode===5 || controllerActive())){
    fallVisual={start:now,angle:pendulum.theta,sign:Math.sign(pendulum.theta)||1};
  }
  // Only the explicitly recoverable automatic-stop codes may keep mode 5 alive.
  if(fault && !(fallVisual && !(f.flags&1)) && !(mode===5 && (f.flags&16) && (f.flags&1) && (fault===24||fault===25||fault===26))){stop('Board fault: '+(faults[fault]||fault));}
  if((f.flags&64) && !priorModeCActive)
    logEvent('STM32 Mode C speed-opposing bias is active (model-based; not measured current).');
  if(f.flags&1)boardArmed=true;
  else if(mode&&boardArmed)stop(f.flags&32?'Balance failed. Motor disarmed; reset before another run.':mode===2?'Direction-check pulse complete.':'STM32 disarmed.');
  else if(mode&&now-runAt>200)stop('STM32 did not acknowledge motor enable.');
  if(mode===1&&dt>0){
    const activeForce=pendulum.time<forceUntil?force:0;
    try{
      pendulum.step(f.v[1],dt,activeForce);
      if(config.v[6]>0&&Math.abs(pendulum.theta)>=config.v[6])stop('Virtual tilt limit reached. Reset before another run.');
    }catch(e){stop(e.message);}
  }
  // Keep telemetry live after STOP, but freeze trajectory experiment time and charts.
  const trajectoryRunning=controllerActive() && !!(f.flags&1);
  if(trajectoryRunning && dt>0 && dt<=.05)elapsed+=dt;
  if(trajectoryRunning && trajectoryFrame && trajectoryFrame.seq===f.seq && trajectoryFrame.ms===f.ms && dt>0 && dt<=.05){
    const encoderSpeed=f.v[1],encoderAcceleration=priorHardwareSpeed===null?0:(encoderSpeed-priorHardwareSpeed)/dt;
    recordHardwareTrajectory({t:elapsed,reference:trajectoryFrame,encoderPosition:f.v[0]-origin,encoderSpeed,encoderAcceleration,
      predictedPosition:viewState?.v[3],predictedSpeed:viewState?.v[4],predictedAcceleration:viewState?.v[2],ideal:feedback==='ideal'});
  }
  priorHardwareSpeed=f.v[1];
  const activeForce=controllerActive()&&pendulum.time<forceUntil?force:0;
  history.push([elapsed,f.ms,f.count,displayedPosition(),displayedSpeed(),pendulum.theta*rad,pendulum.omega*rad,f.v[4]*100,f.v[2],f.v[3],f.v[5],activeForce,fault,'','',f.v[4]*f.v[6],'','','',f.v[0]-origin,f.v[1],viewState?viewState.v[5]:'',...Array(10).fill(''),Number(!!(f.flags&16))]);
  const row=history[history.length-1];
  // Normalize base width before writing any optional fields by index.
  // Otherwise setCsv() can extend the row and shift appended diagnostics.
  while(row.length<csvBaseFields.length-1)row.push('');
  const alignedTrajectory=trajectoryFrame?.seq===f.seq && trajectoryFrame?.ms===f.ms?trajectoryFrame:null;
  const alignedElectrical=electricalFrame?.seq===f.seq && electricalFrame?.ms===f.ms?electricalFrame:null;
  const setCsv=(name,value)=>{const i=csvBaseFields.indexOf(name)-1;/* source is added only during export */if(i>=0)row[i]=value;};
  if(alignedTrajectory){
    setCsv('trajectory_enabled',Number(alignedTrajectory.flags!==0));
    setCsv('trajectory_nominal_duration_s',alignedTrajectory.v[9]);
    setCsv('trajectory_configured_distance_m',alignedTrajectory.v[8]);
    setCsv('trajectory_virtual_time_s',alignedTrajectory.v[6]);
    setCsv('trajectory_clock_rate',alignedTrajectory.v[7]);
    setCsv('effective_lqr_position_ref_m',alignedTrajectory.v[0]);
    setCsv('effective_lqr_velocity_ref_m_s',alignedTrajectory.v[1]);
    setCsv('effective_ref_acceleration_diagnostic_m_s2',alignedTrajectory.v[2]);
    setCsv('trajectory_completed',Number(alignedTrajectory.flags!==0 && alignedTrajectory.v[6]>=alignedTrajectory.v[9]));
  }
  if(config?.v[8]!=null)setCsv('model_current_limit_A',config.v[8]);
  setCsv('command_current_left_A',f.v[5]);
  // Preserve all historical CSV indices and append diagnostics after them.
  row.push(encoderDiagnostic.valid?encoderDiagnostic.deltaCounts:'',
    encoderDiagnostic.valid?encoderDiagnostic.rawSpeedMps:'',
    encoderDiagnostic.valid?encoderDiagnostic.residualMps:'',
    boardState&&boardState.seq===f.seq&&boardState.ms===f.ms?boardState.v[2]:'',
    encoderDiagnostic.reason);
  row.push('','','', '2','hardware',feedback,alignedTrajectory?['balance','minimum_jerk','adaptive_time_warp'][alignedTrajectory.flags]:'',
    alignedTrajectory?'stm32_onboard':'',
    f.v[5],
    alignedElectrical&&feedback==='emulation'?alignedElectrical.v[1]:'',
    '', /* No physical current sensor is connected. */
    f.v[4],
    alignedElectrical&&feedback==='emulation'?alignedElectrical.v[4]:'',
    ...(alignedTrajectory?alignedTrajectory.v.slice(3,6):['','','']),
    ...(alignedTrajectory?alignedTrajectory.v.slice(0,3):['','','']));


}
async function readLoop(){
  try{
    while(reader){const {value,done}=await reader.read();if(done)break;
      const frames=parser.feed(value);for(const f of frames)sample(f);
      if(frames.some(f=>f.type===2))void send();
    }
  }catch(e){say('Serial input ended: '+e.message);}
  finally{if(reader){reader.releaseLock();reader=null;}stop('Disconnected or serial input stopped.');if(!disconnecting)void disconnect();}
}
async function connect(){
  if(simulation||switching||connecting||port)return;connecting=true;
  try{
    if(!navigator.serial)throw Error('Use desktop Chrome or Edge; this browser does not expose Web Serial');
    port=await navigator.serial.requestPort();await port.open({baudRate:230400,bufferSize:4096});
    clearHardwareCourse();
    parser=new Parser();last=null;config=null;boardState=null;electricalFrame=null;viewState=null;encoderDiagnostic=null;mode=0;history=[];lastAt=0;rate=0;rateN=0;rateAt=performance.now();
    writer=port.writable.getWriter();reader=port.readable.getReader();reading=readLoop();
    say('Connected. Waiting for firmware telemetry…');
  }catch(e){say(e.message);if(port){try{await port.close();}catch{}port=null;}}
  finally{connecting=false;}
}
async function disconnect(){
  if(disconnecting)return;disconnecting=true;stop('Disconnected.');
  try{
    if(reader){await reader.cancel();if(reading)await reading;}
    // Never leave a lock around a failed connection. A missing stop packet is
    // backed by the firmware's independent 60 ms freshness timeout.
    if(writer){try{await writer.abort();}catch{}try{writer.releaseLock();}catch{}writer=null;}
    if(port){try{await port.close();}catch{}port=null;}
  }finally{last=null;config=null;boardState=null;viewState=null;pending=null;disconnecting=false;}
}
function guarded(fn){return ()=>{try{const r=fn();if(r?.catch)r.catch(e=>say(e.message));}catch(e){say(e.message);}};}
$('connect').onclick=guarded(connect);$('disconnect').onclick=guarded(disconnect);
$('normalStop').onclick=guarded(()=>{
  if(simulation)return simAction({action:'stop'});
  if(!controllerActive()||!config||(config.flags&4)!==4)throw Error('Run with updated slowdown-capable firmware first');
  mode=5;force=0;forceUntil=0;jog=0;
  say('Slowing motor using estimated current. Balancing disengaged; STOP remains immediate.');void send();
});
$('run').onclick=guarded(()=>start(1));$('stop').onclick=()=>stop();$('reset').onclick=guarded(reset);
function jogPulse(sign,reverse=false){
  jogSide=(config?.flags&512)&&sign>0?1:0;
  if(!config || !(config.count>0 && config.count<=2500))throw Error('Flash updated pulse firmware first');
  const fraction=Number($('characterizationDuty')?.value??10)/ (config.count/100);
  jogDuration=Number($('characterizationDuration')?.value??200);
  if(![200,500,1000].includes(jogDuration)|| (jogDuration!==200&&!(config.flags&1024)))throw Error('Updated firmware required for longer pulses');
  if(!Number.isFinite(fraction)||fraction<=0||fraction>1)throw Error('Select a valid pulse fraction');
  const duty=((config.flags&512)?(reverse?-1:1):sign)*config.count/10000*fraction;
  start(2,duty);
  commissioningPulse++;commissioningSide=jogSide?'right':'left';commissioningDuty=duty*100;commissioningRecord('pulse_requested',last);
}
async function automatedCharacterization(){
  if(autoCharacterization||commissioningStart!==null)throw Error('Stop the current recording first');
  ready();
  if(!(config.flags&512)||!(config.flags&1024)||config.count<1000)throw Error('Dual-channel extended pulse firmware required');
  if(!writer||document.hidden)throw Error('Keep the connected dashboard visible');
  const job={cancelled:false,ack:false};autoCharacterization=job;
  const status=$('autoCharacterizationStatus'),startButton=$('autoCharacterizationStart');
  const duration=$('characterizationDuration'),duty=$('characterizationDuty');
  const oldDuty=duty.value,oldDuration=duration.value;
  const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
  const check=()=>{
    if(job.cancelled||document.hidden||!writer||!last||performance.now()-lastAt>100||!$('reviewed').checked||interruption||last.flags>>>8)throw Error('Cancelled or unsafe telemetry; inspect hardware before restarting');
    if(commissioningRows.length>=59000)throw Error('Recording capacity reached');
  };
  async function waitStopped(){
    const deadline=performance.now()+4000;let quietSince=null;
    while(performance.now()<deadline){
      check();
      const a=autoSideFrame;
      const quiet=!mode&&!(last.flags&1)&&a&&performance.now()-a.at<250&&Math.abs(a.f.v[2])<.005&&Math.abs(a.f.v[3])<.005&&Math.abs(a.f.v[4])<.001&&Math.abs(a.f.v[5])<.001;
      if(quiet){quietSince??=performance.now();if(performance.now()-quietSince>=400)return;}
      else quietSince=null;
      await delay(25);
    }
    throw Error('Motor did not confirm stationary');
  }
  const tests=[];
  for(const ms of [200,500,1000])for(const percent of [4,6,7,8,9,10])for(const side of [-1,1])for(const reverse of [false,true])tests.push({ms,percent,side,reverse});
  commissioningRows=[];commissioningPulse=0;commissioningSide='';commissioningDuty='';commissioningStart=performance.now();
  commissioningRecord('record_start',last);startButton.disabled=true;$('autoCharacterizationStop').disabled=false;
  $('commissionRecord').disabled=true;duty.disabled=duration.disabled=true;
  try{
    for(let i=0;i<tests.length;i++){
      const t=tests[i];await waitStopped();check();
      status.textContent=`Test ${i+1}/${tests.length}: ${t.side<0?'L':'R'} ${t.reverse?'reverse':'forward'} ${t.percent}% · ${t.ms} ms`;
      duty.value=String(t.percent);duration.value=String(t.ms);job.ack=false;
      autoInternal=true;try{jogPulse(t.side,t.reverse);}finally{autoInternal=false;}
      const deadline=performance.now()+t.ms+750;
      while(performance.now()<deadline){
        check();
        if(job.ack&&!mode&&!(last.flags&1))break;
        await delay(20);
      }
      if(!job.ack||mode||(last.flags&1))throw Error('Pulse acknowledgement or completion missing');
      commissioningRecord('pulse_complete',last);
      await waitStopped();
    }
    commissioningRecord('auto_complete',last);status.textContent='Complete — CSV ready to export';
  }catch(e){
    commissioningRecord('auto_abort',last);stop('Characterization stopped: '+e.message);status.textContent='Stopped — partial CSV retained. '+e.message;
  }finally{
    commissioningRecord('record_stop',last);commissioningStart=null;autoCharacterization=null;
    startButton.disabled=false;$('autoCharacterizationStop').disabled=true;$('commissionRecord').disabled=false;
    duty.disabled=duration.disabled=false;duty.value=oldDuty;duration.value=oldDuration;
  }
}
if(!simulation){
  const panel=document.createElement('div');panel.style.cssText='margin:8px 0;display:grid;gap:6px';
  const label=document.createElement('label');label.textContent='Characterization pulse (actual PWM %)';
  const select=document.createElement('select');select.id='characterizationDuty';
  for(const n of [1,2,3,4,5,6,7,8,9,10]){const option=document.createElement('option');option.value=n;option.textContent=n+'%';select.append(option);}
  select.value='4';label.append(select);panel.append(label);
  const durationLabel=document.createElement('label');durationLabel.textContent='Pulse duration';const duration=document.createElement('select');duration.id='characterizationDuration';for(const n of [200,500,1000]){const option=document.createElement('option');option.value=n;option.textContent=n+' ms';duration.append(option);}durationLabel.append(duration);panel.append(durationLabel);
  const note=document.createElement('small');note.textContent='Wheels suspended. Record commissioning, select a level, then pulse one side and direction. Wait for a complete stop before each pulse. Never exceed the firmware cap.';panel.append(note);
  const autoStart=document.createElement('button');autoStart.id='autoCharacterizationStart';autoStart.textContent='Start automated characterization (72 pulses)';autoStart.onclick=guarded(automatedCharacterization);
  const autoStop=document.createElement('button');autoStop.id='autoCharacterizationStop';autoStop.textContent='Stop automated characterization';autoStop.disabled=true;autoStop.onclick=()=>stop('Automated characterization cancelled.');
  const autoStatus=document.createElement('small');autoStatus.id='autoCharacterizationStatus';autoStatus.textContent='4–10% PWM, 200/500/1000 ms; both sides and directions. Stay with the rig. Export CSV after completion.';
  panel.append(autoStart,autoStop,autoStatus);
  $('jogLeft').parentElement.insertAdjacentElement('beforebegin',panel);
}
$('jogLeft').onclick=guarded(()=>jogPulse(-1));$('jogRight').onclick=guarded(()=>jogPulse(1));
$('jogLeftReverse').onclick=guarded(()=>jogPulse(-1,true));$('jogRightReverse').onclick=guarded(()=>jogPulse(1,true));
$('reviewed').onchange=()=>{if(!$('reviewed').checked)stop('Motor enable unchecked.');};
function disturb(continuous){
  if(simulation)return simAction({action:'force',force:finiteInput('force',-100,100),duration:finiteInput('duration',.01,10),continuous});
  if(!controllerActive())throw Error('Start the STM32 controller before applying a virtual force');
  force=finiteInput('force',-20,20);forceUntil=continuous?Infinity:pendulum.time+finiteInput('duration',.01,10);
  say(continuous?'Continuous virtual wind active.':'Timed virtual force applied.');
}
$('push').onclick=guarded(()=>disturb(false));$('wind').onclick=guarded(()=>disturb(true));$('clear').onclick=guarded(()=>{if(simulation)return simAction({action:'force',force:0});force=0;forceUntil=0;say('Virtual force cleared.');});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop('Tab hidden: motor stopped.');});
window.addEventListener('pagehide',()=>stop());
function telemetryExportData(){
  const headers=(BASE_CSV_HEADER+','+ENCODER_DIAGNOSTIC_HEADER+','+STANDARD_CSV_EXTRA+','+YAW_CSV_EXTRA).split(',');
  const rows=history.map(row=>[simulation?'pc_predicted':feedback==='ideal'?'board_ideal':feedback==='emulation'?'board_unloaded_emulation':'board_encoder',...Array.from({length:headers.length-1},(_,i)=>row[i]??'')]);
  // Presentation-only ordering: never change the internal history schema.
  // Both CSV and XLSX call this function, so their columns always match.
  const exportGroups=[
    // Experiment
    'source,schema_version,environment,feedback_mode,trajectory_mode,trajectory_reference_kind,time_s,board_ms',
    // Rover state
    'selected_travel_m,selected_speed_m_s,virtual_lean_deg,virtual_rate_deg_s,measured_encoder_travel_m,measured_encoder_speed_m_s',
    // Trajectory
    'trajectory_enabled,trajectory_completed,trajectory_nominal_duration_s,trajectory_configured_distance_m,trajectory_virtual_time_s,trajectory_clock_rate,trajectory_nominal_position_m,trajectory_nominal_velocity_m_s,trajectory_nominal_acceleration_m_s2,trajectory_effective_position_m,trajectory_effective_velocity_m_s,trajectory_effective_acceleration_m_s2,quintic_position_m,quintic_velocity_m_per_virtual_s,quintic_acceleration_m_per_virtual_s2,effective_lqr_position_ref_m,effective_lqr_velocity_ref_m_s,effective_ref_acceleration_diagnostic_m_s2',
    // Control and actuation
    'requested_force_N,limited_force_N,virtual_force_N,predicted_wheel_force_N,requested_pwm_left_percent,requested_pwm_right_percent,applied_pwm_percent,physical_pwm_fraction,virtual_loaded_pwm_fraction,voltage_left_V,voltage_right_V',
    // Motor electrical and limits
    'estimated_current_A,predicted_right_current_A,command_current_left_A,command_current_right_A,physical_motor_current_est_A,virtual_loaded_motor_current_pred_A,measured_motor_current_A,measured_motor_current_A_sensor,current_sample_basis,modeled_shaft_torque_Nm,interval_peak_current_A,run_peak_current_A,model_current_limit_A,run_current_limit_exceeded,brake_estimate_left_A,brake_estimate_right_A',
    // Protection
    'automatic_slowdown,headroom_policy,headroom_warning,headroom_warning_count,headroom_warning_active,headroom_warning_time_s,headroom_warning_speed_m_s,balance_assist_phase,balance_assist_active,balance_assist_force_N',
    // Encoder diagnostics
    'raw_count,encoder_count_delta,encoder_raw_speed_m_s,encoder_raw_minus_filtered_m_s,board_base_acceleration_m_s2,encoder_diagnostic_reason',
    // PC yaw and traction (blank for hardware)
    YAW_CSV_EXTRA,
    // Fault
    'fault'
  ];
  const orderedHeaders=exportGroups.flatMap(group=>group.split(','));
  if(orderedHeaders.length!==headers.length || new Set(orderedHeaders).size!==headers.length ||
      orderedHeaders.some(name=>!headers.includes(name)))throw Error('Telemetry export schema mismatch');
  const indices=orderedHeaders.map(name=>headers.indexOf(name));
  const orderedRows=rows.map(row=>indices.map(i=>row[i]));
  if(!simulation){const extra='hardware_course_stage,hardware_heading_target_deg,hardware_virtual_heading_deg,hardware_encoder_heading_deg,wheel_target_left_m_s,wheel_target_right_m_s,wheel_measured_left_m_s,wheel_measured_right_m_s,wheel_requested_left_V,wheel_requested_right_V,wheel_modeled_left_A,wheel_modeled_right_A,wheel_requested_left_percent,wheel_requested_right_percent,virtual_path_x_m,virtual_path_y_m,encoder_path_x_m,encoder_path_y_m'.split(',');const ti=orderedHeaders.indexOf('board_ms');let k=-1;for(const row of orderedRows){while(k+1<hardwareCourseRows.length&&hardwareCourseRows[k+1][0]<=row[ti])k++;row.push(...(k>=0&&row[ti]-hardwareCourseRows[k][0]<=100?hardwareCourseRows[k].slice(1):Array(extra.length).fill('')));}orderedHeaders.push(...extra);}
  if(!simulation){const ti=orderedHeaders.indexOf('board_ms');let k=-1;for(const row of orderedRows){while(k+1<sideHistory.length&&sideHistory[k+1][0]<=row[ti])k++;const p=sideHistory[k];row.push(...(p&&row[ti]-p[0]<=150?[...p,row[ti]-p[0]]:Array(10).fill('')));}orderedHeaders.push(...'side_sample_board_ms,left_raw_count,right_raw_count,left_encoder_position_m,right_encoder_position_m,left_encoder_speed_m_s,right_encoder_speed_m_s,left_applied_pwm_percent,right_applied_pwm_percent,side_sample_age_ms'.split(','));}
  if(!simulation){const ti=orderedHeaders.indexOf('board_ms');let k=-1;for(const row of orderedRows){while(k+1<trackingHistory.length&&trackingHistory[k+1][0]<=row[ti])k++;const p=trackingHistory[k];row.push(...(p&&row[ti]-p[0]<=150?[...p,row[ti]-p[0]]:Array(12).fill('')));}orderedHeaders.push(...'tracking_sample_board_ms,left_modeled_current_ema_A2,right_modeled_current_ema_A2,left_tracking_target_m_s,left_tracking_error_m_s,left_tracking_position_error_m,pitch_velocity_correction_m_s,ideal_reference_pitch_rad,ideal_reference_rate_rad_s,ideal_reference_position_m,ideal_reference_velocity_m_s,tracking_sample_age_ms'.split(','));}
  if(!simulation){const ti=orderedHeaders.indexOf('board_ms');let k=-1;for(const row of orderedRows){while(k+1<timingRows.length&&timingRows[k+1][0]<=row[ti])k++;const p=timingRows[k];row.push(...(p&&p[0]===row[ti]?p.slice(1):Array(7).fill('')),interruption?.message??'');}orderedHeaders.push(...'host_monotonic_ms,board_sample_interval_ms,host_write_completion_gap_ms,host_write_duration_ms,host_command_mode,board_armed,raw_board_fault,run_interruption_reason'.split(','));}
  if(!simulation){
    const ti=orderedHeaders.indexOf('board_ms');
    for(const [type,names] of [[15,'sync_loaded_left_A,sync_loaded_right_A,sync_unloaded_left_A,sync_unloaded_right_A,sync_unloaded_left_V,sync_unloaded_right_V,sync_left_emf_V,sync_right_emf_V,sync_center_position_m,sync_center_speed_m_s'],[14,'loaded_left_A,loaded_right_A,loaded_left_V,loaded_right_V,mode_c_bias_N,physical_stop_back_emf_V,left_back_emf_V,right_back_emf_V,loaded_voltage_limit_V,loaded_current_limit_A'],[13,'physical_peak_left_A,physical_peak_right_A,physical_brake_left_A,physical_brake_right_A,run_left_position_m,run_right_position_m,physical_left_ema_A2,physical_right_ema_A2,physical_model_limit_A,board_watchdog_events']]){
      const samples=protectionRows.filter(p=>p[1]===type);let k=-1;
      for(const row of orderedRows){while(k+1<samples.length&&samples[k+1][0]<=row[ti])k++;const p=samples[k];row.push(...(p&&row[ti]-p[0]<=450?[p[0],row[ti]-p[0],...p.slice(2)]:Array(12).fill('')));}
      orderedHeaders.push('protection_'+type+'_board_ms','protection_'+type+'_age_ms',...names.split(','));
    }
  }
  // Final presentation order includes auxiliary hardware streams, not just base history.
  const logicalGroups=[
    exportGroups[0],
    'hardware_course_stage,board_armed,host_command_mode',
    exportGroups[1],
    'run_left_position_m,run_right_position_m,left_encoder_position_m,right_encoder_position_m,left_encoder_speed_m_s,right_encoder_speed_m_s,wheel_measured_left_m_s,wheel_measured_right_m_s',
    exportGroups[2],
    'ideal_reference_position_m,ideal_reference_velocity_m_s,ideal_reference_pitch_rad,ideal_reference_rate_rad_s',
    'hardware_heading_target_deg,hardware_virtual_heading_deg,hardware_encoder_heading_deg,virtual_path_x_m,virtual_path_y_m,encoder_path_x_m,encoder_path_y_m',
    YAW_CSV_EXTRA,
    'wheel_target_left_m_s,wheel_target_right_m_s,left_tracking_target_m_s,left_tracking_error_m_s,left_tracking_position_error_m,pitch_velocity_correction_m_s',
    exportGroups[3],
    'wheel_requested_left_percent,wheel_requested_right_percent,left_applied_pwm_percent,right_applied_pwm_percent,wheel_requested_left_V,wheel_requested_right_V',
    'loaded_left_A,loaded_right_A,loaded_left_V,loaded_right_V,loaded_current_limit_A,loaded_voltage_limit_V',
    'sync_loaded_left_A,sync_loaded_right_A,sync_unloaded_left_A,sync_unloaded_right_A,sync_unloaded_left_V,sync_unloaded_right_V,sync_left_emf_V,sync_right_emf_V,sync_center_position_m,sync_center_speed_m_s,protection_15_board_ms,protection_15_age_ms',
    exportGroups[4],
    'wheel_modeled_left_A,wheel_modeled_right_A,physical_peak_left_A,physical_peak_right_A,physical_brake_left_A,physical_brake_right_A,physical_model_limit_A,physical_left_ema_A2,physical_right_ema_A2,left_modeled_current_ema_A2,right_modeled_current_ema_A2',
    exportGroups[5],
    'mode_c_bias_N,left_back_emf_V,right_back_emf_V,physical_stop_back_emf_V',
    exportGroups[6],
    'left_raw_count,right_raw_count',
    'fault,raw_board_fault,run_interruption_reason,board_watchdog_events',
    'host_monotonic_ms,board_sample_interval_ms,host_write_completion_gap_ms,host_write_duration_ms,side_sample_board_ms,side_sample_age_ms,tracking_sample_board_ms,tracking_sample_age_ms,protection_14_board_ms,protection_14_age_ms,protection_13_board_ms,protection_13_age_ms'
  ];
  const availableNames=new Set(orderedHeaders);
  const finalHeaders=[...new Set(logicalGroups.flatMap(g=>g.split(',')).filter(n=>availableNames.has(n)))];
  if(finalHeaders.length!==orderedHeaders.length||availableNames.size!==orderedHeaders.length)throw Error('Final CSV grouping mismatch: '+orderedHeaders.filter(n=>!finalHeaders.includes(n)).join(','));
  const finalIndices=finalHeaders.map(n=>orderedHeaders.indexOf(n));
  const finalRows=orderedRows.map(row=>{if(row.length!==orderedHeaders.length)throw Error('CSV row width mismatch');
    if(!simulation){const p=orderedHeaders.indexOf('sync_center_position_m'),v=orderedHeaders.indexOf('sync_center_speed_m_s'),age=orderedHeaders.indexOf('protection_15_age_ms');
      const valid=p>=0&&row[p]!==''&&Number.isFinite(row[p])&&row[age]<=250;
      row[orderedHeaders.indexOf('measured_encoder_travel_m')]=valid?row[p]:'';
      row[orderedHeaders.indexOf('measured_encoder_speed_m_s')]=valid?row[v]:'';
    }return finalIndices.map(i=>row[i]);});
  const now=new Date(),pad=n=>String(n).padStart(2,'0');
  const timestamp=`${now.getFullYear()}-${pad(now.getMonth()+1)}-${pad(now.getDate())}_${pad(now.getHours())}-${pad(now.getMinutes())}-${pad(now.getSeconds())}`;
  return {headers:finalHeaders,rows:finalRows,filename:`rover-${simulation?'simulation':'hardware'}_${timestamp}`};
}
$('commissionRecord').onclick=guarded(()=>{
  if(autoCharacterization)throw Error('Automated recording is active');
  if(simulation||mode||!last||performance.now()-lastAt>100)throw Error('Connect hardware and stop before recording');
  if(commissioningStart!==null){commissioningRecord('record_stop',last);commissioningStart=null;$('commissionRecord').textContent='Start commissioning recording';return;}
  commissioningRows=[];commissioningPulse=0;commissioningSide='';commissioningDuty='';commissioningStart=performance.now();commissioningRecord('record_start',last);$('commissionRecord').textContent='Stop commissioning recording';
});
$('commissionExport').onclick=guarded(()=>{
  if(!commissioningRows.length)throw Error('Record commissioning first');
  const blob=new Blob([commissioningHeader.join(',')+'\n'+commissioningRows.map(r=>r.join(',')).join('\n')],{type:'text/csv'}),url=URL.createObjectURL(blob),a=document.createElement('a');
  a.href=url;a.download='motor-commissioning_'+new Date().toISOString().replace(/[:.]/g,'-')+'.csv';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
});
$('export').onclick=guarded(()=>{
  const {headers,rows,filename}=telemetryExportData();
  const blob=new Blob([headers.join(',')+'\n'+rows.map(row=>row.join(',')).join('\n')],{type:'text/csv'}),url=URL.createObjectURL(blob),a=document.createElement('a');
  a.href=url;a.download=filename+'.csv';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
});
$('exportExcel').onclick=guarded(()=>{
  const {headers,rows,filename}=telemetryExportData();
  if(typeof window.exportRoverXlsx!=='function')throw Error('Excel export script did not load');
  window.exportRoverXlsx(headers,rows,filename+'.xlsx');
});
const ns='http://www.w3.org/2000/svg';
function node(tag,attrs,text){const n=document.createElementNS(ns,tag);for(const [k,v] of Object.entries(attrs))n.setAttribute(k,v);if(text)n.textContent=text;$('scene').append(n);return n;}
function draw(){
  const svg=$('scene'),w=svg.clientWidth,h=svg.clientHeight,scale=Math.min(210,w*.38),ground=h-42,geometry=simulation?simState?.geometry:null,py=ground-(geometry?.pivot_height_m??20/scale)*scale;
  const p=displayedPosition(),theta=fallVisual&&!simulation?fallVisual.sign*Math.min(Math.PI/2,Math.max(Math.abs(pendulum.theta),Math.abs(fallVisual.angle)+.5*10.3*Math.pow(Math.max(0,performance.now()-fallVisual.start)/1000,2))):pendulum.theta,camera=Math.abs(p)>.6?p-Math.sign(p)*.6:0,cx=w/2-camera*scale,x=cx+p*scale;
  svg.setAttribute('viewBox',`0 0 ${w} ${h}`);svg.replaceChildren();
  const line=(x1,y1,x2,y2,extra={})=>node('line',{x1,y1,x2,y2,stroke:'var(--line)','stroke-width':1,...extra});
  line(0,ground,w,ground);
  for(let i=Math.ceil(-cx/scale*2)/2;cx+i*scale<w;i+=.5){const q=cx+i*scale;if(q<20||q>w-20)continue;line(q,ground,q,ground+5);node('text',{x:q,y:ground+23,'text-anchor':'middle',class:'view-label'},i.toFixed(1)+' m');}
  line(x,py,x,py-scale,{'stroke-dasharray':'4 5'});
  const bodyWidth=geometry?geometry.chassis_length_m*scale:70;
  node('rect',{x:x-bodyWidth/2,y:py+3,width:bodyWidth,height:10,rx:4,fill:'var(--bg)',stroke:'var(--fg)'});
  const radius=last?last.v[8]:.0485,r=Math.max(5,radius*scale);
  for(const offset of [-24,24]){const wx=x+offset,wy=ground-r;node('circle',{cx:wx,cy:wy,r,fill:'var(--bg)',stroke:'var(--fg)'});for(let i=0;i<3;i++){const a=p/radius+i*Math.PI/3;line(wx-r*Math.sin(a),wy-r*Math.cos(a),wx+r*Math.sin(a),wy+r*Math.cos(a),{stroke:'var(--fg)'});}}
  const rod=geometry?.rod_length_m??1;
  const tx=x+Math.sin(theta)*scale*rod,ty=py-Math.cos(theta)*scale*rod;
  const failed=!!(fallVisual||interruption)&&!simulation,rodColor=failed?'var(--danger)':'var(--accent)';
  line(x,py,tx,ty,{stroke:rodColor,'stroke-width':5,'stroke-linecap':'round'});node('circle',{cx:tx,cy:ty,r:8,fill:rodColor});
  node('text',{x:tx+(theta>=0?14:-14),y:ty+4,'text-anchor':theta>=0?'start':'end',fill:'var(--fg)','font-size':11},(theta*180/Math.PI).toFixed(1)+'°');
  const f=controllerActive()&&pendulum.time<forceUntil?force:0;
  if(f){const dx=Math.sign(f)*Math.min(65,15+Math.abs(f)*6);line(tx-dx,ty,tx,ty,{stroke:'var(--danger)','stroke-width':2});node('text',{x:tx-dx,y:ty-12,class:'view-label'},f.toFixed(1)+' N');}
  if(interruption&&!simulation)node('text',{x:10,y:52,fill:rodColor,'font-size':12,'font-weight':700},'INTERRUPTED — last state, not live balance');
  if(fallVisual&&!simulation)node('text',{x:10,y:36,fill:rodColor,'font-size':12,'font-weight':700},last?.flags&1?'FAILURE — SLOWING DOWN':'FAILURE — STOPPED · reset required');
  node('text',{x:10,y:20,class:'view-label'},simulation?'Predicted travel + lean · no hardware output':last?(feedback==='ideal'?'Ideal state · physical motor output · encoder shown separately':feedback==='emulation'?'Encoder-driven virtual pendulum · loaded model supplies motor targets':'Travel follows encoder · virtual pendulum'):'Waiting for STM32 telemetry');
}
function plot(id,col,title){
  const c=$(id),w=c.clientWidth,h=150,dpr=devicePixelRatio||1;c.width=w*dpr;c.height=h*dpr;const g=c.getContext('2d');g.scale(dpr,dpr);
  const color=v=>{c.style.color=v;return getComputedStyle(c).color;};
  const stride=Math.max(1,Math.ceil(history.length/1500));const rows=history.filter((r,i)=>Number.isFinite(r[col])&&(i%stride===0||i===history.length-1));let lo=0,hi=0;for(const r of rows){lo=Math.min(lo,r[col]);hi=Math.max(hi,r[col]);}const pad=Math.max((hi-lo)*.15,col===5?.1:.005);
  const X=t=>55+t/Math.max(1e-6,elapsed)*(w-70),Y=v=>120-(v-lo+pad)/(hi-lo+2*pad)*90;
  g.font='12px system-ui';g.fillStyle=color('var(--muted)');g.fillText(title,55,14);g.strokeStyle=color('var(--line)');
  for(let i=0;i<3;i++){const v=lo-pad+(hi-lo+2*pad)*i/2,y=Y(v);g.beginPath();g.moveTo(55,y);g.lineTo(w-15,y);g.stroke();g.textAlign='right';g.fillText(v.toFixed(col===5?1:3),48,y+4);}
  g.textAlign='left';g.fillText((0).toFixed(1)+' s',55,144);g.textAlign='right';g.fillText(elapsed.toFixed(1)+' s',w-15,144);
  g.strokeStyle=color('var(--accent)');g.lineWidth=2;g.beginPath();rows.forEach((r,i)=>i?g.lineTo(X(r[0]),Y(r[col])):g.moveTo(X(r[0]),Y(r[col])));g.stroke();
}
const stageCue=createStageCue();
function renderCurrentStage(age,fresh){
  let label,stageKey=null,stageNumber='—';
  if(simulation){
    const phase=simState?.course_phase;
    const activeCourse=phase&&phase!=='off';
    if(!simState)label='Waiting for simulation telemetry';
    else if(age>=1000||simState.stale)label='Stage unavailable · simulation telemetry stale';
    else if(simState.status||simState.fell||simState.post_control)label='Traversal stopped · controller fault / balance ended';
    else if(simState.stopping||simState.stop_complete)label='Traversal stopped · slowdown';
    else if(activeCourse){
      const stage=simState.course_stage;
      if(phase.startsWith('slalom_'))stageNumber=String(stage).padStart(2,'0');
      if(simState.running)stageKey='simulation:'+phase;
      const detail=phase.startsWith('slalom_')?`Stage ${stage}/22 · ${courseLabel(stage)}`:
        ({stabilize:'Stabilizing before course',leg1:'Leg 1 · forward travel',turn:'Turning to next leg',leg2:'Leg 2 · forward travel',hold:'Final balance hold'}[phase]||'Unknown course stage');
      label=(simState.running?'':'Paused · ')+detail;
      if(phase==='slalom_21')label+=` · ${(simState.course_hold_s||0).toFixed(1)} / 30 s`;
    }else label=simState.running?'Course inactive · standalone experiment':'Idle · no course running';
  }else if(interruption||fallVisual||(fresh&&(last.flags>>>8)))label='Traversal stopped · fault / interruption';
  else if(!fresh)label='Stage unavailable · waiting for fresh STM32 telemetry';
  else if(mode===5)label='Traversal stopped · slowdown';
  else if(!mode&&!(last.flags&1))label='Idle / stopped';
  else if(!hardwareCourseStage||performance.now()-hardwareCourseStage.at>450)label='Stage unavailable · awaiting course telemetry';
  else if(!hardwareCourseStage.stage)label='Course inactive · standalone experiment';
  else {
    stageKey='hardware:'+hardwareCourseStage.stage;
    stageNumber=String(hardwareCourseStage.stage).padStart(2,'0');
    label=(hardwareTrajectory.mode===4?`Stage ${hardwareCourseStage.stage}/22 · `:'')+hardwareCourseStage.label;
  }
  const cue=stageCue(stageKey,performance.now());
  $('courseStageBanner').className='course-stage-banner'+(cue.highlight?' stage-change':'');
  $('stageNumber').textContent=stageNumber;
  if($('stageChangeCue').textContent!==cue.message)$('stageChangeCue').textContent=cue.message;
  $('stageChangeCue').hidden=!cue.highlight;
  if($('currentStage').textContent!==label)$('currentStage').textContent=label;
}
function render(){
  const age=performance.now()-lastAt,fresh=last&&age<100;
  if(!simulation&&mode&&!fresh)stop('Encoder telemetry stale: motor stopped.');
  $('status').textContent=interruption&&!simulation?'Experiment interrupted · reset required':!port?'Not connected':!last?'Waiting for firmware':!fresh?'Telemetry stale':mode===5?'Motor slowing':controllerActive()?'Controller running':mode===2?'Motor pulse':last.flags&2?'Motor stopped':'Encoder monitor · output locked';
  $('age').textContent=last?`Sample age ${Math.round(age)} ms · ${parser.errors} discarded bytes`:'No encoder samples';
  $('connect').disabled=!!port||connecting||switching;
  $('sourceMode').disabled=connecting||disconnecting||switching;$('disconnect').disabled=!port;
  const canRun=!interruption&&!fallVisual&&!switching&&!!fresh&&!!config&&!!(last.flags&2)&&$('reviewed').checked&&!mode&&!(last.flags&1)&&!(last.flags>>>8);
  $('run').disabled=!!autoCharacterization||!canRun || (config.flags&3)!==3;
  if(!simulation){const reason=interruption||fallVisual?'Reset interrupted experiment':switching?'Switching mode':!fresh?'Waiting for fresh telemetry':!config?'Waiting for firmware configuration':!(last.flags&2)?'Firmware output locked':!$('reviewed').checked?'Confirm safety review':last.flags>>>8?(faults[last.flags>>>8]||'Board fault '+(last.flags>>>8)):mode||(last.flags&1)?'Motor already active':(config.flags&3)!==3?'Commissioning-only firmware':'Ready to run';$('run').title=reason;if($('run').disabled)$('age').textContent+=' · Run blocked: '+reason;}
  if(!simulation){
    const modeC=!!(config?.flags&32);
    $('hardwareModeC').textContent=!config?
      'Connect STM32 to check Mode C firmware capability.':
      !modeC?'This board firmware does not advertise Mode C. Flash the updated controller-profile ELF with motor power off.':
      !last?'STM32 Mode C demo compiled in; waiting for encoder telemetry.':
      (last.flags&64)?'STM32 Mode C active: filtered virtual speed-opposing reference bias. Physical motor current is not measured.':
      'STM32 Mode C enabled in firmware; bias currently inactive. Existing encoder headroom stop remains active.';
  }
  $('feedbackMode').disabled=connecting||disconnecting||switching||!!mode;
  if(!simulation){for(const id of ['motionMode','hardwareCourse','trajectoryEnabled','trajectoryTimeWarp','trajectoryDistance','trajectoryDuration','trajectoryApply'])$(id).disabled=!!mode||connecting||disconnecting||switching;
    syncTrajectoryWarpAvailability();
    $('trajectoryStatus').textContent=['Balance in place','Normal-time minimum jerk','Time-warped minimum jerk','Legacy course','Full course + three-cone slalom'][hardwareTrajectory.mode]+' · '+hardwareTrajectory.distance+' m / '+hardwareTrajectory.duration+' s';}
  for(const id of ['jogLeft','jogRight','jogLeftReverse','jogRightReverse'])$(id).disabled=!!autoCharacterization||!canRun || !(config.count>0 && config.count<=2500);
  $('normalStop').disabled=!fresh||!controllerActive()||!config||(config.flags&4)!==4;
  $('push').disabled=$('wind').disabled=!controllerActive();
  if(simulation && simState){
    const available=age<1000&&!simBusy&&!switching;
    const tr=simState?.trajectory;
    if(tr){
      $('trajectoryStatus').textContent=tr.enabled?
        'Virtual time '+tr.phase_s.toFixed(2)+' / '+tr.duration_s.toFixed(2)+
        ' s · clock '+(tr.rate*100).toFixed(0)+'% · target '+
        tr.position_ref_m.toFixed(3)+' m · effective speed '+
        tr.velocity_ref_m_s.toFixed(3)+' m/s · effective accel '+
        tr.acceleration_ref_m_s2.toFixed(3)+' m/s² · raw quintic target '+
        (tr.raw_position_ref_m??0).toFixed(3)+' m'+
        (tr.frozen_for_balance?' · BALANCE PRIORITY — phase nearly frozen':'')+
        (tr.completed?' · trajectory complete':''):
        'Trajectory disabled. Original stationary-position LQR reference.';
      const editable=!!available&&!simState.running&&!simState.post_control&&!simState.building;
      for(const id of ['trajectoryEnabled','trajectoryTimeWarp','trajectoryDistance','trajectoryDuration'])
        $(id).disabled=!editable;
      syncTrajectoryWarpAvailability();
    }
    const yaw=simulation?simState.yaw_odometry:hardwareYaw;
    $('courseStatus').textContent=simState.course_phase==='off'?'Course disabled':simState.course_phase?.startsWith('slalom_')?courseLabel(simState.course_stage)+(simState.course_stage===21?' · '+simState.course_hold_s.toFixed(1)+' / 30 s':''):'Course phase: '+(simState.course_phase||'off');
    if(yaw){
      $('motionMode').disabled=!available||simState.running||simState.post_control||simState.building;
      $('courseEnabled').disabled=!available||simState.running||simState.post_control||simState.building;
      $('yawStatus').textContent=(yaw.enabled?'Yaw enabled':'Yaw disabled')+' · desired '+yaw.reference_heading_deg.toFixed(1)+'° · encoder '+yaw.heading_deg.toFixed(1)+'° · true model '+yaw.true_heading_deg.toFixed(1)+'° · yaw rate '+(yaw.yaw_rate_rad_s*180/Math.PI).toFixed(1)+'°/s'+(yaw.turning_limited?' · turning limited':'');
      for(const id of ['yawEnabled','yawTarget','yawDuration','yawInertiaScale','yawDampingScale','yawScrubScale','wheelbaseM','tireMu'])$(id).disabled=!available||simState.running||simState.post_control||simState.building;
    }
    $('headroomPolicy').disabled=!available||!!simState.running||!!simState.post_control;
    $('headroomStatus').textContent=simState.headroom_warning_count?
      'Warning #'+simState.headroom_warning_count+(simState.headroom_warning_active&&Number.isFinite(simState.headroom_warning_time)&&Number.isFinite(simState.headroom_warning_speed)?' at t='+simState.headroom_warning_time.toFixed(2)+' s, speed='+simState.headroom_warning_speed.toFixed(3)+' m/s. ':' — ')+(simState.headroom_warning_active?'Headroom warning active. ':'Headroom recovered. ')+(simState.auto_stop?'Automatic stop engaged.':'LQR continues.'):
      'Headroom threshold not crossed in this run.';
    if(simState.headroom_policy==='balance_aware')$('headroomStatus').textContent+=' Mode C bias: '+(simState.balance_assist_force_N??0).toFixed(2)+' N; '+(simState.balance_assist_active?'active':'inactive')+'.';
    $('status').textContent=!simState?'Simulation unavailable':age>=1000?'Simulation telemetry stale':simState.running?(simState.post_control?'Post-control motion':simState.stopping?'Simulation slowing':'Simulation running'):'Simulation paused';
    $('age').textContent='All values predicted · no STM32 / motor connection';
    $('run').disabled=!available||simState.running||simState.stale||simState.fell||!!simState.status||!!simState.auto_stop||!!simState.post_control;
    $('normalStop').disabled=!available||!simState.running||!!simState.stopping||!!simState.status||!!simState.auto_stop||!!simState.post_control;
    $('push').disabled=$('wind').disabled=!available||!simState.running||!!simState.stopping||!!simState.post_control;
    $('reset').disabled=$('rebuild').disabled=simBusy||switching;
    $('connect').disabled=$('disconnect').disabled=$('jogLeft').disabled=$('jogRight').disabled=$('jogLeftReverse').disabled=$('jogRightReverse').disabled=true;
  }
  const d=simulation?simState?.current_diagnostics:null;
  $('currentWarning').textContent=simulation?(d?
    (simState.post_control?'Controller off: motion continues under modeled zero-PWM braking; floor contact is approximate. ':simState.status?'Fault: state frozen. Main readings retain the last simulated interval; zero-PWM brake current is a separate estimate. ':'')+
    (d.run_over_limit?'Predicted current exceeded the model limit during this run. ':'')+
    (d.brake_over_limit?'Braking at this speed is predicted to exceed the current limit. ':'')+
    'Current is modeled, not measured or actively regulated.':'Waiting for current diagnostics; restart the dashboard launcher after updating.'):
    'No motor current sensor connected. Command current is a model estimate; MDD20A STOP and direction blanking brake the motor, and do not guarantee the model current limit.';
  if(last){const v=last.v;
    const values={position:displayedPosition().toFixed(3),speed:displayedSpeed().toFixed(3),rpm:(displayedSpeed()/(2*Math.PI*v[8])*60).toFixed(1),count:last.count,theta:(pendulum.theta*rad).toFixed(2),omega:(pendulum.omega*rad).toFixed(2),duty:(v[4]*100).toFixed(1),forceValue:`${v[2].toFixed(2)} / ${v[3].toFixed(2)}${last.flags&4?' *':''}`,current:v[5].toFixed(3),accel:pendulum.accel.toFixed(2),disturbance:(controllerActive()&&pendulum.time<forceUntil?force:0).toFixed(2),rate:rate.toFixed(0)};
    values.voltage=(v[4]*v[6]).toFixed(2);
    values.measuredPosition=simulation?'Not connected':synchronizedFrame&&mode&&((last.ms-synchronizedFrame.ms)>>>0)<=450?synchronizedFrame.v[8].toFixed(3):'—';
    values.measuredSpeed=simulation?'Not connected':v[1].toFixed(3);
    values.rawEncoderSpeed=!simulation&&encoderDiagnostic?.valid?encoderDiagnostic.rawSpeedMps.toFixed(4):'Unavailable';
    values.encoderCountDelta=!simulation&&encoderDiagnostic?.valid?String(encoderDiagnostic.deltaCounts):'Unavailable';
    values.encoderVelocityResidual=!simulation&&encoderDiagnostic?.valid?encoderDiagnostic.residualMps.toFixed(4):'Unavailable';

    values.torque=viewState&&controllerActive()&&fresh?viewState.v[5].toFixed(3):'Unavailable (stopped)';
    values.availableForce=viewState&&controllerActive()&&fresh?(feedback==='emulation'?'Tracking target '+viewState.v[7].toFixed(3)+' m/s · speed error '+viewState.v[8].toFixed(3)+' m/s':viewState.v.slice(7,9).map(x=>x.toFixed(2)).join(' to ')):'Unavailable';
    values.physicalPWM=simulation?'None (simulation)':fresh?(last.flags&1?'STM32 active':'STM32 stopped'):'Unknown (stale)';
    values.requestedPWM=simulation?simState.command.slice(4,6).map(v=>(v*100).toFixed(2)).join(' / '):viewState?(viewState.v[6]*100).toFixed(2)+' / —':'Not reported';
    values.commandCurrent=simulation?(d?d.command_A.map(x=>x.toFixed(3)).join(' / '):'Not reported'):(fresh&&last.flags&1?v[5].toFixed(3)+' / -':'Unavailable');
    values.peakCurrent=d?d.run_peak_A.toFixed(3):'Not reported';
    values.brakeCurrent=d?d.brake_estimate_A.map(x=>x.toFixed(3)).join(' / '):'Not reported';
    values.measuredCurrent=simulation?'Not connected':'No sensor';
    values.plantForce=simulation?simState.force.toFixed(3):'Not measured';
    values.rightCurrent=simulation?simState.currents[1].toFixed(3):'Awaiting dual-channel telemetry';
    if(simulation)values.current=simState.currents[0].toFixed(3);
    if(!simulation){const ch=fresh&&channelSample&&((last.ms-channelSample.ms)>>>0)<=250?channelSample:null;values.current=ch?ch.current[0].toFixed(3):'Awaiting dual-channel telemetry';values.rightCurrent=ch?ch.current[1].toFixed(3):'Awaiting dual-channel telemetry';values.voltage=ch?ch.pwm.map(x=>(x*v[6]).toFixed(2)).join(' / '):'Unavailable';values.peakCurrent=ch?channelPeak.map(x=>x.toFixed(3)).join(' / '):'Unavailable';const e=fresh&&electricalFrame&&(electricalFrame.flags&256)&&((last.ms-electricalFrame.ms)>>>0)<=350?electricalFrame:null;const p=fresh&&protectionFrame&&((last.ms-protectionFrame.ms)>>>0)<=350?protectionFrame:null;values.commandCurrent=e?e.v.slice(8,10).map(x=>x.toFixed(3)).join(' / '):'Unavailable';values.requestedPWM=e&&(e.flags&512)?e.v.slice(6,8).map(x=>(100*x).toFixed(2)).join(' / '):'Unavailable in this mode';values.peakCurrent=p?p.v.slice(0,2).map(x=>x.toFixed(3)).join(' / '):'Unavailable';values.brakeCurrent=p?p.v.slice(2,4).map(x=>x.toFixed(3)).join(' / '):'Unavailable';values.sidePositions=p?p.v.slice(4,6).map(x=>x.toFixed(3)).join(' / '):'Unavailable';}
    if(simulation)values.voltage=simState.command.slice(2,4).map(v=>v.toFixed(3)).join(' / ');
    for(const [id,value] of Object.entries(values)){const el=$(id);if(!el)continue;const full=String(value);el.title=full;el.textContent=/^(Unavailable|Awaiting|Not reported)/.test(full)?'—':full;}
  }
  // Run-scoped display: idle telemetry may retain the previous board fault.
  // Never suppress actual interlocks or change the board's fault state here.
  const active=!simulation&&!!mode&&boardArmed;
  const failed=!simulation&&!!(interruption||fallVisual||(active&&((last?.flags>>>8)||timingFrame?.flags)));
  const slowing=active&&fresh&&!!(last?.flags&16)&&!!(last?.flags&1);
  const assist=active&&fresh&&!!(last?.flags&64);
  const lf=active&&fresh&&loadedFrame&&last&&((last.ms-loadedFrame.ms)>>>0)<=450?loadedFrame:null;
  if(!simulation){const s=active&&fresh&&synchronizedFrame&&((last.ms-synchronizedFrame.ms)>>>0)<=450?synchronizedFrame:null;const age=s?((last.ms-s.ms)>>>0):0;const mark=age>250?' ~':'';for(const [id,i] of [['loadedLeftCurrent',0],['loadedRightCurrent',1],['current',2],['rightCurrent',3]]){const valid=s&&(i>=2||s.flags===7);$(id).textContent=valid?s.v[i].toFixed(3)+mark:'—';$(id).title=valid?'Synchronized model estimate; sample age '+age+' ms':'No fresh synchronized sample';} $('voltage').textContent=s?s.v.slice(4,6).map(x=>x.toFixed(2)).join(' / ')+mark:'—';}
  const physicalRatio=lf&&lf.v[5]>0?Math.max(lf.v[6],lf.v[7])/lf.v[5]:NaN;
  const loadedRatio=lf&&lf.v[8]>0&&lf.v[9]>0?Math.max(Math.abs(lf.v[0])/lf.v[9],Math.abs(lf.v[1])/lf.v[9],Math.abs(lf.v[2])/lf.v[8],Math.abs(lf.v[3])/lf.v[8]):NaN;
  const ratio=Math.max(physicalRatio,loadedRatio);
  const available=active&&!!lf&&Number.isFinite(ratio);
  const simRatio=simulation&&d&&simState.config.current_cap>0?Math.max(...d.command_A.map(Math.abs),...(d.predicted_A||[]).map(Math.abs))/simState.config.current_cap:NaN;
  const protection=protectionStatus({
    fault:simulation?!!(simState?.status||simState?.fell||simState?.post_control):!!(failed||(fresh&&(last?.flags>>>8))),
    slowing:simulation?!!simState?.stopping:slowing,
    assist:simulation?!!simState?.balance_assist_active:assist,
    warning:simulation?!!(simState?.headroom_warning_active||simState?.command?.[8]):false,
    active:simulation?!!simState?.running:active,
    available:simulation?!!simState&&age<1000&&!simState.stale&&!simState.building&&Number.isFinite(simRatio):available,
    ratio:simulation?simRatio:ratio
  });
  safetyBar.value=protection.value;
  safetyBar.style.accentColor=protection.color;
  safetyBar.style.setProperty('--safety-color',protection.color);
  safetyStatus.style.color=protection.color;
  safetyStatus.textContent=protection.label;
  if(available)safetyStatus.textContent+=' · '+(ratio*100).toFixed(0)+'% combined modeled utilization';
  loadedNumbers.textContent=available?'Loaded model L/R: '+lf.v.slice(0,2).map(x=>x.toFixed(3)).join(' / ')+' A · '+lf.v.slice(2,4).map(x=>x.toFixed(2)).join(' / ')+' V · Mode C bias '+lf.v[4].toFixed(2)+' N · physical utilization '+(physicalRatio*100).toFixed(0)+'% (modeled)':'Loaded model L/R: — A · — V · Mode C bias — N · headroom utilization —';
  loadedNumbers.title=loadedNumbers.textContent;safetyStatus.title=safetyStatus.textContent;
  if(!last)for(const [id] of metrics){const el=$(id);if(el)el.textContent='—';}
  if(simulation||hardwareYaw){const now=performance.now();if(now-lastYawPaint>=250){lastYawPaint=now;drawYawCharts();drawYawRover();}}
  renderCurrentStage(age,fresh);
  draw();const paintNow=performance.now();if(paintNow-lastPlotPaint>=250){lastPlotPaint=paintNow;plot('angle',5,simulation?'Predicted lean (°)':'Virtual lean (°)');plot('travel',3,simulation||feedback==='ideal'?'Predicted travel (m)':'Encoder travel (m)');renderTrajectoryCharts();}
}
function drawYawRover(){
  const canvas=$('yawRoverView'),rect=canvas.getBoundingClientRect();
  if(!rect.width||!rect.height||!(simulation?simState?.yaw_odometry:hardwareYaw))return;
  const dpr=Math.min(2,window.devicePixelRatio||1),w=Math.round(rect.width*dpr),h=Math.round(rect.height*dpr);
  if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}
  const ctx=canvas.getContext('2d'),yaw=simulation?simState.yaw_odometry:hardwareYaw;
  ctx.clearRect(0,0,w,h);
  const margin=24*dpr;
  const stride=Math.max(1,Math.ceil(yawSamples.length/1800));
  const pts=yawSamples.length?yawSamples.filter((p,i)=>i%stride===0||i===yawSamples.length-1):[{x:0,y:0}];
  const showCones=simulation?!!simState?.course_phase?.startsWith('slalom_'):hardwareTrajectory.mode===4;
  const cones=showCones?[[2,-5],[1,-5],[0,-5]]:[];
  const xs=pts.flatMap(p=>[p.x,p.ex].filter(Number.isFinite)),ys=pts.flatMap(p=>[p.y,p.ey].filter(Number.isFinite));
  xs.push(...cones.map(c=>c[0]));ys.push(...cones.map(c=>c[1]));
  const range=Math.max(1,Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys));
  const scale=Math.min(w-2*margin,h-2*margin)/range;
  const cx=(Math.max(...xs)+Math.min(...xs))/2,cy=(Math.max(...ys)+Math.min(...ys))/2;
  const px=x=>w/2+(x-cx)*scale,py=y=>h/2-(y-cy)*scale;
  ctx.strokeStyle='#0d9488';ctx.lineWidth=2*dpr;ctx.beginPath();
  pts.forEach((p,i)=>i?ctx.lineTo(px(p.x),py(p.y)):ctx.moveTo(px(p.x),py(p.y)));ctx.stroke();
  if(!simulation){ctx.strokeStyle='#e87945';ctx.setLineDash([5*dpr,3*dpr]);ctx.beginPath();let started=false;pts.forEach(p=>{if(!Number.isFinite(p.ex)||!Number.isFinite(p.ey))return;if(started)ctx.lineTo(px(p.ex),py(p.ey));else{ctx.moveTo(px(p.ex),py(p.ey));started=true;}});ctx.stroke();ctx.setLineDash([]);}
  cones.forEach(([cx,cy],i)=>{ctx.fillStyle='#f97316';ctx.fillRect(px(cx-.125),py(cy+.125),.25*scale,.25*scale);ctx.fillStyle='#94a3b8';ctx.font=(10*dpr)+'px sans-serif';ctx.fillText('Cone '+(i+1),px(cx)+5*dpr,py(cy)-5*dpr);});
  const x=px(yaw.x_m),y=py(yaw.y_m),angle=-(yaw.heading_rad??yaw.heading_deg*Math.PI/180);
  ctx.save();ctx.translate(x,y);ctx.rotate(angle);
  const len=showCones ? .45*scale : 38*dpr,width=showCones ? .40*scale : 29*dpr;
  ctx.fillStyle='#64748b';ctx.strokeStyle='#e2e8f0';ctx.lineWidth=dpr;
  ctx.fillRect(-len/2,-width/2,len,width);ctx.strokeRect(-len/2,-width/2,len,width);
  ctx.fillStyle='#1d4ed8';
  for(const dx of [-len*.32,len*.32])for(const dy of [-width*.4,width*.4])
    ctx.fillRect(dx-len*.09,dy-width*.075,len*.18,width*.15);
  ctx.strokeStyle='#f59e0b';ctx.lineWidth=3*dpr;ctx.beginPath();ctx.moveTo(0,0);ctx.lineTo(len*.7,0);ctx.stroke();
  ctx.restore();
  ctx.fillStyle='#94a3b8';ctx.font=(11*dpr)+'px sans-serif';
  ctx.fillText('Heading '+yaw.heading_deg.toFixed(1)+'°',8*dpr,16*dpr);
  ctx.fillText('Scale '+range.toFixed(1)+' m span',8*dpr,h-8*dpr);
  if(!simulation){$('yawPhysics').textContent='Teal: virtual path · Orange dashed: encoder dead reckoning · Equal scale in meters. Motor currents are modeled.';return;}
  $('yawPhysics').textContent='Left '+(yaw.left_wheel_force_N??0).toFixed(1)+' N / '+simState.currents[0].toFixed(2)+' A · Right '+(yaw.right_wheel_force_N??0).toFixed(1)+' N / '+simState.currents[1].toFixed(2)+' A · scrub '+(yaw.modeled_scrub_resistance_Nm??0).toFixed(2)+' N·m · lateral '+(yaw.estimated_chassis_lateral_force_N??0).toFixed(1)+' N (diagnostic only)'+(yaw.turning_limited?' · YAW LIMITED':'');
  const m=simState.yaw_balance_metrics;
  if(m){
    const ratio=m.total_control_samples?100*m.traction_limited_samples/m.total_control_samples:0;
    $('yawBalanceMetrics').textContent='Peak lean '+m.max_abs_lean_deg.toFixed(2)+'° · Peak motor current '+m.peak_current_A.toFixed(2)+' A · Traction-limited '+m.traction_limited_samples+'/'+m.total_control_samples+' samples ('+ratio.toFixed(1)+'%) · Yaw-limited '+m.yaw_limited_samples+' samples · Peak lateral load '+m.max_abs_lateral_force_N.toFixed(1)+' N'+(m.current_limit_exceeded?' · CURRENT LIMIT EXCEEDED':'');
  }
}
let lastYawPaint=-Infinity;
function drawYawCharts(){
  const renderOne=(id,xKey,yKeys)=>{
    const canvas=$(id),rect=canvas.getBoundingClientRect();
    if(!rect.width||!rect.height)return;
    const dpr=Math.min(2,window.devicePixelRatio||1),w=Math.max(1,Math.round(rect.width*dpr)),h=Math.max(1,Math.round(rect.height*dpr));
    if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}
    const ctx=canvas.getContext('2d');ctx.clearRect(0,0,w,h);
    if(yawSamples.length<2||w<=56*dpr||h<=56*dpr)return;
    const margin=28*dpr,values=yawSamples.flatMap(p=>yKeys.map(k=>p[k])).filter(Number.isFinite),xs=yawSamples.map(p=>p[xKey]);
    if(!values.length||!xs.every(Number.isFinite))return;
    let xmin=Math.min(...xs),xmax=Math.max(...xs),ymin=Math.min(...values),ymax=Math.max(...values);
    if(xmax-xmin<1e-6){xmin-=.5;xmax+=.5;}
    if(ymax-ymin<1e-6){ymin-=.5;ymax+=.5;}
    const px=x=>margin+(x-xmin)/(xmax-xmin)*(w-2*margin),py=y=>h-margin-(y-ymin)/(ymax-ymin)*(h-2*margin);
    ctx.strokeStyle='#8894a5';ctx.lineWidth=dpr;ctx.beginPath();ctx.moveTo(margin,margin);ctx.lineTo(margin,h-margin);ctx.lineTo(w-margin,h-margin);ctx.stroke();
    const colors={lt:'#3b82f6',lm:'#3b82f6',lv:'#3b82f6',la:'#3b82f6',lp:'#3b82f6',rt:'#f97316',rm:'#f97316',rv:'#f97316',ra:'#f97316',rp:'#f97316',ref:'#a855f7',heading:'#0d9488',y:'#0d9488'};
    const requested=new Set(simulation?['lt','rt','lv','rv','lp','rp','ref']:['lt','rt','ref']);
    yKeys.forEach((key,j)=>{ctx.beginPath();ctx.strokeStyle=colors[key];ctx.lineWidth=2*dpr;ctx.setLineDash(requested.has(key)?[6*dpr,4*dpr]:[]);
      let started=false;yawSamples.forEach(p=>{if(!Number.isFinite(p[key])){started=false;return;}if(!started){ctx.moveTo(px(p[xKey]),py(p[key]));started=true;}else ctx.lineTo(px(p[xKey]),py(p[key]));});ctx.stroke();});ctx.setLineDash([]);
    ctx.fillStyle='#8894a5';ctx.font=(10*dpr)+'px sans-serif';ctx.fillText(ymax.toFixed(1),2,margin);ctx.fillText(ymin.toFixed(1),2,h-margin);
  };
  $('wheelVoltageChart').previousElementSibling.textContent=simulation?'Requested voltage (V): L blue / R orange':'Applied PWM-equivalent voltage (V): L blue / R orange';
  $('wheelPWMChart').previousElementSibling.textContent=simulation?'Requested PWM (%): L blue / R orange':'Applied PWM (%): L blue / R orange';
  renderOne('yawHeadingChart','t',['ref','heading']);
  renderOne('yawPathChart','x',['y']);
  {renderOne('wheelTrackingChart','t',['lt','rt','lm','rm']);renderOne('wheelVoltageChart','t',['lv','rv']);renderOne('wheelCurrentChart','t',['la','ra']);renderOne('wheelPWMChart','t',['lp','rp']);}
}
function acceptSimulation(s){
  if(switching)return;
  const previous=elapsed,previousStatus=simState?.status,priorWarning=!!simState?.headroom_warning_active,priorAuto=!!simState?.auto_stop,priorAssist=!!simState?.balance_assist_active;
  if(s.t<(simState?.t??-1)||s.t===0&&simState?.t>0)yawSamples.length=0;
  simState=s;last=simulationFrame(s);lastAt=performance.now();
  const y=s.yaw_odometry;
  if(y&&(!yawSamples.length||s.t>yawSamples[yawSamples.length-1].t)){
    const halfTrack=$('wheelbaseM').valueAsNumber/2;
    const refSpeed=s.trajectory?.velocity_ref_m_s,refRate=y.reference_yaw_rate_deg_s*Math.PI/180;
    yawSamples.push({t:s.t,ref:y.reference_heading_deg,heading:y.heading_deg,x:y.x_m,y:y.y_m,
      lt:refSpeed-refRate*halfTrack,rt:refSpeed+refRate*halfTrack,
      lm:s.x[1]-y.yaw_rate_rad_s*halfTrack,rm:s.x[1]+y.yaw_rate_rad_s*halfTrack,
      lv:s.command[2],rv:s.command[3],la:s.currents[0],ra:s.currents[1],lp:s.command[4]*100,rp:s.command[5]*100});
    if(yawSamples.length>1500)yawSamples.shift();
  }
  if(s.t<previous||s.t===0)lastWarningEvent=0;
  recordTrajectory(s);
  if(s.balance_assist_active&&!priorAssist)logEvent('Mode C speed-reduction bias active: '+s.balance_assist_force_N.toFixed(2)+' N');
  if(s.headroom_warning_count>lastWarningEvent){logEvent('Voltage-headroom warning #'+s.headroom_warning_count+' at '+s.headroom_warning_time.toFixed(2)+' s');lastWarningEvent=s.headroom_warning_count;}
  if(s.auto_stop&&!priorAuto&&!s.headroom_warning)logEvent('Automatic slowdown engaged');
  elapsed=s.t;mode=s.running?(s.stopping?5:1):0;origin=0;rate=1/s.config.dt;
  $('headroomPolicy').value=s.headroom_policy||'auto_stop';
  pendulum.theta=s.x[2];pendulum.omega=s.x[3];pendulum.accel=s.acceleration;pendulum.time=s.t;
  force=s.push;forceUntil=force?Infinity:0;
  if(s.t<previous||s.t===0)history=[];
  if(!history.length||s.t!==previous||s.status!==previousStatus)history.push([s.t,s.t*1000,s.counts,s.x[0],s.x[1],s.x[2]*rad,s.x[3]*rad,s.command[4]*100,s.command[0],s.command[1],s.currents[0],s.push,s.status,s.command[4]*100,s.command[5]*100,s.command[2],s.command[3],s.currents[1],s.force,'','','',...(s.current_diagnostics?[...s.current_diagnostics.command_A,s.current_diagnostics.interval_peak_A,s.current_diagnostics.run_peak_A,s.current_diagnostics.limit_A,Number(s.current_diagnostics.run_over_limit),...s.current_diagnostics.brake_estimate_A,s.current_diagnostics.output_state,'']:Array(10).fill('')),Number(!!s.auto_stop),s.headroom_policy||'auto_stop',s.headroom_warning??0,s.headroom_warning_active?s.headroom_warning_time??'':'',s.headroom_warning_active?s.headroom_warning_speed??'':'',s.balance_assist_force_N??0,Number(!!s.balance_assist_active),
    Number(!!s.trajectory?.enabled),s.trajectory?.duration_s??'',
    s.trajectory_raw?.configured_distance_m??'',
    s.trajectory?.phase_s??'',s.trajectory?.rate??'',
    s.trajectory_raw?.position_m??'',
    s.trajectory_raw?.velocity_m_per_virtual_s??'',
    s.trajectory_raw?.acceleration_m_per_virtual_s2??'',
    s.trajectory?.position_ref_m??'',
    s.trajectory?.velocity_ref_m_s??'',
    s.trajectory?.acceleration_ref_m_s2??'',
    Number(!!s.trajectory?.completed),...Array(ENCODER_DIAGNOSTIC_HEADER.split(',').length).fill(''),
    s.headroom_warning_count??0,Number(!!s.headroom_warning_active),s.balance_assist_phase??'off','3','simulation','ideal',s.trajectory?.enabled?(s.trajectory?.time_warp_enabled?'adaptive_time_warp':'minimum_jerk'):'balance',
    'pc_model','','','',s.command[4], '',
    ...(s.trajectory_raw?.configured_distance_m!=null?[s.trajectory_raw.position_m??'',s.trajectory_raw.velocity_m_per_virtual_s??'',s.trajectory_raw.acceleration_m_per_virtual_s2??'']:['','','']),
    s.trajectory?.position_ref_m??'',s.trajectory?.velocity_ref_m_s??'',s.trajectory?.acceleration_ref_m_s2??'',...yawExportValues(s)]);

  $('config').textContent='PC compiled C · K = ['+s.K.map(v=>v.toFixed(3)).join(', ')+'] · '+(1/s.config.dt).toFixed(0)+' Hz · '+(s.config.duty_cap*100).toFixed(0)+'% physical PWM cap · '+(s.config.current_cap??1.375).toFixed(3)+' A modeled command limit · '+(s.headroom_policy==='warn_only'?'warning-only diagnostic':s.headroom_policy==='balance_aware'?'balance-aware Mode C':'automatic slowdown')+' · build '+s.build+' · pacing '+s.rate.toFixed(2)+'×';
  say(s.message);
}
async function simAction(action){
  // Serialize actions behind the current poll; never let an older response overwrite a reset.
  while(simBusy||simPolling)await new Promise(resolve=>setTimeout(resolve,10));
  simBusy=true;
  try{acceptSimulation(await simulationRequest(action));}
  finally{simBusy=false;}
}
async function pollSimulation(){
  if(!simulation||switching||simBusy||simPolling||performance.now()<retryAt)return;
  simPolling=true;
  try{acceptSimulation(await simulationRequest());}
  catch(e){retryAt=performance.now()+5000;say(e.message);}
  finally{simPolling=false;}
}
// Simulation forces may be larger than hardware virtual-pendulum disturbances.
$('battery').min=simulation?'8':'10';
$('battery').max='12.7';
$('force').min=simulation?'-100':'-20';
$('force').max=simulation?'100':'20';
if(simulation){
  // One obvious Reset action alongside Run and Stop; no Apply in setup.
  $('reset').textContent='Reset';
  $('run').textContent='Run';
  $('stop').textContent='Stop / Pause';
  $('run').parentElement.appendChild($('reset'));
}
$('headroomControls').hidden=false;
if(!simulation){$('headroomPolicy').querySelector('[value="warn_only"]').disabled=true;$('headroomPolicy').value='balance_aware';$('headroomExplanation').textContent='Mode C adds balance-aware bias. Automatic slowdown and physical motor protection remain mandatory in both hardware policies.';}
 $('yawControls').hidden=false;
 $('hardwareWheelCharts').hidden=false;
 $('yawSimulationSetup').hidden=!simulation;
 $('trajectoryControls').hidden=false;
 $('trajectoryApply').hidden=simulation;
$('trajectoryHeading').textContent=simulation?'Position trajectory · Simulation':'Position trajectory · STM32';
$('hardwareModeC').hidden=simulation;
// Adaptive time warping is meaningful only while following a quintic.
function syncTrajectoryWarpAvailability(){
  const follow=$('trajectoryEnabled').checked;
  if(!follow&&!simulation)$('trajectoryTimeWarp').checked=false;
  $('trajectoryTimeWarp').disabled=!follow || (simulation
    ? !!simState?.running || !!simState?.post_control || !!simState?.building || simBusy || switching
    : !!mode || connecting || disconnecting || switching);
}
function syncSimulationSetupVisibility(){
  $('hardwareCourseField').hidden=true;
  $('hardwareCourseLive').hidden=simulation;
  $('motionModeField').hidden=false;
  $('trajectoryEnabled').closest('label').hidden=true;
  $('courseEnabled').closest('label').hidden=true;
  $('yawEnabled').closest('label').hidden=true;
  if(!simulation){
    const motion=$('motionMode').value;
    $('hardwareCourse').checked=motion==='course';
    $('trajectoryEnabled').checked=motion==='forward'||motion==='course';
    for(const id of ['trajectoryTimeWarp','trajectoryDistance','trajectoryDuration'])$(id).closest('label').hidden=motion!=='forward';
    syncTrajectoryWarpAvailability();return;
  }
  const motion=$('motionMode').value;
  $('courseEnabled').checked=motion==='course';
  $('trajectoryEnabled').checked=['forward','course','combined'].includes(motion);
  $('yawEnabled').checked=['turn','course','combined'].includes(motion);
  syncTrajectoryWarpAvailability();
  const trajectoryOn=$('trajectoryEnabled').checked,yawOn=$('yawEnabled').checked;
  for(const id of ['trajectoryTimeWarp','trajectoryDistance','trajectoryDuration'])
    $(id).closest('label').hidden=!trajectoryOn;
  for(const id of ['yawTarget','yawDuration'])
    $(id).closest('label').hidden=!yawOn;
  $('yawStatus').hidden=!yawOn;
}
if(!simulation){for(const option of $('motionMode').options||[]){if(['turn','combined'].includes(option.value)){option.disabled=true;option.hidden=true;}}}
$('motionMode').onchange=syncSimulationSetupVisibility;
$('yawEnabled').onchange=syncSimulationSetupVisibility;
$('trajectoryEnabled').onchange=()=>{syncTrajectoryWarpAvailability();syncSimulationSetupVisibility();};
syncSimulationSetupVisibility();
syncTrajectoryWarpAvailability();
$('trajectoryApply').onclick=guarded(async()=>{
  if(!simulation && (mode || (last && (last.flags&1))))throw Error('Stop controller before changing trajectory');
  const distance=finiteInput('trajectoryDistance',-20,20);
  const duration=finiteInput('trajectoryDuration',1,120);
  if(!simulation){
    hardwareTrajectory={mode:$('hardwareCourse').checked?4:!$('trajectoryEnabled').checked?0:$('trajectoryTimeWarp').checked?2:1,distance,duration};
    reset();say('STM32 trajectory configured. Press Run to start; firmware capability checked on Run.');return;
  }
  throw Error('Simulation settings apply on Run or Reset');
});
let hardwarePolicy='balance_aware';
$('headroomPolicy').onchange=guarded(async()=>{
  if(!simulation){if(mode){$('headroomPolicy').value=hardwarePolicy;throw Error('Stop before changing policy');}if($('headroomPolicy').value==='warn_only'){$('headroomPolicy').value=hardwarePolicy;throw Error('Warning-only is simulation only');}hardwarePolicy=$('headroomPolicy').value;return;}
  const policy=$('headroomPolicy').value;
  if(!['auto_stop','warn_only','balance_aware'].includes(policy))throw Error('Unknown headroom policy');
  if(!simState||simState.running||simState.post_control)throw Error('Pause and reset before switching policy');
  await simAction({action:'set_headroom_policy',policy});
});
$('feedbackControls').hidden=simulation;
$('feedbackMode').value=feedback;
function describeFeedback(){
  $('source').textContent=simulation?'PC simulation · no physical output':feedback==='ideal'?'STM32 controller · ideal state · physical motor output':feedback==='emulation'?'STM32 loaded-rover emulation · unloaded motor tracks wheel motion':'STM32 controller · encoder state · virtual pendulum';
  $('position').previousElementSibling.textContent=feedback==='encoder'||feedback==='emulation'?'Encoder travel':'Predicted travel';
  $('speed').previousElementSibling.textContent=feedback==='encoder'?'Encoder speed':'Predicted speed';
}
$('feedbackMode').onchange=guarded(()=>{
  if(mode){$('feedbackMode').value=feedback;throw Error('Stop before changing feedback');}
  const next=$('feedbackMode').value;
  if(next!=='ideal'&&next!=='encoder'&&next!=='emulation')throw Error('Unknown feedback source');
  stop('Feedback changed. Reset and re-enable before running.');
  clearHardwareCourse();feedback=next;viewState=null;boardState=null;trajectoryFrame=null;electricalFrame=null;history=[];elapsed=0;clearTrajectory();priorHardwareSpeed=null;
  pendulum.reset(finiteInput('initial',-Infinity,Infinity));origin=last?last.v[0]:0;
  $('reviewed').checked=false;describeFeedback();
});
$('sourceMode').value=simulation?'simulation':'hardware';
$('sourceMode').onchange=guarded(async()=>{
  const next=$('sourceMode').value;switching=true;$('sourceMode').disabled=true;
  try{
    if(simulation){if(simState)await simAction({action:'pause'});}
    else {switching=true;stop('Switching mode: motor stopped.');await disconnect();}
    switching=true;location.search='?mode='+next;
  }catch(e){switching=false;$('sourceMode').value=simulation?'simulation':'hardware';say(e.message);}
  finally{$('sourceMode').disabled=false;}
});
$('rebuild').hidden=!simulation;$('rebuild').onclick=guarded(()=>simAction({action:'rebuild'}));
$('commissioning').hidden=$('hardwareDetails').hidden=simulation;
describeFeedback();
$('trajectoryComparison').hidden=false;
if(simulation){
  say('Loading compiled C simulator…');$('config').textContent='Waiting for PC compiled settings…';
  $('controllerHelp').textContent='Edit shared/rover_config.h or shared rover_control.c, then Rebuild C controller. Paused values describe the last simulated interval; no physical PWM is sent.';
  $('forceHelp').textContent='Positive force points right, applied to the simulated chassis by the nonlinear plant. Hardware mode instead forces the virtual pendulum at its center of mass.';
  $('hardwareDiagnostics').hidden=true;
  const labels={position:'Predicted travel',speed:'Predicted speed',count:'Encoder-equivalent count',theta:'Predicted lean',omega:'Predicted lean rate',duty:'Last applied model PWM (left)',accel:'Predicted base acceleration',current:'Predicted left current (last sample)',voltage:'Last applied model voltage L / R',rate:'Model sample rate'};
  for(const [id,label] of Object.entries(labels))$(id).previousElementSibling.textContent=label;
  $('connect').hidden=$('disconnect').hidden=true;
  void pollSimulation();setInterval(pollSimulation,50);
}
setInterval(render,40);render();
