// Diagnostic trajectory comparison; no motor or controller commands are changed.
const samples = [];
const MAX_SAMPLES = 2400;
const dims = [
  {name:'Position',unit:'m',actual:'position',planned:'position'},
  {name:'Velocity',unit:'m/s',actual:'velocity',planned:'velocity'},
  {name:'Acceleration',unit:'m/s²',actual:'acceleration',planned:'acceleration'}
];
function nominalQuintic(t,distance,duration) {
  const u=Math.max(0,Math.min(1,t/duration)),q=1-u;
  return {
    position:distance*(10*u**3-15*u**4+6*u**5),
    velocity:distance/duration*30*u*u*q*q,
    acceleration:distance/(duration*duration)*60*u*q*(1-2*u)
  };
}
export function clearTrajectory(){samples.length=0;}
export function recordHardwareTrajectory({t,reference,encoderPosition,encoderSpeed,encoderAcceleration,predictedPosition,predictedSpeed,predictedAcceleration,ideal}) {
  if(!reference || (reference.flags===0 && !reference.count) || !Number.isFinite(t))return;
  const previous=samples.at(-1);
  if(previous && t<previous.t-1e-8)samples.length=0;
  if(previous && Math.abs(t-previous.t)<1e-8)return;
  const warped={position:reference.v[0],velocity:reference.v[1],acceleration:reference.v[2]};
  const nominal={position:reference.v[3],velocity:reference.v[4],acceleration:reference.v[5]};
  const actual=ideal
    ?{position:predictedPosition,velocity:predictedSpeed,acceleration:predictedAcceleration}
    :{position:encoderPosition,velocity:encoderSpeed,acceleration:encoderAcceleration};
  if(![...Object.values(warped),...Object.values(nominal),...Object.values(actual)].every(Number.isFinite))return;
  samples.push({t,warped,nominal,actual,hardware:true,ideal,phase:['off','leg 1','turn 1','leg 2','turn 2','leg 3','hold'][reference.count]});
  if(samples.length>MAX_SAMPLES)samples.shift();
}
export function recordTrajectory(s) {
  if(!s.trajectory?.enabled){samples.length=0;return;}
  if(!Number.isFinite(s.t)||!Number.isFinite(s.x?.[0])||!Number.isFinite(s.x?.[1]))return;
  const previous=samples.at(-1);
  if(previous && s.t<previous.t-1e-8)samples.length=0;
  if(previous && Math.abs(s.t-previous.t)<1e-8)return;
  const duration=s.trajectory.duration_s;
  const distance=s.trajectory_raw?.configured_distance_m;
  if(!(duration>0)||!Number.isFinite(distance))return;
  const phase=s.course_phase||'off';
  const nominal=phase==='off'?nominalQuintic(s.t,distance,duration):
    phase==='leg1'||phase==='leg2'?nominalQuintic(s.course_phase_elapsed_s,distance,duration):
    {position:phase==='stabilize'?0:phase==='turn'?distance:2*distance,velocity:0,acceleration:0};
  if(phase==='leg2')nominal.position+=distance;
  const warped={
    position:s.trajectory.position_ref_m,
    velocity:s.trajectory.velocity_ref_m_s,
    acceleration:s.trajectory.acceleration_ref_m_s2
  };
  const actual={position:s.x[0],velocity:s.x[1],acceleration:s.acceleration};
  if(!Object.values(warped).every(Number.isFinite)||!Object.values(actual).every(Number.isFinite))return;
  samples.push({t:s.t,warped,nominal,actual,phase});
  if(samples.length>MAX_SAMPLES)samples.shift();
}
function color(name){return getComputedStyle(document.documentElement).getPropertyValue(name).trim();}
function drawPanel(canvas,kind,field,min,max,start,end){
  // Match the actual CSS display dimensions at the device pixel ratio.
  // This keeps numbers crisp under browser zoom, HiDPI, and resized windows.
  const rect=canvas.getBoundingClientRect();
  const width=Math.max(1,rect.width),height=Math.max(1,rect.height);
  const dpr=Math.max(1,window.devicePixelRatio||1);
  const pixelWidth=Math.round(width*dpr),pixelHeight=Math.round(height*dpr);
  if(canvas.width!==pixelWidth||canvas.height!==pixelHeight){
    canvas.width=pixelWidth;canvas.height=pixelHeight;
  }
  const ctx=canvas.getContext('2d');
  ctx.setTransform(pixelWidth/width,0,0,pixelHeight/height,0,0);
  ctx.clearRect(0,0,width,height);
  const left=76,right=width-20,top=22,bottom=height-36;
  const foreground=color('--fg')||'#ddd',muted=color('--muted')||'#888',line=color('--line')||'#555';
  ctx.font='600 14px system-ui';ctx.strokeStyle=line;ctx.fillStyle=foreground;ctx.lineWidth=1;
  const span=Math.max(1e-6,max-min),timeSpan=Math.max(1e-6,end-start);
  const X=t=>left+(t-start)/timeSpan*(right-left);
  const Y=value=>bottom-(value-min)/span*(bottom-top);
  for(let i=0;i<=4;i++){
    const value=min+(max-min)*i/4,y=Y(value);
    ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();
    ctx.textAlign='right';ctx.fillText(value.toFixed(Math.abs(value)<10?2:1),left-10,y+5);
  }
  ctx.textAlign='left';ctx.fillText(start.toFixed(1)+' s',left,height-12);
  ctx.textAlign='right';ctx.fillText(end.toFixed(1)+' s',right,height-12);
  let previousPhase=null;
  for(const sample of samples){
    if(sample.phase&&sample.phase!=='off'&&sample.phase!==previousPhase){
      ctx.strokeStyle=muted;ctx.setLineDash([3,4]);ctx.beginPath();ctx.moveTo(X(sample.t),top);ctx.lineTo(X(sample.t),bottom);ctx.stroke();
      ctx.fillStyle=muted;ctx.font='10px system-ui';ctx.textAlign='left';ctx.fillText(sample.phase,X(sample.t)+3,top+10);
    }
    previousPhase=sample.phase;
  }
  for(const [key,stroke,dash] of [[kind,color('--accent')||'#2aa',''],['actual',color('--danger')||'#c65','actual']]){
    ctx.beginPath();ctx.strokeStyle=stroke;ctx.lineWidth=2;ctx.setLineDash(dash?[6,4]:[]);
    let started=false,previousTime=null;
    for(const sample of samples) {
      const value=sample[key][field];if(sample.t<start||!Number.isFinite(value)){started=false;continue;}
      if(previousTime!==null && sample.t-previousTime>(sample.hardware?.5:1))started=false;
      previousTime=sample.t;
      if(!started){ctx.moveTo(X(sample.t),Y(value));started=true;}else ctx.lineTo(X(sample.t),Y(value));
    }
    if(started)ctx.stroke();
  }
  ctx.setLineDash([]);ctx.fillStyle=foreground;
}
export function renderTrajectoryCharts() {
  const section=document.getElementById('trajectoryComparison');
  if(!section||section.hidden)return;
  const status=document.getElementById('trajectoryComparisonStatus');
  if(!samples.length){status.textContent='Enable a trajectory and run the controller to record a comparison.';}
  else{const latest=samples.at(-1);status.textContent=latest.hardware ? 'Solid teal = STM32 planned reference · dashed orange = '+(latest.ideal?'predicted rover model':'encoder-derived wheel motion')+' · x-axis = elapsed hardware time (s). Encoder acceleration is a differentiated speed estimate, not an accelerometer measurement.' : 'Solid teal = planned reference · dashed orange = actual simulated rover · x-axis = simulation time (s). For a course, the unwarped reference restarts at each actual leg transition; it is not a separate unwarped course simulation.';}
  const start=samples.length?samples[0].t:0,end=samples.length?samples.at(-1).t:1;
  for(let i=0;i<dims.length;i++){
    const {planned,actual}=dims[i],values=samples.flatMap(s=>[s.warped[planned],s.nominal[planned],s.actual[actual]]);
    let min=Math.min(0,...values),max=Math.max(0,...values);
    const padding=Math.max((max-min)*.12,0.001);min-=padding;max+=padding;
    drawPanel(document.getElementById('trajectoryWarp'+i),'warped',planned,min,max,start,end);
    drawPanel(document.getElementById('trajectoryNominal'+i),'nominal',planned,min,max,start,end);
  }
}
