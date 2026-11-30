export const courseStages = [
  'Stabilizing before course', 'Leg 1 · forward 5 m', 'Right turn 1 · 90°',
  'Leg 2 · forward 5 m', 'Right turn 2 · 90°', 'Leg 3 · approach cone 1 at the 3 m mark (travel 2.1 m)',
  'Cone 1 · turn left to approach', 'Cone 1 · move to left side',
  'Cone 1 · turn forward', 'Cone 1 · pass on left',
  'Cone 2 · turn right to cross', 'Cone 2 · cross to right side',
  'Cone 2 · turn forward', 'Cone 2 · pass on right',
  'Cone 3 · turn left to cross', 'Cone 3 · cross to left side',
  'Cone 3 · turn forward', 'Cone 3 · pass on left and clear finish',
  'Finish · turn toward centerline', 'Finish · return to centerline',
  'Finish · face forward', 'Final balance · 30 continuous seconds',
  'Course complete · maintaining balance'
];
export function courseLabel(stage) { return courseStages[stage] ?? 'Unknown course stage'; }
// State takes priority over utilization. Missing data must never look safe.
export function protectionStatus({fault=false,slowing=false,assist=false,warning=false,active=false,available=false,ratio=NaN}) {
  const valid=active&&available&&Number.isFinite(ratio)&&ratio>=0;
  const state=fault?'fault':slowing?'slowing':!active?'idle':!valid?'unknown':
    ratio>=1?'limit':assist?'assist':warning||ratio>=.7?'warning':'normal';
  const colors={fault:'#dc2626',slowing:'#ea580c',limit:'#dc2626',assist:'#eab308',warning:'#eab308',normal:'#16a34a',idle:'#94a3b8',unknown:'#94a3b8'};
  const labels={fault:'Fault / interruption',slowing:'Slowdown active',limit:'Modeled limit reached',assist:'Mode C · balance-aware intervention',warning:'Reduced headroom',normal:'Normal control',idle:'Idle / stopped',unknown:'Protection telemetry unavailable'};
  return {state,color:colors[state],label:labels[state],value:fault||slowing?1:valid?Math.min(1,ratio):0};
}

// Trigger only on actual stage identity, never on hold-counter text updates.
export function createStageCue(durationMs=3500) {
  let previous=null,until=0,message='';
  return (stageKey,now)=>{
    if(stageKey===null){previous=null;until=0;message='';}
    else if(stageKey!==previous){
      message=previous===null?'Stage started':'Stage changed';
      previous=stageKey;until=now+durationMs;
    }
    return {highlight:stageKey!==null&&now<until,message:now<until?message:''};
  };
}
