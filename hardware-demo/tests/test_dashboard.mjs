// Run with: node --experimental-vm-modules hardware-demo/tests/test_dashboard.mjs
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {readFileSync} from 'node:fs';
const base=new URL('../web/',import.meta.url);
const dashboardHTML=readFileSync(new URL('index.html',base),'utf8');
// CSS display:flex on .row must never override [hidden] for hardware-only controls.
assert.match(dashboardHTML,/\[hidden\]\s*\{\s*display\s*:\s*none\s*!important\s*\}/);

// Redesign guardrails: preserve all control IDs and keep safety actions prominent.
const ids=[...dashboardHTML.matchAll(/id="([^"]+)"/g)].map(m=>m[1]);
assert.equal(new Set(ids).size,ids.length,'Dashboard IDs must remain unique');
for(const id of ['sourceMode','connect','disconnect','run','normalStop','stop',
  'commissioning','reviewed','feedbackMode','headroomPolicy','trajectoryEnabled',
  'trajectoryApply','trajectoryComparison','metrics','scene','export','exportExcel','eventLog',
  'initial','battery','push','wind','clear']) {
  assert.ok(ids.includes(id),'Missing existing dashboard interface: '+id);
}
assert.match(dashboardHTML,/class="commandbar"/);
assert.match(dashboardHTML,/xlsx-export\.js/);
assert.match(dashboardHTML,/id="configure"/);
assert.match(dashboardHTML,/id="analysis"/);
assert.match(dashboardHTML,/id="system"/);
assert.match(dashboardHTML,/id="stop" class="stop"/);
assert.ok(dashboardHTML.includes('.main-layout{display:grid'));
assert.ok(dashboardHTML.includes('@media(max-width:640px)'));

const s={t:0,x:[0,0,.01,0],counts:0,command:[1,1,.2,.2,.02,.02,.1,.1,0],currents:[.1,.1],force:1,acceleration:0,push:0,battery:11.1,K:[1,2,3,4],config:{dt:.01,radius:.0485,cpr:1920,duty_cap:.25},build:'test',rate:1,running:false,message:'Ready'};
async function dashboard(mode){
  const elements=new Map(),timers=[],requests=[],events={};let serialRequests=0;
  const element=id=>{
    if(elements.has(id))return elements.get(id);
    const e={id,valueAsNumber:1,value:'',checked:false,style:{setProperty(k,v){this[k]=v;}},insertAdjacentElement(){},querySelector(){return {};},clientWidth:500,clientHeight:320,textContent:'',previousElementSibling:{},parentElement:{insertAdjacentElement(){},appendChild(child){return child;}},closest(){return this.parentElement;},append(...children){children.forEach((c,i)=>{if(c.id){elements.set(c.id,c);c.previousElementSibling=children[i-1];}});},setAttribute(){},replaceChildren(){},getBoundingClientRect(){return {width:this.clientWidth,height:this.clientHeight,left:0,top:0,right:this.clientWidth,bottom:this.clientHeight};},getContext(){return new Proxy({},{get:()=>()=>{}});}};
    elements.set(id,e);return e;
  };
  element('battery').valueAsNumber=11.1;
  element('characterizationDuty').value='10';element('characterizationDuration').value='200';
  for(const [id,value] of Object.entries({wheelbaseM:.381,tireMu:.65,yawDuration:5,trajectoryDuration:8,trajectoryDistance:5}))element(id).valueAsNumber=value;
  const context=vm.createContext({URLSearchParams,performance,console,Uint8Array,DataView,Math,Number,Error,Promise,
    location:{search:'?mode='+mode},navigator:{serial:{requestPort(){serialRequests++;throw Error('No board');}}},
    document:{documentElement:{},getElementById:element,createElement:()=>element('temp'+Math.random()),createElementNS:()=>element('svg'+Math.random()),querySelector:()=>({content:'token'}),addEventListener:(k,v)=>events[k]=v},window:{devicePixelRatio:1,addEventListener(){}},
    setInterval:fn=>timers.push(fn),setTimeout,devicePixelRatio:1,getComputedStyle:()=>({color:'#000',getPropertyValue:()=>''}),
    fetch:async(url,options)=>{requests.push({url,options});const action=options?.body?JSON.parse(options.body).action:null;if(action==='run'||action==='configure_run')s.running=true;if(action==='pause'||action==='stop'||action==='configure_reset')s.running=false;return {ok:true,json:async()=>structuredClone(s)};}});
  const modules=new Map();
  async function load(name){
    if(modules.has(name))return modules.get(name);
    const m=new vm.SourceTextModule(readFileSync(new URL(name,base),'utf8')+(name==='app.js'?'\nexport {sample,command,render,acceptSimulation,history,reconstructEncoderSample};':''),{context});modules.set(name,m);
    await m.link(spec=>load(spec.replace('./','')));return m;
  }
  await (await load('app.js')).evaluate();
  element('characterizationDuty').value='10';element('characterizationDuration').value='200';
  await new Promise(r=>setTimeout(r,20));
  const render=timers.at(-1);render();
  return {element,requests,context,render,api:modules.get('app.js').namespace,serial:()=>serialRequests};
}
const sim=await dashboard('simulation');
assert.equal(sim.element('battery').min,'8');
assert.equal(sim.element('battery').max,'12.7');
assert.equal(sim.element('force').min,'-100');
assert.equal(sim.element('force').max,'100');

assert.equal(sim.serial(),0);assert.equal(sim.element('run').disabled,false);
assert.equal(sim.element('physicalPWM').textContent,'None (simulation)');
assert.equal(sim.element('requestedPWM').textContent,'2.00 / 2.00');
assert.equal(sim.element('commissioning').hidden,true);
sim.element('run').onclick();await new Promise(r=>setTimeout(r,20));sim.render();
assert.equal(sim.element('run').disabled,true);assert(sim.requests.some(r=>r.options?.body?.includes('run')));
sim.element('stop').onclick();await new Promise(r=>setTimeout(r,20));
assert.equal(s.running,false);
// The mock intentionally does not run a browser animation-frame loop.
// Refresh the rendered disabled state after the asynchronous Stop response.
sim.render();
assert.equal(sim.element('headroomControls').hidden,false);
assert.equal(sim.element('headroomPolicy').disabled,false);
sim.element('headroomPolicy').value='warn_only';
sim.element('headroomPolicy').onchange();
await new Promise(r=>setTimeout(r,20));
assert(sim.requests.some(r=>r.options?.body?.includes('"action":"set_headroom_policy"')));
sim.api.acceptSimulation({...s,headroom_policy:'warn_only',headroom_warning:1,headroom_warning_count:1,headroom_warning_active:true,headroom_warning_time:.34,headroom_warning_speed:1.30,
 message:'Diagnostic warning: LQR continues balancing.'});
sim.render();
assert.match(sim.element('headroomStatus').textContent,/Warning #1/);
assert.match(sim.element('eventLog').textContent,/Voltage-headroom warning/);
assert.match(sim.element('eventLog').textContent,/Diagnostic warning/);
sim.element('clearLog').onclick();
assert.match(sim.element('eventLog').textContent,/Events cleared/);
const hw=await dashboard('hardware');
assert.equal(hw.element('battery').min,'10');
assert.equal(hw.element('battery').max,'12.7');
assert.equal(hw.element('force').min,'-20');
assert.equal(hw.element('force').max,'20');

assert.equal(hw.requests.length,0);
assert.equal(hw.element('headroomControls').hidden,false);assert.equal(hw.element('run').disabled,true);
assert.equal(hw.element('status').textContent,'Not connected');assert.equal(hw.element('position').textContent,'—');
hw.element('run').onclick();assert.match(hw.element('message').textContent,/fresh encoder/);
assert.equal(hw.serial(),0);
console.log('Shared dashboard simulation actions, predictions, no automatic serial, hardware disconnected interlocks passed');

// Hardware samples remain encoder-authoritative and commands only echo virtual angles.
hw.api.sample({type:3,flags:3,v:[-50,-65,-448,-130,.25,10,.26,.01,1.375,4]});
hw.api.sample({type:2,seq:1,ms:10,count:1920,flags:2,v:[.3047,0,0,0,0,0,11.1,1920,.0485,.01]});
hw.element('reviewed').checked=true;hw.render();
assert.equal(hw.element('run').disabled,false);
assert.equal(hw.element('position').textContent,'0.305');
hw.element('run').onclick();assert.equal(hw.api.command()[12],4);
hw.api.sample({type:4,seq:2,ms:20,flags:4,v:[.01,0,0,.0001,.01,0,0,-20,20,.01]});
hw.api.sample({type:2,seq:2,ms:20,count:1921,flags:3,v:[.3048,.01,1,.8,.02,.1,11.1,1920,.0485,.01]});
hw.api.sample({type:4,seq:3,ms:120,flags:4,v:[.01,0,0,.0001,0,0,0,-20,20,.02]});
hw.api.sample({type:2,seq:3,ms:120,count:1921,flags:2,v:[.3048,0,0,0,0,0,11.1,1920,.0485,.01]});
assert.equal(hw.api.command()[12],0); // gap must send STOP, never simulate travel
hw.render();assert.equal(hw.element('position').textContent,'0.000');
console.log('Hardware sample rendering, arm checks and telemetry-gap STOP passed');
sim.element('sourceMode').value='hardware';sim.element('sourceMode').onchange();
await new Promise(r=>setTimeout(r,20));assert.equal(sim.context.location.search,'?mode=hardware');
hw.element('sourceMode').value='simulation';hw.element('sourceMode').onchange();
await new Promise(r=>setTimeout(r,20));hw.render();
assert.equal(hw.context.location.search,'?mode=simulation');assert.equal(hw.api.command(),null);
assert.equal(hw.element('position').textContent,'—');
console.log('Mode switches pause/disconnect and clear hardware telemetry passed');
const pulse = await dashboard('hardware');
const cfg = {type:3,count:1000,v:[-50,-65,-448,-130,.25,10,.26,.01,1.375,4]};
pulse.api.sample(cfg);
pulse.api.sample({type:2,seq:1,ms:10,count:0,flags:2,v:[0,0,0,0,0,0,12,1920,.0485,.01]});
pulse.element('reviewed').checked=true;pulse.render();
assert.equal(pulse.element('jogRight').textContent,'+10% pulse · selected duration');
for(const [id,expected] of [['jogRight',.1],['jogLeft',-.1]]) {
  pulse.element(id).onclick();
  const packet=pulse.api.command();
  assert.equal(packet[12],2,pulse.element('message').textContent);
  assert.ok(Math.abs(new DataView(packet.buffer,packet.byteOffset,packet.byteLength).getFloat32(36,true)-expected)<1e-6);
  pulse.api.sample({...cfg,count:0});
  // Reset through the UI before the next request.
  pulse.element('reset').onclick();
  pulse.api.sample(cfg);
}
pulse.api.sample({...cfg,count:0});pulse.render();
assert.equal(pulse.element('jogRight').disabled,true);
console.log('Firmware-advertised +/-10% pulse commands and old-firmware lockout passed');

const modes=await dashboard('hardware');
const newCfg={type:3,flags:3,count:1000,v:[-50,-65,-448,-130,.25,0,.26,.01,1.375,4]};
const telemetry=(seq,ms,flags=2)=>({type:2,seq,ms,count:100,flags,v:[.3,.1,3,3,.1,.1,12,1920,.0485,.01]});
modes.api.sample({...newCfg,flags:0});modes.api.sample(telemetry(1,10));
modes.element('reviewed').checked=true;modes.render();
assert.equal(modes.element('run').disabled,true);
modes.element('run').onclick();assert.equal(modes.api.command()[12],0);
modes.api.sample(newCfg);
modes.element('feedbackMode').value='ideal';modes.element('feedbackMode').onchange();
assert.equal(modes.element('reviewed').checked,false);
modes.element('reviewed').checked=true;modes.element('initial').valueAsNumber=5;
modes.element('run').onclick();
assert.equal(modes.api.command()[12],3);
assert.ok(Math.abs(new DataView(modes.api.command().buffer).getFloat32(20,true)-5*Math.PI/180)<1e-6);
modes.api.sample({type:4,seq:2,ms:20,flags:3,v:[.05,.01,.2,.8,.4,.1,.15,-25,25,.01]});
modes.api.sample(telemetry(2,20,3));modes.render();
assert.equal(modes.element('position').textContent,'0.800');
assert.equal(modes.element('measuredPosition').textContent,'—');
assert.equal(modes.element('torque').textContent,'0.100');
assert.equal(modes.element('feedbackMode').disabled,true);
modes.element('feedbackMode').value='encoder';modes.element('feedbackMode').onchange();
assert.equal(modes.api.command()[12],3); // no hot swap
modes.api.sample(telemetry(3,30,3)); // recent model state remains valid
assert.equal(modes.api.command()[12],3);
modes.api.sample(telemetry(10,100,3)); // virtual state older than 60 ms => STOP
assert.equal(modes.api.command()[12],0);
assert.match(modes.element('message').textContent,/Telemetry gap/);
console.log('Feedback selector, ideal/measured separation, board capability and stale-state STOP passed');

// New firmware advertises zero for no angle cutoff. Older caps remain respected.
const uncapped=await dashboard('hardware');
const noTilt={...newCfg,v:[-50,-65,-448,-130,1,0,0,.01,1.375,4]};
uncapped.api.sample(noTilt);uncapped.api.sample(telemetry(1,10));
uncapped.element('reviewed').checked=true;uncapped.element('initial').valueAsNumber=20;
uncapped.element('run').onclick();assert.equal(uncapped.api.command()[12],4);
assert.ok(Math.abs(new DataView(uncapped.api.command().buffer).getFloat32(20,true)-20*Math.PI/180)<1e-6);
uncapped.element('stop').onclick();uncapped.api.sample(newCfg);
uncapped.element('run').onclick();assert.equal(uncapped.api.command()[12],0);
assert.match(uncapped.element('message').textContent,/tilt limit/);
uncapped.api.sample(noTilt);uncapped.element('initial').valueAsNumber=NaN;
uncapped.element('run').onclick();assert.equal(uncapped.api.command()[12],0);
console.log('No angle cutoff supported, old firmware limits and finite-input checks preserved');

const diagnosticUI=await dashboard('simulation');
const beforeFault={...structuredClone(s),t:2.66,running:true,status:0,
  command:[1,1,-12,-12,-1,-1,1.375,1.375,1],currents:[1.46,1.46],
  current_diagnostics:{command_A:[1.375,1.375],interval_peak_A:1.46,run_peak_A:1.46,
    limit_A:1.375,run_over_limit:true,brake_estimate_A:[6.96,6.96],brake_over_limit:true,
    output_state:'last_simulated_sample'}};
diagnosticUI.api.acceptSimulation(beforeFault);
const historyBefore=diagnosticUI.api.history.length;
diagnosticUI.api.acceptSimulation({...beforeFault,running:false,status:5,
 current_diagnostics:{...beforeFault.current_diagnostics,output_state:'fault_brake_preview'}});
diagnosticUI.render();
assert.equal(diagnosticUI.api.history.length,historyBefore+1); // same-time fault is retained
assert.equal(diagnosticUI.element('current').textContent,'1.460');
assert.equal(diagnosticUI.element('commandCurrent').textContent,'1.375 / 1.375');
assert.equal(diagnosticUI.element('brakeCurrent').textContent,'6.960 / 6.960');
assert.equal(diagnosticUI.element('measuredCurrent').textContent,'Not connected');
assert.match(diagnosticUI.element('currentWarning').textContent,/Fault: state frozen/);
assert.match(diagnosticUI.element('currentWarning').textContent,/exceeded/);
// Check the stable CSV field position, not a trailing-array offset:
// new telemetry fields may be appended without moving current_sample_basis.
assert.equal(diagnosticUI.api.history.at(-1)[30],'fault_brake_preview');
console.log('Current diagnostics, brake preview and same-time fault CSV sample passed');

const slowdown=await dashboard('hardware');
slowdown.api.sample(newCfg);slowdown.api.sample(telemetry(1,10));
slowdown.element('reviewed').checked=true;slowdown.element('run').onclick();
slowdown.render();assert.equal(slowdown.element('normalStop').disabled,true);
slowdown.api.sample({...newCfg,flags:7});slowdown.render();
assert.equal(slowdown.element('normalStop').disabled,false);
slowdown.element('normalStop').onclick();assert.equal(slowdown.api.command()[12],5);
slowdown.render();assert.equal(slowdown.element('normalStop').disabled,true);
slowdown.element('stop').onclick();assert.equal(slowdown.api.command()[12],0);
s.stopping=false;s.running=true;s.status=0;
const simStop=await dashboard('simulation');simStop.element('normalStop').onclick();
await new Promise(r=>setTimeout(r,20));
assert(simStop.requests.some(r=>r.options?.body?.includes('"action":"stop"')));
console.log('Separate normal stop, capability gate and immediate STOP override passed');

const automatic=await dashboard('hardware');
automatic.api.sample({...newCfg,flags:15});automatic.api.sample(telemetry(1,10));
automatic.element('reviewed').checked=true;automatic.element('run').onclick();
automatic.api.sample({type:4,seq:2,ms:20,flags:5,v:[.1,0,0,.2,.4,0,.1,-20,20,.02]});
automatic.api.sample(telemetry(2,20,19));
assert.equal(automatic.api.command()[12],5);
assert.match(automatic.element('message').textContent,/Automatic slowdown/);
// Automatic slowdown is the pre-existing CSV field at history index 32;
// appended encoder diagnostics must not change its location.
assert.equal(automatic.api.history.at(-1)[32],1);
automatic.element('stop').onclick();assert.equal(automatic.api.command()[12],0);
console.log('Autonomous slowdown handshake, reason and CSV intervention marker passed');

const failedBalance=await dashboard('hardware');
failedBalance.api.sample({...newCfg,flags:31});failedBalance.api.sample(telemetry(1,10));
failedBalance.element('reviewed').checked=true;failedBalance.element('run').onclick();
failedBalance.api.sample({type:4,seq:2,ms:20,flags:5,v:[Math.PI/2,0,0,.2,0,0,0,-20,20,.02]});
failedBalance.api.sample(telemetry(2,20,51));
assert.equal(failedBalance.api.command()[12],5);
assert.match(failedBalance.element('message').textContent,/Balance failed/);
failedBalance.api.sample({type:4,seq:3,ms:30,flags:0,v:[Math.PI/2,0,0,.2,0,0,0,0,0,.02]});
failedBalance.api.sample(telemetry(3,30,50));
assert.equal(failedBalance.api.command()[12],0);
assert.match(failedBalance.element('message').textContent,/Balance failed/);
console.log('Failed-balance reason survives slowdown and completion');


// Offline-only regression: reconstruct instantaneous encoder velocity from
// unsigned TIM2 snapshots, without changing firmware or motor commands.
const diag=await dashboard('hardware');
const d=diag.api.reconstructEncoderSample;
const frame=(seq,ms,count,filtered=0)=>({type:2,seq,ms,count,flags:2,
  v:[0,filtered,0,0,0,0,12,1920,.0485,.01]});
const oneCount=2*Math.PI*.0485/1920/.01;
assert.equal(d(null,frame(1,10,0)).valid,false);
let result=d(frame(1,10,0),frame(2,20,1,.004));
assert.equal(result.deltaCounts,1);
assert.ok(Math.abs(result.rawSpeedMps-oneCount)<1e-9);
assert.ok(Math.abs(result.residualMps-(oneCount-.004))<1e-9);
assert.equal(d(frame(2,20,1),frame(3,30,0)).deltaCounts,-1);
assert.equal(d(frame(1,10,0xffffffff),frame(2,20,0)).deltaCounts,1);
assert.equal(d(frame(1,10,0),frame(2,20,0xffffffff)).deltaCounts,-1);
assert.equal(d(frame(1,10,0),frame(3,30,1)).valid,false); // dropped sample
assert.equal(d(frame(1,10,0),frame(2,40,1)).valid,false); // timing gap
assert.equal(d(frame(1,10,0),frame(2,20,0x80000000)).valid,false); // ambiguous delta
assert.equal(d(frame(1,10,0),frame(2,20,5000)).reason,'implausible');
// First reading is intentionally unavailable; subsequent valid reading
// appears in both metrics and appended, index-stable CSV diagnostics.
diag.api.sample({type:3,flags:3,v:[-50,-65,-448,-130,.25,0,0,.01,1.375,4]});
diag.api.sample(frame(1,10,0));
diag.api.sample({type:4,seq:2,ms:20,flags:0,v:[0,0,.25,0,0,0,0,0,0,0]});
diag.api.sample(frame(2,20,1,.004));
diag.render();
assert.equal(diag.element('encoderCountDelta').textContent,'1');
assert.equal(diag.element('rawEncoderSpeed').textContent,oneCount.toFixed(4));
const lastRow=Array.from(diag.api.history.at(-1));
const diagnosticStart=lastRow.length-19-5;
assert.equal(lastRow[diagnosticStart],1);
assert.ok(Math.abs(lastRow[diagnosticStart+1]-oneCount)<1e-9);
assert.equal(lastRow[diagnosticStart+3],.25);
diag.api.sample(frame(4,40,2,.004));
assert.equal(diag.api.history.at(-1)[diagnosticStart+4],'gap');
console.log('Encoder wraparound, signed counts, filtered residual, skipped sample, bad timing and CSV diagnostics passed');


// Regression: trajectory telemetry must not shift standardized CSV fields.
const aligned=await dashboard('hardware');
aligned.api.sample({type:3,flags:3,v:[-50,-65,-448,-130,.25,0,0,.01,1.375,4]});
aligned.api.sample({type:5,seq:1,ms:10,flags:2,v:[.1,.02,.03,.11,.022,.033,1,.9,.2,8]});
aligned.api.sample(frame(1,10,0));
const alignedRow=Array.from(aligned.api.history.at(-1));
assert.equal(alignedRow.length,75,'CSV data row must match 76-column header including source');
assert.equal(alignedRow[59],'2','schema_version must remain in its own column');
assert.equal(alignedRow[60],'hardware','environment must remain aligned');
assert.equal(alignedRow[61],'encoder','feedback mode must remain aligned');
assert.equal(alignedRow[62],'adaptive_time_warp','trajectory mode must remain aligned');
assert.equal(alignedRow[63],'stm32_onboard','trajectory reference kind must remain aligned');
assert.equal(alignedRow[64],0,'physical motor estimate must not contain a text field');
assert.equal(alignedRow[69],.11,'nominal position must remain aligned');
assert.equal(alignedRow[72],.1,'effective position must remain aligned');
console.log('Standardized CSV trajectory alignment regression passed');

const courseUI=await dashboard('hardware');
courseUI.api.sample({type:7,seq:1,ms:10,count:0,flags:18,v:[-1,-1.57,-.1,-.9,.1,-.1,.2,-.2,.03,-.03]});
assert.match(courseUI.element('hardwareCourseLive').textContent,/Right turn 1/);
assert.match(courseUI.element('hardwareCourseLive').textContent,/Modeled current/);
console.log('Hardware course telemetry display passed');

// Course rendering must use hardware state even when no PC simulation exists.
// Enter an active controller mode: idle course packets only update the status label.
courseUI.api.sample(newCfg);
courseUI.api.sample(telemetry(1,10));
courseUI.element('reviewed').checked=true;
courseUI.element('run').onclick();
assert.equal(courseUI.api.command()[12],4);
courseUI.api.sample({type:7,seq:2,ms:20,count:100000,flags:18,v:[-1,-1.57,-.1,-.9,.1,-.1,.2,-.2,.03,-.03]});
assert.doesNotThrow(()=>courseUI.render());
assert.match(courseUI.element('yawPhysics').textContent,/encoder dead reckoning/);
console.log('Hardware course canvas and missing wheel telemetry rendering passed');

// Selectable scope protocol: motor index is v[6], both pulses positive.
const selectable=await dashboard('hardware');
selectable.api.sample({...cfg,flags:512});
selectable.api.sample({type:2,seq:1,ms:10,count:0,flags:2,v:[0,0,0,0,0,0,12,1920,.0485,.01]});
selectable.element('reviewed').checked=true;selectable.render();
for(const [id,side] of [['jogLeft',0],['jogRight',1]]){
 selectable.element(id).onclick();
 const p=selectable.api.command(), d=new DataView(p.buffer,p.byteOffset,p.byteLength);
 assert.equal(p[12],2);assert.ok(Math.abs(d.getFloat32(36,true)-.1)<1e-6);assert.equal(d.getFloat32(44,true),side);
 selectable.element('reset').onclick();assert.equal(selectable.api.command()[12],0);
}
selectable.api.sample({type:7,seq:2,ms:20,count:0,flags:80,v:[0,0,0,0,0,.1,0,0,0,0]});
assert.match(selectable.element('hardwareCourseLive').textContent,/Applied PWM 0.0 \/ 10.0%/);
console.log('Selectable motor command, reset STOP and applied PWM labeling passed');

// Render actual simulation safety states rather than a permanently grey bar.
const safetyUI=await dashboard('simulation');
const safetySample={...structuredClone(s),running:true,stale:false,building:false,status:0,
  config:{...s.config,current_cap:1.375},
  current_diagnostics:{command_A:[.1,.1],predicted_A:[.1,.1],run_peak_A:.1,brake_estimate_A:[0,0]}};
for(const [change,color] of [
  [{},'#16a34a'],[{headroom_warning_active:true},'#eab308'],
  [{stopping:true},'#ea580c'],[{status:5},'#dc2626'],[{running:false},'#94a3b8'],
  [{stale:true},'#94a3b8']
]){
  safetyUI.api.acceptSimulation({...safetySample,...change});safetyUI.render();
  assert.equal(safetyUI.element('motorSafetyBar').style.accentColor,color);
  assert.equal(safetyUI.element('motorSafetyBar').style['--safety-color'],color);
}
safetyUI.api.acceptSimulation({...safetySample,course_phase:'slalom_13',course_stage:13});safetyUI.render();
assert.match(safetyUI.element('courseStatus').textContent,/Cone 2.*right/);
safetyUI.api.acceptSimulation({...safetySample,course_phase:'slalom_22',course_stage:22});safetyUI.render();
assert.match(safetyUI.element('courseStatus').textContent,/complete.*maintaining balance/);
const slalomUI=await dashboard('hardware');
slalomUI.api.sample({...newCfg,flags:3|128|256|8192});slalomUI.api.sample(telemetry(1,10));
slalomUI.element('feedbackMode').value='ideal';slalomUI.element('feedbackMode').onchange();
slalomUI.element('hardwareCourse').checked=true;
slalomUI.element('trajectoryApply').onclick();
slalomUI.element('reviewed').checked=true;
slalomUI.element('run').onclick();
assert.equal(new DataView(slalomUI.api.command().buffer).getFloat32(44,true),4);
slalomUI.api.sample({type:7,seq:2,ms:20,count:0,flags:(17<<16)|1,v:[-Math.PI,-Math.PI,0,0,0,0,0,0,0,0]});
assert.match(slalomUI.element('hardwareCourseLive').textContent,/Cone 3.*left/);
slalomUI.render();
assert.match(slalomUI.element('currentStage').textContent,/Stage 17\/22.*Cone 3.*left/);
console.log('Live safety colors, simulation stage labels and extended firmware stage decoding passed');
slalomUI.element('stop').onclick();
slalomUI.api.sample({...newCfg,flags:3|128|256});slalomUI.api.sample(telemetry(3,30));
slalomUI.element('reviewed').checked=true;slalomUI.element('run').onclick();
assert.equal(slalomUI.api.command()[12],0);
assert.match(slalomUI.element('message').textContent,/Slalom-capable firmware required/);
console.log('Slalom command blocked on older firmware passed');

// The primary stage is above the pendulum, not inside optional setup controls.
assert.ok(dashboardHTML.indexOf('id="currentStage"')<dashboardHTML.indexOf('id="scene"'));
assert.ok(dashboardHTML.indexOf('id="currentStage"')>dashboardHTML.indexOf('id="workspace"'));
for(const [stage,expected] of [[1,/Leg 1/],[2,/Right turn 1/],[5,/approach cone 1/],
  [9,/Cone 1.*left/],[13,/Cone 2.*right/],[17,/Cone 3.*left/],
  [21,/Final balance.*12.5 \/ 30 s/],[22,/complete.*maintaining balance/]]){
  safetyUI.api.acceptSimulation({...safetySample,course_phase:'slalom_'+stage,course_stage:stage,course_hold_s:12.5});
  safetyUI.render();assert.match(safetyUI.element('currentStage').textContent,expected);
}
for(const [change,expected] of [[{running:false},/Paused/],[{stale:true},/telemetry stale/],
  [{status:5},/Traversal stopped/]]){
  safetyUI.api.acceptSimulation({...safetySample,course_phase:'slalom_13',course_stage:13,...change});
  safetyUI.render();assert.match(safetyUI.element('currentStage').textContent,expected);
}
slalomUI.render();assert.match(slalomUI.element('currentStage').textContent,/Idle \/ stopped/);
console.log('Prominent stage banner: placement, hardware telemetry, eight simulation stages and inactive/stale states passed');
safetyUI.api.acceptSimulation({...safetySample,course_phase:'slalom_9',course_stage:9});safetyUI.render();
assert.equal(safetyUI.element('stageNumber').textContent,'09');
assert.match(safetyUI.element('courseStageBanner').className,/stage-change/);
safetyUI.api.acceptSimulation({...safetySample,course_phase:'slalom_13',course_stage:13});safetyUI.render();
assert.equal(safetyUI.element('stageNumber').textContent,'13');
assert.equal(safetyUI.element('stageChangeCue').textContent,'Stage changed');
safetyUI.api.acceptSimulation({...safetySample,course_phase:'slalom_13',course_stage:13,stale:true});safetyUI.render();
assert.equal(safetyUI.element('stageChangeCue').hidden,true);
assert.doesNotMatch(safetyUI.element('courseStageBanner').className,/stage-change/);
assert.match(dashboardHTML,/prefers-reduced-motion:reduce/);
console.log('Stage-change highlight, large stage number and stale-state clearing passed');
