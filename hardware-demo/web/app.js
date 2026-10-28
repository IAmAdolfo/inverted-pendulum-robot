import {Parser,encode,Pendulum} from './model.js';
const $=id=>document.getElementById(id),rad=180/Math.PI;
const faults={1:'PC state timed out',2:'STM32 control timing missed',3:'Encoder speed/count invalid',4:'Invalid virtual state',7:'Firmware is monitor-only',8:'UART error',9:'Board STOP latched; reset board',11:'Invalid C configuration',12:'Invalid C input',13:'C timing check',14:'Tilt limit',15:'No feasible modeled force'};
const metrics=[['position','Encoder travel','m'],['speed','Encoder speed','m/s'],['rpm','Wheel speed','RPM'],['count','Raw TIM2 counter','counts'],['theta','Virtual lean','°'],['omega','Virtual lean rate','°/s'],['duty','Applied PWM','%'],['forceValue','Requested / limited force','N'],['current','Estimated motor current','A'],['accel','Filtered base acceleration','m/s²'],['disturbance','Virtual disturbance','N'],['rate','Telemetry rate','Hz'],['voltage','Commanded motor voltage','V']];
for(const [id,label,unit] of metrics){const box=document.createElement('div');box.className='metric';const l=document.createElement('label');l.textContent=label;const strong=document.createElement('strong');strong.id=id;strong.textContent='—';const span=document.createElement('span');span.textContent=' '+unit;box.append(l,strong,span);$('metrics').append(box);}
let port=null,reader=null,writer=null,reading=null,parser=new Parser(),last=null,config=null,lastAt=0;
let mode=0,jog=0,origin=0,battery=11.1,pendulum=new Pendulum(),force=0,forceUntil=0;
let history=[],elapsed=0,pending=null,writing=false,connecting=false,disconnecting=false,runAt=0,boardArmed=false;
let rateN=0,rateAt=performance.now(),rate=0;
const say=text=>$('message').textContent=text;
function finiteInput(id,min,max){const v=$(id).valueAsNumber;if(!Number.isFinite(v)||v<min||v>max)throw Error(`${id}: enter a value from ${min} to ${max}`);return v;}
function command(){return last?encode({type:1,seq:last.seq,ms:last.ms,flags:mode,v:[pendulum.theta,pendulum.omega,battery,origin,jog]}):null;}
// At most one write in flight plus one newest packet. Never queue old states.
async function send(){
  pending=command();if(writing||!writer||!pending)return;
  writing=true;
  try{while(pending&&writer){const packet=pending;pending=null;await writer.write(packet);}}
  catch(e){mode=0;pending=null;say('Serial write failed: '+e.message);}
  finally{writing=false;}
}
function stop(message='Stopped. Encoder monitoring continues.'){
  mode=0;force=0;forceUntil=0;jog=0;boardArmed=false;say(message);void send();
}
function reset(){
  const lean=finiteInput('initial',-14,14);battery=finiteInput('battery',10,12.7);
  if(config&&Math.abs(lean/rad)>=config.v[6])throw Error('Initial lean exceeds the compiled tilt limit');
  stop();origin=last?last.v[0]:0;pendulum.reset(lean);history=[];elapsed=0;
  say('Reset. Travel origin is the current encoder position.');
}
function ready(){
  if(!last||performance.now()-lastAt>100||!config)throw Error('Wait for fresh encoder samples and board settings');
  if(!(last.flags&2))throw Error('Monitor-only firmware. Follow README before enabling the motor setting.');
  if(!$('reviewed').checked)throw Error('Complete the motor commissioning checks first');
  if(mode||last.flags&1)throw Error('Stop the motor first');
  if(last.flags>>>8)throw Error('Clear the board fault before starting');
}
function start(next,jogDuty=0){
  ready();reset();mode=next;jog=jogDuty;runAt=performance.now();boardArmed=false;
  say(next===1?'Starting controller on STM32…':'Starting bounded direction-check pulse…');void send();
}
function sample(f){
  if(f.type===3){
    if(!f.v.every(Number.isFinite)||f.v[6]<=0)return;
    config=f;$('config').textContent=`K = [${f.v.slice(0,4).map(v=>v.toFixed(3)).join(', ')}] · ${(1/f.v[7]).toFixed(0)} Hz · ${(100*f.v[4]).toFixed(0)}% PWM cap · ${f.v[5].toFixed(1)} N modeled force cap · ${f.v[8].toFixed(3)} A/motor model cap · ${f.v[9]} modeled motors / 1 physical demo motor`;return;
  }
  if(f.type!==2)return;
  if(!f.v.every(Number.isFinite)||f.v[7]<=0||f.v[8]<=0){stop('Invalid telemetry');return;}
  const now=performance.now();let dt=0;
  if(last){
    const ds=(f.seq-last.seq)>>>0;
    if(ds===0)return;
    if(ds>=0x80000000){stop('Board restarted or out-of-order telemetry. Reset the virtual pendulum.');config=null;last=null;}
    else dt=((f.ms-last.ms)>>>0)/1000;
  }
  if(mode&&last&&(now-lastAt>100||dt<=0||dt>.05))stop('Telemetry gap. Motor stopped; reset before continuing.');
  last=f;lastAt=now;rateN++;
  if(now-rateAt>=1000){rate=rateN*1000/(now-rateAt);rateN=0;rateAt=now;}
  const fault=f.flags>>>8;
  if(fault){stop('Board fault: '+(faults[fault]||fault));}
  if(f.flags&1)boardArmed=true;
  else if(mode&&boardArmed)stop(mode===2?'Direction-check pulse complete.':'STM32 disarmed.');
  else if(mode&&now-runAt>200)stop('STM32 did not acknowledge motor enable.');
  if(mode===1&&dt>0){
    const activeForce=pendulum.time<forceUntil?force:0;
    try{
      pendulum.step(f.v[1],dt,activeForce);
      if(Math.abs(pendulum.theta)>=config.v[6])stop('Virtual tilt limit reached. Reset before another run.');
    }catch(e){stop(e.message);}
  }
  if(dt>0&&dt<=.05)elapsed+=dt;
  const activeForce=mode===1&&pendulum.time<forceUntil?force:0;
  history.push([elapsed,f.ms,f.count,f.v[0]-origin,f.v[1],pendulum.theta*rad,pendulum.omega*rad,f.v[4]*100,f.v[2],f.v[3],f.v[5],activeForce,fault]);
  if(history.length>6000)history.shift();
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
  if(connecting||port)return;connecting=true;
  try{
    if(!navigator.serial)throw Error('Use desktop Chrome or Edge; this browser does not expose Web Serial');
    port=await navigator.serial.requestPort();await port.open({baudRate:230400,bufferSize:4096});
    parser=new Parser();last=null;config=null;mode=0;history=[];lastAt=0;rate=0;rateN=0;rateAt=performance.now();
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
  }finally{last=null;config=null;pending=null;disconnecting=false;}
}
function guarded(fn){return ()=>{try{const r=fn();if(r?.catch)r.catch(e=>say(e.message));}catch(e){say(e.message);}};}
$('connect').onclick=guarded(connect);$('disconnect').onclick=guarded(disconnect);
$('run').onclick=guarded(()=>start(1));$('stop').onclick=()=>stop();$('reset').onclick=guarded(reset);
$('jogLeft').onclick=guarded(()=>start(2,-.03));$('jogRight').onclick=guarded(()=>start(2,.03));
$('reviewed').onchange=()=>{if(!$('reviewed').checked)stop('Motor enable unchecked.');};
function disturb(continuous){
  if(mode!==1)throw Error('Start the STM32 controller before applying a virtual force');
  force=finiteInput('force',-20,20);forceUntil=continuous?Infinity:pendulum.time+finiteInput('duration',.01,10);
  say(continuous?'Continuous virtual wind active.':'Timed virtual force applied.');
}
$('push').onclick=guarded(()=>disturb(false));$('wind').onclick=guarded(()=>disturb(true));$('clear').onclick=()=>{force=0;forceUntil=0;say('Virtual force cleared.');};
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop('Tab hidden: motor stopped.');});
window.addEventListener('pagehide',()=>stop());
$('export').onclick=()=>{
  const header='time_s,board_ms,raw_count,encoder_travel_m,encoder_speed_m_s,virtual_lean_deg,virtual_rate_deg_s,applied_pwm_percent,requested_force_N,limited_force_N,estimated_current_A,virtual_force_N,fault';
  const blob=new Blob([header+'\n'+history.map(row=>row.join(',')).join('\n')],{type:'text/csv'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='encoder-demo.csv';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
const ns='http://www.w3.org/2000/svg';
function node(tag,attrs,text){const n=document.createElementNS(ns,tag);for(const [k,v] of Object.entries(attrs))n.setAttribute(k,v);if(text)n.textContent=text;$('scene').append(n);return n;}
function draw(){
  const svg=$('scene'),w=svg.clientWidth,h=svg.clientHeight,scale=Math.min(210,w*.38),ground=h-42,py=ground-20;
  const p=last?last.v[0]-origin:0,theta=pendulum.theta,camera=Math.abs(p)>.6?p-Math.sign(p)*.6:0,cx=w/2-camera*scale,x=cx+p*scale;
  svg.setAttribute('viewBox',`0 0 ${w} ${h}`);svg.replaceChildren();
  const line=(x1,y1,x2,y2,extra={})=>node('line',{x1,y1,x2,y2,stroke:'var(--line)','stroke-width':1,...extra});
  line(0,ground,w,ground);
  for(let i=Math.ceil(-cx/scale*2)/2;cx+i*scale<w;i+=.5){const q=cx+i*scale;if(q<20||q>w-20)continue;line(q,ground,q,ground+5);node('text',{x:q,y:ground+23,'text-anchor':'middle',class:'view-label'},i.toFixed(1)+' m');}
  line(x,py,x,py-scale,{'stroke-dasharray':'4 5'});
  node('rect',{x:x-35,y:py-5,width:70,height:16,rx:4,fill:'var(--bg)',stroke:'var(--fg)'});
  const radius=last?last.v[8]:.0485,r=Math.max(5,radius*scale);
  for(const offset of [-24,24]){const wx=x+offset,wy=ground-r;node('circle',{cx:wx,cy:wy,r,fill:'var(--bg)',stroke:'var(--fg)'});for(let i=0;i<3;i++){const a=p/radius+i*Math.PI/3;line(wx-r*Math.sin(a),wy-r*Math.cos(a),wx+r*Math.sin(a),wy+r*Math.cos(a),{stroke:'var(--fg)'});}}
  const tx=x+Math.sin(theta)*scale,ty=py-Math.cos(theta)*scale;
  line(x,py,tx,ty,{stroke:'var(--accent)','stroke-width':5,'stroke-linecap':'round'});node('circle',{cx:tx,cy:ty,r:8,fill:'var(--accent)'});
  const f=mode===1&&pendulum.time<forceUntil?force:0;
  if(f){const dx=Math.sign(f)*Math.min(65,15+Math.abs(f)*6);line(tx-dx,ty,tx,ty,{stroke:'var(--danger)','stroke-width':2});node('text',{x:tx-dx,y:ty-12,class:'view-label'},f.toFixed(1)+' N');}
  node('text',{x:10,y:20,class:'view-label'},last?'Travel follows encoder · pendulum is virtual':'Waiting for real encoder — no simulated movement');
}
function plot(id,col,title){
  const c=$(id),w=c.clientWidth,h=150,dpr=devicePixelRatio||1;c.width=w*dpr;c.height=h*dpr;const g=c.getContext('2d');g.scale(dpr,dpr);
  const color=v=>{c.style.color=v;return getComputedStyle(c).color;};
  const rows=history.filter(r=>r[0]>=elapsed-15),vals=rows.map(r=>r[col]),lo=Math.min(0,...vals),hi=Math.max(0,...vals),pad=Math.max((hi-lo)*.15,col===5?.1:.005);
  const X=t=>55+(t-Math.max(0,elapsed-15))/Math.min(15,Math.max(1,elapsed))*(w-70),Y=v=>120-(v-lo+pad)/(hi-lo+2*pad)*90;
  g.font='12px system-ui';g.fillStyle=color('var(--muted)');g.fillText(title,55,14);g.strokeStyle=color('var(--line)');
  for(let i=0;i<3;i++){const v=lo-pad+(hi-lo+2*pad)*i/2,y=Y(v);g.beginPath();g.moveTo(55,y);g.lineTo(w-15,y);g.stroke();g.textAlign='right';g.fillText(v.toFixed(col===5?1:3),48,y+4);}
  g.textAlign='left';g.fillText(Math.max(0,elapsed-15).toFixed(1)+' s',55,144);g.textAlign='right';g.fillText(elapsed.toFixed(1)+' s',w-15,144);
  g.strokeStyle=color('var(--accent)');g.lineWidth=2;g.beginPath();rows.forEach((r,i)=>i?g.lineTo(X(r[0]),Y(r[col])):g.moveTo(X(r[0]),Y(r[col])));g.stroke();
}
function render(){
  const age=performance.now()-lastAt,fresh=last&&age<100;
  if(mode&&!fresh)stop('Encoder telemetry stale: motor stopped.');
  $('status').textContent=!port?'Not connected':!last?'Waiting for firmware':!fresh?'Telemetry stale':mode===1?'Controller running':mode===2?'Motor pulse':last.flags&2?'Motor stopped':'Encoder monitor · output locked';
  $('age').textContent=last?`Sample age ${Math.round(age)} ms · ${parser.errors} discarded bytes`:'No encoder samples';
  $('connect').disabled=!!port||connecting;$('disconnect').disabled=!port;
  const canRun=!!fresh&&!!config&&!!(last.flags&2)&&$('reviewed').checked&&!mode&&!(last.flags&1)&&!(last.flags>>>8);
  for(const id of ['run','jogLeft','jogRight'])$(id).disabled=!canRun;
  $('push').disabled=$('wind').disabled=mode!==1;
  if(last){const v=last.v;
    const values={position:(v[0]-origin).toFixed(3),speed:v[1].toFixed(3),rpm:(v[1]/(2*Math.PI*v[8])*60).toFixed(1),count:last.count,theta:(pendulum.theta*rad).toFixed(2),omega:(pendulum.omega*rad).toFixed(2),duty:(v[4]*100).toFixed(1),forceValue:`${v[2].toFixed(2)} / ${v[3].toFixed(2)}${last.flags&4?' *':''}`,current:v[5].toFixed(3),accel:pendulum.accel.toFixed(2),disturbance:(mode===1&&pendulum.time<forceUntil?force:0).toFixed(2),rate:rate.toFixed(0)};
    values.voltage=(v[4]*v[6]).toFixed(2);
    for(const [id,value] of Object.entries(values))$(id).textContent=value;
  }
  draw();plot('angle',5,'Virtual lean (°)');plot('travel',3,'Encoder travel (m)');
}
setInterval(render,40);render();
