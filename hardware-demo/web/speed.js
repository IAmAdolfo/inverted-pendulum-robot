import {Parser} from './model.js';
import {SpeedSession} from './speed_session.js';
const $=id=>document.getElementById(id),session=new SpeedSession();
let port=null,reader=null,writer=null,reading=null,closing=false,connecting=false,pending=null,writing=false;
let rows=[],startMs=null,parser=new Parser();
const now=()=>performance.now();
async function send(){
  pending=session.packet(now());if(writing||!writer||!pending)return;
  writing=true;try{while(pending&&writer){const p=pending;pending=null;await writer.write(p);}}
  catch(e){session.stop('Serial write failed: '+e.message);}finally{writing=false;}
}
function stop(message){session.stop(message);void send();}
async function disconnect(){
 if(closing)return;closing=true;stop('Disconnected.');
 try{if(reader){await reader.cancel();if(reading)await reading;}if(writer){try{await writer.abort();}catch{}writer.releaseLock();writer=null;}if(port)await port.close();}
 catch(e){session.message=e.message;}finally{port=null;session.last=null;session.config=null;pending=null;closing=false;}
}
async function readLoop(){
 try{while(reader){const {value,done}=await reader.read();if(done)break;
  const frames=parser.feed(value);
  for(const f of frames){session.sample(f,now());if(f.type===2&&session.last===f){
   if(startMs===null)startMs=f.ms;
   rows.push([((f.ms-startMs)>>>0)/1000,session.active?session.target:0,session.rpm(),f.v[4]*100,f.count,f.flags>>>8]);if(rows.length>6000)rows.shift();
  }}
  if(frames.some(f=>f.type===2))void send();
 }}catch(e){session.message='Serial input ended: '+e.message;}
 finally{if(reader){reader.releaseLock();reader=null;}session.stop('Serial connection ended.');if(!closing)void disconnect();}
}
$('connect').onclick=async()=>{
 if(port||connecting)return;connecting=true;
 try{if(!navigator.serial)throw Error('Use desktop Chrome or Edge.');port=await navigator.serial.requestPort();await port.open({baudRate:230400,bufferSize:4096});
  session.stop('Connected — waiting for speed-demo settings.');session.last=null;session.config=null;rows=[];startMs=null;parser=new Parser();
  writer=port.writable.getWriter();reader=port.readable.getReader();reading=readLoop();
 }catch(e){session.message=e.message;if(port){try{await port.close();}catch{}port=null;}}finally{connecting=false;}
};
$('disconnect').onclick=()=>void disconnect();
$('stop').onclick=()=>stop('Stopped.');
$('apply').onclick=()=>{try{session.setTarget($('target').valueAsNumber);session.message='Target set to '+session.target+' RPM.';void send();}catch(e){stop(e.message);}};
$('run').onclick=()=>{try{session.setTarget($('target').valueAsNumber);session.start(now(),$('reviewed').checked);rows=[];startMs=session.last.ms;void send();}catch(e){session.message=e.message;}};
$('reviewed').onchange=()=>{if(!$('reviewed').checked)stop('Setup confirmation removed — stopped.');};
window.addEventListener('pagehide',()=>stop('Page closed.'));
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop('Page hidden — stopped.');});
$('export').onclick=()=>{const blob=new Blob(['time_s,target_rpm,measured_rpm,applied_pwm_percent,raw_count,fault\n'+rows.map(r=>r.join(',')).join('\n')],{type:'text/csv'});const a=document.createElement('a'),url=URL.createObjectURL(blob);a.href=url;a.download='single-motor-speed.csv';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
function render(){
 const active=session.active;session.tick(now());if(active&&!session.active)void send();
 const fresh=!!session.fresh(now());
 $('connect').disabled=!!port||connecting||closing;$('disconnect').disabled=!port||closing;
 $('run').disabled=!fresh||!session.config||session.active||!$('reviewed').checked||!!(session.last.flags&1)||!!(session.last.flags>>>8);
 $('connection').textContent=!port?'Not connected':!session.config?'Waiting for speed firmware':!fresh?'Telemetry stale':session.active?'Speed control active':'Connected · stopped';
 $('message').textContent=session.message;$('targetValue').textContent=session.target+' RPM';
 $('measured').textContent=fresh?session.rpm().toFixed(1)+' RPM':'—';$('pwm').textContent=fresh?(session.last.v[4]*100).toFixed(1)+'%':'—';
 $('counter').textContent='Raw encoder: '+(fresh?session.last.count:'—');
 const canvas=$('chart'),w=canvas.clientWidth,h=230;canvas.width=w*devicePixelRatio;canvas.height=h*devicePixelRatio;
 const g=canvas.getContext('2d');g.scale(devicePixelRatio,devicePixelRatio);g.clearRect(0,0,w,h);
 const end=rows.at(-1)?.[0]||0,begin=Math.max(0,end-15),data=rows.filter(r=>r[0]>=begin);
 const x=t=>45+(t-begin)/Math.max(15,end-begin)*(w-60),y=v=>200-v/100*170;
 g.font='12px system-ui';g.fillStyle='#53655d';for(const rpm of [0,25,50,75,100]){g.fillText(String(rpm),8,y(rpm)+4);g.strokeStyle='#e2e9e4';g.beginPath();g.moveTo(40,y(rpm));g.lineTo(w-12,y(rpm));g.stroke();}
 for(const [column,color] of [[1,'#87938c'],[2,'#087d70']]){g.strokeStyle=color;g.lineWidth=2;g.beginPath();data.forEach((r,i)=>i?g.lineTo(x(r[0]),y(r[column])):g.moveTo(x(r[0]),y(r[column])));g.stroke();}
}
setInterval(render,40);render();
