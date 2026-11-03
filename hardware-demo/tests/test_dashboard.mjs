// Run with: node --experimental-vm-modules hardware-demo/tests/test_dashboard.mjs
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {readFileSync} from 'node:fs';
const base=new URL('../web/',import.meta.url);
const s={t:0,x:[0,0,.01,0],counts:0,command:[1,1,.2,.2,.02,.02,.1,.1,0],currents:[.1,.1],force:1,acceleration:0,push:0,battery:11.1,K:[1,2,3,4],config:{dt:.01,radius:.0485,cpr:1920,duty_cap:.25},build:'test',rate:1,running:false,message:'Ready'};
async function dashboard(mode){
  const elements=new Map(),timers=[],requests=[],events={};let serialRequests=0;
  const element=id=>{
    if(elements.has(id))return elements.get(id);
    const e={id,valueAsNumber:1,value:'',checked:false,style:{},clientWidth:500,clientHeight:320,textContent:'',previousElementSibling:{},append(...children){children.forEach((c,i)=>{if(c.id){elements.set(c.id,c);c.previousElementSibling=children[i-1];}});},setAttribute(){},replaceChildren(){},getContext(){return new Proxy({},{get:()=>()=>{}});}};
    elements.set(id,e);return e;
  };
  element('battery').valueAsNumber=11.1;
  const context=vm.createContext({URLSearchParams,performance,console,Uint8Array,DataView,Math,Number,Error,Promise,
    location:{search:'?mode='+mode},navigator:{serial:{requestPort(){serialRequests++;throw Error('No board');}}},
    document:{getElementById:element,createElement:()=>element('temp'+Math.random()),createElementNS:()=>element('svg'+Math.random()),querySelector:()=>({content:'token'}),addEventListener:(k,v)=>events[k]=v},window:{addEventListener(){}},
    setInterval:fn=>timers.push(fn),setTimeout,devicePixelRatio:1,getComputedStyle:()=>({color:'#000'}),
    fetch:async(url,options)=>{requests.push({url,options});const action=options?.body?JSON.parse(options.body).action:null;if(action==='run')s.running=true;if(action==='pause')s.running=false;return {ok:true,json:async()=>structuredClone(s)};}});
  const modules=new Map();
  async function load(name){
    if(modules.has(name))return modules.get(name);
    const m=new vm.SourceTextModule(readFileSync(new URL(name,base),'utf8')+(name==='app.js'?'\nexport {sample,command,render};':''),{context});modules.set(name,m);
    await m.link(spec=>load(spec.replace('./','')));return m;
  }
  await (await load('app.js')).evaluate();
  await new Promise(r=>setTimeout(r,20));
  const render=timers.at(-1);render();
  return {element,requests,context,render,api:modules.get('app.js').namespace,serial:()=>serialRequests};
}
const sim=await dashboard('simulation');
assert.equal(sim.serial(),0);assert.equal(sim.element('run').disabled,false);
assert.equal(sim.element('physicalPWM').textContent,'None (simulation)');
assert.equal(sim.element('requestedPWM').textContent,'2.00 / 2.00');
assert.equal(sim.element('commissioning').hidden,true);
sim.element('run').onclick();await new Promise(r=>setTimeout(r,20));sim.render();
assert.equal(sim.element('run').disabled,true);assert(sim.requests.some(r=>r.options?.body?.includes('run')));
sim.element('stop').onclick();await new Promise(r=>setTimeout(r,20));
assert.equal(s.running,false);
const hw=await dashboard('hardware');
assert.equal(hw.requests.length,0);assert.equal(hw.element('run').disabled,true);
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
assert.equal(pulse.element('jogRight').textContent,'+10% pulse · 200 ms');
for(const [id,expected] of [['jogRight',.1],['jogLeft',-.1]]) {
  pulse.element(id).onclick();
  const packet=pulse.api.command();
  assert.equal(packet[12],2);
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
assert.equal(modes.element('measuredPosition').textContent,'0.000');
assert.equal(modes.element('torque').textContent,'0.100');
assert.equal(modes.element('feedbackMode').disabled,true);
modes.element('feedbackMode').value='encoder';modes.element('feedbackMode').onchange();
assert.equal(modes.api.command()[12],3); // no hot swap
modes.api.sample(telemetry(3,30,3)); // missing paired model state => STOP
assert.equal(modes.api.command()[12],0);
assert.match(modes.element('message').textContent,/packet missing/);
console.log('Feedback selector, ideal/measured separation, board capability and missing-state STOP passed');
