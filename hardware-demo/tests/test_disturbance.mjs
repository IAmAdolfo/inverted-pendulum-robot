// Focused input tests, independent of rendering and serial telemetry.
// Run with: node hardware-demo/tests/test_disturbance.mjs
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {readFileSync} from 'node:fs';
const base=new URL('../web/',import.meta.url);
const source=readFileSync(new URL('app.js',base),'utf8');
const html=readFileSync(new URL('index.html',base),'utf8');
assert.match(html,/id="force"[^>]*min="-100"[^>]*max="100"/);
// Execute the production input validator, disturbance handler, and DOM bounds.
const validator=source.match(/^function finiteInput[^\n]+/m)[0];
const handler=source.match(/^function disturb\(continuous\)\{[\s\S]*?^\}/m)[0];
const bounds=source.match(/^\$\('force'\)\.(?:min|max)=[^\n]+/gm).join('\n');
for(const simulation of [true,false]) {
  const elements={force:{valueAsNumber:0},duration:{valueAsNumber:.5}};
  const requests=[];
  const context=vm.createContext({simulation,$:id=>elements[id],
    simAction:action=>requests.push(action),controllerActive:()=>true,
    pendulum:{time:2},force:0,forceUntil:0,say:()=>{}});
  vm.runInContext(validator+'\n'+handler+'\n'+bounds,context);
  const limit=simulation?100:20;
  assert.equal(elements.force.min,String(-limit));
  assert.equal(elements.force.max,String(limit));
  for(const continuous of [false,true]) {
    context.continuous=continuous;
    for(const force of [-limit,0,limit,...(simulation?[-20.25,20.25]:[])]) {
      elements.force.valueAsNumber=force;
      vm.runInContext('disturb(continuous)',context);
      if(simulation) {
        assert.equal(requests.at(-1).force,force);
        assert.equal(requests.at(-1).continuous,continuous);
        assert.equal(requests.at(-1).duration,.5);
      } else {
        assert.equal(context.force,force);
        assert.equal(context.forceUntil,continuous?Infinity:2.5);
      }
    }
    for(const force of [-limit-.01,limit+.01,NaN,Infinity,-Infinity]) {
      elements.force.valueAsNumber=force;
      const before=requests.length;
      assert.throws(()=>vm.runInContext('disturb(continuous)',context),/force: enter a value/);
      assert.equal(requests.length,before);
    }
  }
  if(!simulation)assert.equal(requests.length,0);
}
console.log('Simulation +/-100 N and hardware +/-20 N bounds, timed/wind inputs and invalid forces passed');
