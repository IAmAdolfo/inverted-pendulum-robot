import assert from 'node:assert/strict';
import {courseLabel,protectionStatus} from '../web/course_status.js';
const active={active:true,available:true,ratio:.2};
for(const [input,state,color] of [
  [{},'idle','#94a3b8'],[active,'normal','#16a34a'],
  [{...active,ratio:.8},'warning','#eab308'],
  [{...active,ratio:1},'limit','#dc2626'],
  [{...active,assist:true},'assist','#eab308'],
  [{...active,warning:true},'warning','#eab308'],
  [{...active,slowing:true},'slowing','#ea580c'],
  [{...active,fault:true,slowing:true},'fault','#dc2626'],
  [{...active,available:false},'unknown','#94a3b8'],
  [{...active,ratio:NaN},'unknown','#94a3b8']
]){
  const got=protectionStatus(input);assert.equal(got.state,state);assert.equal(got.color,color);
  assert.ok(got.value>=0&&got.value<=1);
}
assert.match(courseLabel(5),/2.1 m/);
assert.match(courseLabel(9),/Cone 1.*left/);
assert.match(courseLabel(13),/Cone 2.*right/);
assert.match(courseLabel(17),/Cone 3.*left/);
assert.match(courseLabel(21),/30 continuous seconds/);
assert.match(courseLabel(22),/complete.*maintaining balance/);
assert.equal(courseLabel(999),'Unknown course stage');
console.log('10 safety-state/color cases and 7 course-label cases passed');

const {createStageCue}=await import('../web/course_status.js');
const cue=createStageCue();
assert.deepEqual(cue(null,0),{highlight:false,message:''});
assert.deepEqual(cue('stage1',100),{highlight:true,message:'Stage started'});
assert.equal(cue('stage1',3599).highlight,true);
assert.equal(cue('stage1',3600).highlight,false);
assert.deepEqual(cue('stage2',4000),{highlight:true,message:'Stage changed'});
assert.equal(cue('stage2',7500).highlight,false); // repeated renders never extend it
assert.equal(cue(null,7600).highlight,false); // stopped/stale clears immediately
assert.equal(cue('stage2',8000).message,'Stage started'); // resume is not a stage advance
console.log('Stage transition cue timing, no retrigger and reset cases passed');
