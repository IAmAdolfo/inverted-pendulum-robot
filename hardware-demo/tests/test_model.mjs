import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {crc,encode,decode,Parser,Pendulum} from '../web/model.js';
assert.equal(crc(new TextEncoder().encode('123456789'),9),0x29b1);
const packet=encode({type:2,seq:0xffffffff,ms:50,count:123,v:[.2,.1,4,3,.2]});
const parser=new Parser();assert.equal(parser.feed(packet.slice(0,20)).length,0);
assert.equal(parser.feed(packet.slice(20))[0].count,123);
const bad=packet.slice();bad[28]^=1;assert.equal(decode(bad),null);
const resync=new Parser();assert.equal(resync.feed(new Uint8Array([...bad,...packet])).length,1);
assert.equal(decode(packet).seq,0xffffffff);
const golden=decode(new Uint8Array(readFileSync(new URL('../build/golden.bin',import.meta.url))));
assert.equal(golden.type,3);assert.equal(golden.v[0],-50);assert.equal(golden.v[4],1);assert.equal(golden.v[6],0);assert.equal(golden.v[8],1.375);
// No base acceleration + positive lean must fall away from upright.
const p=new Pendulum();p.reset(1);for(let i=0;i<20;i++)p.step(0,.01,0);assert(p.theta>Math.PI/180);
// Rightward base acceleration pushes the virtual pendulum left.
const q=new Pendulum();q.reset(0);q.step(0,.01);q.step(.1,.01);assert(q.theta<0);
const r=new Pendulum();r.reset(0);r.step(0,.01,2);assert(r.theta>0);
assert.throws(()=>r.step(0,.2));assert.throws(()=>r.step(NaN,.01));
console.log('JS/C packet compatibility, resynchronization, pendulum forcing and gap tests passed');
