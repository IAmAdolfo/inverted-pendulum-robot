import {encode} from './model.js';
export class SpeedSession {
  constructor(){this.last=null;this.config=null;this.active=false;this.target=20;this.at=-Infinity;this.armed=false;this.started=0;this.message='Connect the STM32.';}
  stop(message='Stopped.'){this.active=false;this.armed=false;this.message=message;}
  setTarget(value){if(!Number.isFinite(value)||value<0||value>60)throw Error('Enter 0–60 RPM.');this.target=value;}
  sample(f,now){
    if(f.type===3){
      this.config=f.flags===128&&f.v.every(Number.isFinite)&&f.v[2]===60&&f.v[4]===.25&&f.v[5]===15?f:null;
      if(!this.config)this.stop('Speed-demo firmware required.');return;
    }
    if(f.type!==2)return;
    if(!f.v.every(Number.isFinite)||f.v[8]<=0){this.stop('Invalid encoder telemetry.');return;}
    if(this.last){
      const ds=(f.seq-this.last.seq)>>>0,dt=(f.ms-this.last.ms)>>>0;
      if(ds===0)return;
      if(ds>=0x80000000){this.config=null;this.stop('Board restarted; wait for speed firmware settings.');}
      else if(this.active&&(dt>50||dt===0||now-this.at>100))this.stop('Telemetry gap — stopped.');
    }
    this.last=f;this.at=now;
    const faults={1:'Communication timeout',2:'Control timing fault',3:'Invalid encoder speed',4:'Invalid command',7:'Wrong firmware mode',8:'Serial fault',9:'Board STOP button latched',17:'Overspeed',18:'Encoder direction reversed',19:'Motor stalled or encoder not moving'};
    const fault=f.flags>>>8;
    if(fault)this.stop(faults[fault]||`Board fault ${fault}`);
    else if(this.active){
      if(f.flags&1)this.armed=true;
      else if(this.armed||now-this.started>250)this.stop('Board stopped — run ended or did not arm.');
    }
  }
  fresh(now){return this.last&&now-this.at<100;}
  start(now,reviewed){
    if(!reviewed)throw Error('Confirm the secured motor, checked encoder direction, and current-limited supply.');
    if(!this.config||!this.fresh(now))throw Error('Wait for fresh speed-demo telemetry.');
    if(this.active||this.last.flags&1||this.last.flags>>>8)throw Error('Stop and clear the board fault first.');
    if(!(this.last.flags&2))throw Error('Firmware output is locked.');
    this.active=true;this.armed=false;this.started=now;this.message='Starting speed control…';
  }
  tick(now){if(this.active&&!this.fresh(now))this.stop('Telemetry stale — stopped.');}
  packet(now){this.tick(now);return this.last?encode({type:1,seq:this.last.seq,ms:this.last.ms,flags:this.active?6:0,v:[0,0,12,this.target,0,0]}):null;}
  rpm(){return this.last?this.last.v[1]*60/(2*Math.PI*this.last.v[8]):0;}
}
