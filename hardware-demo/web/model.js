/* Pure model/protocol module shared by the browser and Node tests.
   There is deliberately NO LQR calculation or virtual rover-position plant. */
export function crc(bytes,n=62) {
  let c=65535;
  for(let j=0;j<n;j++){c^=bytes[j]<<8;for(let i=0;i<8;i++)c=((c<<1)^((c&32768)?0x1021:0))&65535;}
  return c;
}
export function encode(f) {
  const b=new Uint8Array(64),d=new DataView(b.buffer);
  b.set([82,86,1,f.type]);
  ['seq','ms','flags','count'].forEach((k,i)=>d.setUint32(4+4*i,f[k]||0,true));
  for(let i=0;i<10;i++)d.setFloat32(20+4*i,f.v?.[i]||0,true);
  d.setUint16(62,crc(b),true);return b;
}
export function decode(b) {
  const d=new DataView(b.buffer,b.byteOffset,b.byteLength);
  if(b.length!==64||b[0]!==82||b[1]!==86||b[2]!==1||b[60]||b[61]||d.getUint16(62,true)!==crc(b))return null;
  const f={type:b[3],v:[]};
  ['seq','ms','flags','count'].forEach((k,i)=>f[k]=d.getUint32(4+4*i,true));
  for(let i=0;i<10;i++)f.v.push(d.getFloat32(20+4*i,true));
  return f;
}
export class Parser {
  constructor(){this.bytes=[];this.errors=0;}
  feed(chunk){
    this.bytes.push(...chunk);const frames=[];
    while(this.bytes.length>=64){
      const f=decode(new Uint8Array(this.bytes.slice(0,64)));
      if(f){frames.push(f);this.bytes.splice(0,64);}else{this.bytes.shift();this.errors++;}
    }
    return frames;
  }
}
export class Pendulum {
  constructor(){this.reset(1);}
  reset(degrees){this.theta=degrees*Math.PI/180;this.omega=0;this.accel=0;this.previousV=null;this.time=0;}
  step(velocity,dt,force=0){
    if(!Number.isFinite(velocity)||!Number.isFinite(dt)||dt<=0||dt>.05||!Number.isFinite(force))throw Error('Invalid or delayed encoder sample');
    const raw=this.previousV===null?0:(velocity-this.previousV)/dt;this.previousV=velocity;
    // Extra 20 ms acceleration filtering trades noise for delay. This delay is
    // part of the bench loop and must be considered during controller tuning.
    this.accel+=dt/(.02+dt)*(raw-this.accel);
    const n=Math.ceil(dt/.001),h=dt/n,m=2,L=.875,J=5/3,g=9.81;
    const rhs=([a,w])=>[w,(m*g*L*Math.sin(a)-m*L*this.accel*Math.cos(a)+force*L*Math.cos(a))/J];
    const add=(x,k,f)=>x.map((v,i)=>v+f*k[i]);
    for(let i=0;i<n;i++){
      const x=[this.theta,this.omega],a=rhs(x),b=rhs(add(x,a,h/2)),c=rhs(add(x,b,h/2)),d=rhs(add(x,c,h));
      [this.theta,this.omega]=x.map((v,j)=>v+h*(a[j]+2*b[j]+2*c[j]+d[j])/6);
    }
    this.time+=dt;
    if(!Number.isFinite(this.theta)||!Number.isFinite(this.omega))throw Error('Invalid pendulum state');
  }
}
