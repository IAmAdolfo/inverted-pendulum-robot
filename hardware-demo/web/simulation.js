// Presentation adapter only. LQR, motor allocation and integration stay in C/Python.
export function simulationFrame(s) {
  const c=s.config,q=s.command;
  return {type:2,seq:Math.round(s.t/c.dt),ms:s.t*1000,count:s.counts,
    flags:q[8]?4:0,v:[s.x[0],s.x[1],q[0],q[1],q[4],s.currents[0],s.battery,c.cpr,c.radius,c.dt]};
}
export async function simulationRequest(action) {
  const options=action?{method:'POST',headers:{'Content-Type':'application/json',
    'X-Sim-Token':document.querySelector('meta[name="sim-token"]').content},body:JSON.stringify(action)}:{};
  const response=await fetch(action?'/action':'/state',options);
  const data=await response.json();
  if(!response.ok)throw Error(data.error||'Simulation unavailable');
  return data;
}
