"""Local live simulator. Physics advances on its own clock, not browser frames.
Windows/Python scheduling is soft real time, not an STM32 deadline guarantee.
Only localhost is bound; no board, serial port, or motor output is accessed.
"""
import argparse
from collections import deque
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
import json
import math
import secrets
import threading
import time
import webbrowser
from native import HERE, SOURCES, fingerprint, build
from plant import advance, motor, rhs
from urllib.parse import urlsplit

# This object connects the COMPILED C controller to the Python physical
# model: controller.step() chooses wheel voltages; plant.advance()
# calculates the next simulated rover state. Browser graphics only view
# telemetry and do not define the physics integration time step.
class Simulation:
    def __init__(self,controller):
        self.lock=threading.RLock();self.stop=threading.Event()
        self.controller=controller;self.running=False;self.stale=False;self.building=False
        self.message='Ready. Press Run.';self.initial=1.0;self.battery=11.1
        self.viewer=time.monotonic();self.reset()
    def reset(self):
        self.running=False;self.x=[0,0,math.radians(self.initial),0];self.t=0
        self.command=[0.0]*9;self.status=0;self.fell=False
        self.push=0;self.push_until=0;self.peak_current=0
        self.trace=deque(maxlen=600);self.trace.append([0,0,self.initial])
        self.trace_next=0.05;self.wall_start=None;self.sim_start=0;self.rate=1.0
        self.message='Ready. Press Run.'
    def tick(self):
        c=self.controller.config
        self.status,self.command=self.controller.step(self.x,self.battery)
        if self.status:
            self.running=False;self.message='C controller stopped: '+['OK','bad configuration','bad state or battery','timing','excess tilt','no feasible force'][min(self.status,5)];return
        push=self.push if self.t<self.push_until else 0
        self.x,self.fell,dt,peak=advance(self.x,self.command[2:4],c,push)
        self.t+=dt;self.peak_current=max(self.peak_current,peak)
        if self.t>=self.trace_next or self.fell:
            self.trace.append([self.t,self.x[0],math.degrees(self.x[2])]);self.trace_next=self.t+0.05
        if self.fell:self.running=False;self.message='Tilt limit reached. Reset before running again.'
    def worker(self):
        deadline=time.perf_counter();watch=0
        while not self.stop.is_set():
            now=time.perf_counter()
            if now-watch>0.5:
                try: changed=fingerprint()!=self.controller.stamp
                except OSError:changed=True
                with self.lock:
                    if changed:
                        self.stale=True;self.running=False
                        self.message='C source changed. Press Rebuild C controller.'
                watch=now
            with self.lock:
                if self.running and time.monotonic()-self.viewer>3:
                    self.running=False;self.message='Viewer disconnected. Paused.'
                active=self.running and not self.building
                if active:
                    try:self.tick()
                    except Exception as e:self.running=False;self.message='Simulation stopped: '+str(e)
                    dt=self.controller.config['dt']
                    if self.wall_start is not None:
                        wall=time.perf_counter()-self.wall_start
                        if wall>0.25:self.rate=(self.t-self.sim_start)/wall
            if not active:
                deadline=time.perf_counter();self.stop.wait(0.01);continue
            deadline+=dt
            lag=time.perf_counter()-deadline
            if lag>0.1:
                with self.lock:self.running=False;self.message='PC missed the pacing budget. Paused; press Run to continue.'
            self.stop.wait(max(0,deadline-time.perf_counter()))
    def snapshot(self):
        with self.lock:
            self.viewer=time.monotonic()
            c=self.controller.config
            force,currents=motor(self.x,self.command[2:4],c)
            return dict(running=self.running,stale=self.stale,building=self.building,message=self.message,
                t=self.t,x=self.x[:],command=self.command[:],status=self.status,fell=self.fell,
                force=force,currents=currents,acceleration=rhs(self.x,self.command[2:4],c,self.push if self.t<self.push_until else 0)[1],peak_current=self.peak_current,trace=list(self.trace),
                push=self.push if self.t<self.push_until else 0,
                counts=round(self.x[0]/(2*math.pi*c['radius'])*c['cpr']),
                rate=self.rate,config=c,K=self.controller.K,build=self.controller.stamp[:12],
                sources=[str(p) for p in SOURCES],initial=self.initial,battery=self.battery)
    def action(self,data):
        action=data.get('action')
        if action=='rebuild':
            with self.lock:
                if self.building:raise ValueError('Build already in progress')
                self.running=False;self.building=True;self.message='Compiling C controller...'
            try:
                new=build(force=True)
                with self.lock:
                    self.controller=new;self.stale=False
                    # New limits may invalidate an old initial angle or battery.
                    self.initial=min(abs(self.initial),math.degrees(new.config['angle_limit'])*0.8)*(1 if self.initial>=0 else -1)
                    self.battery=max(new.config['battery_min'],min(new.config['battery_max'],self.battery))
                    self.reset();self.message='Rebuilt from C. Reset to initial state; press Run.'
            except Exception as e:
                with self.lock:self.stale=True;self.message=str(e)
            finally:
                with self.lock:self.building=False
            return
        with self.lock:
            if self.building:raise ValueError('Wait for the build to finish')
            if action=='run':
                if fingerprint()!=self.controller.stamp:self.stale=True
                if self.stale:raise ValueError('Rebuild the changed C source before running')
                if self.fell or self.status:raise ValueError('Reset after a stopped run')
                self.running=True;self.wall_start=time.perf_counter();self.sim_start=self.t
                self.viewer=time.monotonic();self.message='Running live C controller.'
            elif action=='pause':self.running=False;self.message='Paused.'
            elif action=='reset':
                angle=float(data.get('initial',self.initial));battery=float(data.get('battery',self.battery))
                c=self.controller.config
                if not math.isfinite(angle) or abs(math.radians(angle))>=c['angle_limit']:raise ValueError('Initial lean must be inside the compiled tilt limit')
                if not math.isfinite(battery) or not c['battery_min']<=battery<=c['battery_max']:raise ValueError('Battery is outside the compiled voltage limits')
                self.initial=angle;self.battery=battery;self.reset()
            elif action=='force':
                force=float(data.get('force',0));duration=float(data.get('duration',.2))
                if not math.isfinite(force) or abs(force)>20:raise ValueError('Force must be within +/-20 N')
                if not math.isfinite(duration) or not .01<=duration<=10:raise ValueError('Duration must be .01 to 10 s')
                if force and not self.running:raise ValueError('Run before applying force')
                self.push=force;self.push_until=math.inf if data.get('continuous') is True else self.t+duration
            elif action=='push':
                direction=float(data.get('direction',1))
                if not self.running or direction not in (-1,1):raise ValueError('Run the simulation before applying a push')
                # Horizontal force applied to chassis for 0.1 simulation seconds.
                self.push=direction*5;self.push_until=self.t+0.1
            else:raise ValueError('Unknown action')

def serve(port=0,open_browser=True,initial_mode='simulation'):
    # Hardware UI must remain available even if no host C compiler is installed.
    sim=None;worker=None;init_lock=threading.Lock();token=secrets.token_urlsafe(24)
    web=HERE.parent/'hardware-demo/web'
    def get_sim():
        nonlocal sim,worker
        with init_lock:
            if sim is None:
                sim=Simulation(build())
                worker=threading.Thread(target=sim.worker,daemon=True);worker.start()
        return sim
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def reply(self,status,body,kind='application/json'):
            raw=body.encode() if isinstance(body,str) else json.dumps(body,allow_nan=False).encode()
            self.send_response(status);self.send_header('Content-Type',kind)
            self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; object-src 'none'; frame-ancestors 'none'")
            self.send_header('Content-Length',str(len(raw)));self.end_headers()
            try:self.wfile.write(raw)
            except (ConnectionResetError,BrokenPipeError):pass
        def local(self):
            return self.headers.get('Host')=='127.0.0.1:'+str(self.server.server_port)
        def do_GET(self):
            if not self.local():return self.reply(403,{'error':'Local access only'})
            path=urlsplit(self.path).path
            if path in ('/','/index.html'):
                page=(web/'index.html').read_text(encoding='utf-8').replace('__SESSION_TOKEN__',token)
                return self.reply(200,page,'text/html; charset=utf-8')
            if path in ('/app.js','/model.js','/simulation.js'):
                return self.reply(200,(web/path[1:]).read_text(encoding='utf-8'),'text/javascript; charset=utf-8')
            if path=='/state':
                try:return self.reply(200,get_sim().snapshot())
                except Exception as e:return self.reply(503,{'error':str(e)})
            self.reply(404,{'error':'Not found'})
        def do_POST(self):
            if not self.local() or self.headers.get('X-Sim-Token')!=token:return self.reply(403,{'error':'Invalid session'})
            if self.path!='/action':return self.reply(404,{'error':'Not found'})
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<=4096:raise ValueError('Invalid request size')
                data=json.loads(self.rfile.read(size))
                if not isinstance(data,dict):raise ValueError('Expected object')
                active=get_sim();active.action(data);self.reply(200,active.snapshot())
            except (ValueError,TypeError,OSError,RuntimeError) as e:self.reply(400,{'error':str(e)})
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    url='http://127.0.0.1:'+str(server.server_port)+'/?mode='+initial_mode
    (HERE/'build').mkdir(exist_ok=True)
    (HERE/'build/url.txt').write_text(url,encoding='utf-8')
    print('Unified rover dashboard: '+url,flush=True)
    print('Close this terminal or press Ctrl+C to stop. Hardware connection is explicit in the browser.',flush=True)
    if open_browser:webbrowser.open(url)
    try:server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:pass
    finally:
        if sim:sim.stop.set()
        server.server_close()
        if worker:worker.join(timeout=2)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,default=0)
    parser.add_argument('--no-browser',action='store_true');args=parser.parse_args()
    serve(args.port,not args.no_browser)
