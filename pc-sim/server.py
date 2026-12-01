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
from plant import advance, advance_after_control, GEOMETRY, motor, rhs
from time_warp import TimeWarpedTrajectory
from yaw_live import LiveYaw
from yaw_guidance import MinimumJerkHeading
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
        self.viewer=time.monotonic();self.headroom_policy='auto_stop'
        self.trajectory=TimeWarpedTrajectory()
        self.reset()
    def reset(self):
        self.running=False;self.x=[0,0,math.radians(self.initial),0];self.t=0
        self.command=[0.0]*9;self.applied_voltages=[0.0,0.0];self.status=0;self.fell=False
        self.post_control=False;self.contact=False;self.shutdown_sample=None
        self.stopping=False;self.stop_state=[0,0];self.stop_complete=False
        self.auto_stop=False;self.auto_stop_time=None;self.auto_stop_speed=None
        self.headroom_warning=0;self.headroom_warning_count=0;self.headroom_warning_active=False
        self.headroom_warning_time=None;self.headroom_warning_speed=None
        self.balance_assist_active=False;self.balance_assist_ever=False;self.balance_assist_phase='off'
        self.balance_assist_force_N=0.0;self.balance_assist_reference_m=0.0
        self.trajectory.reset()
        self.yaw=LiveYaw(self.controller.config)
        self.yaw.configure_plant(*getattr(self,'yaw_plant_scales',(1.,1.,1.)))
        self.yaw.configure_tires(*getattr(self,'yaw_tire_settings',(.381,.65)))
        self.yaw.configure(getattr(self,'yaw_enabled',False),getattr(self,'yaw_target_deg',-90.0),getattr(self,'yaw_duration_s',6.0))
        self.course_phase='stabilize' if getattr(self,'course_enabled',False) else 'off'
        self.course_stage=0
        self.course_hold_s=0.0
        self.course_heading=0.0
        self.course_dwell=0.0
        self.course_offset=0.0
        self.course_phase_start=0.0
        if self.course_phase!='off':self.yaw.enabled=False
        self.push=0;self.push_until=0;self.peak_current=0
        self.interval_peak_current=0;self.current_limit_exceeded=False
        self.max_abs_lean_deg=abs(self.initial);self.traction_limit_count=0;self.traction_sample_count=0
        self.max_abs_lateral_force_N=0.0;self.yaw_limited_count=0
        self.trace=deque(maxlen=600);self.trace.append([0,0,self.initial])
        self.trace_next=0.05;self.wall_start=None;self.sim_start=0;self.rate=1.0
        self.message='Ready. Press Run.'
    def tick(self):
        if self.post_control:
            self.command=[0.0]*9
            self.x,self.contact,peak=advance_after_control(self.x,self.controller.config)
            self.t+=self.controller.config['dt']
            self.interval_peak_current=peak;self.peak_current=max(self.peak_current,peak)
            self.current_limit_exceeded |= peak>self.controller.config['current_cap']+1e-5
            if self.t>=self.trace_next:
                self.trace.append([self.t,self.x[0],math.degrees(self.x[2])]);self.trace_next=self.t+.05
            self.message=('Pendulum touching floor (inelastic sliding-contact approximation). ' if self.contact else 'Controller off; fall and braking motion continue. ')+ 'Pause freezes the view; Reset starts a new experiment.'
            return
        self.control_tick()
        if self.status or self.stop_complete or self.fell:
            self.shutdown_sample=dict(t=self.t,x=self.x[:],command=self.command[:],status=self.status)
            self.post_control=True;self.running=True;self.stopping=False;self.push=0;self.push_until=0
            self.message='Balancing ended; physical-model motion continues with zero-PWM braking. Floor contact is approximate.'

    def control_tick(self):
        c=self.controller.config
        if self.status or self.stop_complete or self.fell:return  # Fault/completed stop freezes until Run/Reset.
        # Count separate voltage-headroom episodes. A warning clears only after
        # speed falls below 95% of the onset threshold (5% hysteresis).
        headroom_shortage=self.controller.needs_early_stop(self.x[1],self.battery)
        voltage_speed_limit=(self.battery*c['duty_cap']-c['R']*c['current_cap'])/c['ke']*c['radius']
        release_speed=max(0.0,0.95*voltage_speed_limit)
        if self.headroom_warning_active:
            if abs(self.x[1])<release_speed:
                self.headroom_warning_active=False
                self.headroom_warning=0
                self.headroom_warning_time=None
                self.headroom_warning_speed=None
        elif headroom_shortage and not self.stopping:
            self.headroom_warning_count+=1
            self.headroom_warning=self.headroom_warning_count
            self.headroom_warning_active=True
            self.headroom_warning_time=self.t
            self.headroom_warning_speed=self.x[1]
            if self.headroom_policy=='auto_stop':
                self.stopping=True;self.stop_state=[0,0];self.auto_stop=True
                self.auto_stop_time=self.t;self.auto_stop_speed=self.x[1]
                self.push=0;self.push_until=0
                self.message='Automatic slowdown: motor voltage headroom is low. Balancing disengaged; reset before another experiment.'
        # The C motor allocator still enforces current and voltage limits.
        if self.stopping:
            self.status,next_command,done,self.stop_state=self.controller.normal_stop(self.x[1],self.battery,self.stop_state)
            if not self.status and done:
                self.command=next_command;self.stopping=False;self.running=False;self.stop_complete=True
                self.message=('Automatic' if self.auto_stop else 'Normal')+' slowdown complete; zero-PWM brake near rest. Simulation frozen.'
                return
        else:
            # Advance virtual trajectory clock once per controller sample.
            # Keep LQR running even when trajectory progress is frozen.
            # Previous allocator saturation acts as a rate-limiting diagnostic.
            # Use the same nonlinear plant model for x_ddot that produced
            # the current simulated state. This is diagnostic/kinematic data,
            # not a feedforward force or a new model of motor current.
            push=self.push if self.t<self.push_until else 0
            base_acceleration=rhs(self.x,self.applied_voltages,c,push,yaw_rate=self.yaw.rate)[1]
            if self.course_phase=='off':
                trajectory_ref=self.trajectory.step(
                    self.x,c['dt'],saturation=bool(self.command[8]),
                    headroom=headroom_shortage,base_acceleration_m_s2=base_acceleration)
            else:
                trajectory_ref=self.course_reference(c['dt'],headroom_shortage,base_acceleration)
            if self.status:return
            if self.headroom_policy=='balance_aware':
                # Simulation-only experiment: shift the position reference to
                # request speed-opposing force, retaining the compiled C LQR,
                # current/voltage allocator and 90-degree fall boundary.
                # Fade during rapid/large tilts to prioritize angle recovery.
                speed=self.x[1]
                threshold=(self.battery*c['duty_cap']-c['R']*c['current_cap'])/c['ke']*c['radius']
                onset=max(0.0,0.70*threshold)
                excess=max(0.0,abs(speed)-onset)
                angle_weight=max(0.0,1.0-abs(self.x[2])/math.radians(12))
                rate_weight=max(0.0,1.0-abs(self.x[3])/math.radians(120))
                desired=-math.copysign(min(20.0,40.0*excess)*angle_weight*rate_weight,speed) if excess else 0.0
                # Smooth the force bias with a 0.15 s time constant.
                alpha=c['dt']/(0.15+c['dt'])
                self.balance_assist_force_N+=(desired-self.balance_assist_force_N)*alpha
                self.balance_assist_active=abs(self.balance_assist_force_N)>0.05
                # Phase distinguishes preventive intervention, warning recovery,
                # and residual force from the low-pass filter.
                self.balance_assist_phase=('warning_recovery' if self.headroom_warning_active
                    else 'preventive' if abs(desired)>0.05
                    else 'force_decay' if abs(self.balance_assist_force_N)>1e-6
                    else 'off')
                self.balance_assist_ever|=self.balance_assist_active
                # With rover_lqr, K[0]*position_reference adds to force.
                kp=self.controller.K[0]
                self.balance_assist_reference_m=(self.balance_assist_force_N/kp if abs(kp)>1e-6 else 0.0)
                reference=(trajectory_ref[0]+self.balance_assist_reference_m,trajectory_ref[1],0,0)
                self.status,next_command=self.controller.step(self.x,self.battery,reference)
            else:self.status,next_command=self.controller.step(self.x,self.battery,trajectory_ref)
        if self.status:
            # Do not overwrite the last applied interval with a zero-voltage
            # calculation at the frozen state. Real MDD20A PWM=0 is BRAKE.
            self.running=False
            reason=['OK','bad configuration','bad state or battery','timing','excess tilt','no feasible force','normal stop timed out'][min(self.status,6)]
            self.message='C controller stopped: '+reason+'. State frozen; last applied sample retained. Hardware fault output would be zero-PWM BRAKE, not coast. See separate braking-current estimate.'
            return
        self.command=next_command
        push=self.push if self.t<self.push_until else 0
        yaw_voltages=self.yaw.mix(self.command[2:4],self.battery,self.x[1],c['dt'],allow_yaw=not self.stopping)
        old_position=self.x[0]
        self.applied_voltages=list(yaw_voltages)
        self.x,self.fell,dt,peak=advance(self.x,yaw_voltages,c,push,yaw_rate=self.yaw.rate)
        self.yaw.advance(old_position,self.x[0],dt,self.x[2],self.x[3])
        from plant import traction_forces
        _,_,traction=traction_forces(self.x,self.applied_voltages,c,yaw_rate=self.yaw.rate)
        self.traction_sample_count+=1
        self.traction_limit_count+=int(traction['traction_limited'] or traction['lateral_grip_saturated'])
        self.yaw_limited_count+=int(self.yaw.limited)
        self.max_abs_lean_deg=max(self.max_abs_lean_deg,abs(math.degrees(self.x[2])))
        self.max_abs_lateral_force_N=max(self.max_abs_lateral_force_N,abs(self.yaw.estimated_lateral_force))
        self.t+=dt;self.interval_peak_current=peak;self.peak_current=max(self.peak_current,peak)
        self.current_limit_exceeded |= peak>c['current_cap']+1e-5
        if self.t>=self.trace_next or self.fell:
            self.trace.append([self.t,self.x[0],math.degrees(self.x[2])]);self.trace_next=self.t+0.05
        if self.fell:self.running=False;self.stopping=False;self.message='Balancing experiment ended at its angle boundary; state frozen. Reset before another run.'
    def slalom_reference(self,dt,headroom,acceleration):
        stage=self.course_stage
        distance=self.controller.dll.sim_course_distance(stage)
        p,v,theta,omega=self.x
        target=self.course_offset+distance
        balanced=abs(theta)<math.radians(1) and abs(omega)<math.radians(3) and abs(v)<.03 and not headroom
        heading_tolerance=self.controller.dll.sim_course_heading_tolerance(stage,self.course_dwell)
        heading_ok=abs(self.yaw.odometry.yaw_rad-self.course_heading)<heading_tolerance and abs(self.yaw.rate)<math.radians(2)
        if distance:
            ref=self.trajectory.step([p-self.course_offset,v,theta,omega],dt,
                saturation=bool(self.command[8]),headroom=headroom,base_acceleration_m_s2=acceleration)
            result=(ref[0]+self.course_offset,ref[1],0,0)
            finished=self.trajectory.snapshot().completed
        else:
            result=(target,0,0,0)
            finished=stage in (0,21,22) or self.yaw.time>=self.yaw.duration_s
        ready=balanced and heading_ok and abs(p-target)<.05 and finished and not self.yaw.limited and not self.command[8]
        self.course_dwell=self.course_dwell+dt if ready else 0.0
        if stage==21:self.course_hold_s=self.course_dwell
        if stage==22:return result
        if self.t-self.course_phase_start>=120 and stage<21:
            self.status=3;self.message='Course stage timed out';return result
        if self.course_dwell >= (30 if stage==21 else .5):
            self.course_offset=target
            self.course_stage+=1;stage=self.course_stage
            self.course_dwell=0;self.course_phase_start=self.t
            self.course_phase='slalom_'+str(stage)
            distance=self.controller.dll.sim_course_distance(stage)
            if distance:self.trajectory.configure(True,distance,8,True)
            elif stage<21:
                start=self.course_heading
                self.course_heading+=self.controller.dll.sim_course_turn(stage)
                self.yaw.enabled=True;self.yaw.time=0;self.yaw.duration_s=5
                self.yaw.target_deg=math.degrees(self.course_heading)
                self.yaw.heading=MinimumJerkHeading(start,self.course_heading-start,5)
        return result

    def course_reference(self,dt,headroom,acceleration):
        if getattr(self,'slalom_enabled',False):return self.slalom_reference(dt,headroom,acceleration)
        p,v,theta,omega=self.x
        balanced=abs(theta)<math.radians(1) and abs(omega)<math.radians(3) and abs(v)<.03 and not headroom
        phase=self.course_phase
        distance=self.trajectory.distance_m
        target=0 if phase=='stabilize' else 2*distance if phase in ('leg2','hold') else distance
        heading_ok=abs(self.yaw.odometry.yaw_rad-math.radians(self.yaw.target_deg))<math.radians(2) and abs(self.yaw.rate)<math.radians(2)
        if phase in ('leg1','leg2'):
            local=[p-self.course_offset,v,theta,omega]
            ref=self.trajectory.step(local,dt,saturation=bool(self.command[8]),headroom=headroom,base_acceleration_m_s2=acceleration)
            ready=self.trajectory.snapshot().completed and balanced and abs(p-target)<.05
            result=(ref[0]+self.course_offset,ref[1],0,0)
        else:
            ready=balanced and abs(p-target)<.05 and (phase!='turn' or (heading_ok and self.yaw.time>=self.yaw.duration_s))
            result=(target,0,0,0)
        self.course_dwell=self.course_dwell+dt if ready else 0.0
        if self.course_dwell>=.5:
            self.course_dwell=0.0
            if phase=='stabilize':
                self.course_phase='leg1';self.trajectory.reset()
            elif phase=='leg1':
                self.course_phase='turn';self.yaw.enabled=True;self.yaw.time=0.0
            elif phase=='turn':
                self.course_phase='leg2';self.course_offset=distance;self.trajectory.reset()
            elif phase=='leg2':self.course_phase='hold'
            if self.course_phase!=phase:self.course_phase_start=self.t
        return result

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
                deadline=time.perf_counter()  # Run slower than wall time rather than freeze physics.
            self.stop.wait(max(0,deadline-time.perf_counter()))
    def snapshot(self):
        with self.lock:
            self.viewer=time.monotonic()
            c=self.controller.config
            force,currents=motor(self.x,self.applied_voltages,c,yaw_rate=self.yaw.rate)
            _,brake=motor(self.x,[0,0],c)
            diagnostics=dict(command_A=self.command[6:8],predicted_A=currents,
                interval_peak_A=self.interval_peak_current,run_peak_A=self.peak_current,
                limit_A=c['current_cap'],over_limit=max(map(abs,currents))>c['current_cap']+1e-5,
                run_over_limit=self.current_limit_exceeded,brake_estimate_A=brake,
                brake_over_limit=max(map(abs,brake))>c['current_cap']+1e-5,
                measured_A=None,output_state='fault_brake_preview' if self.status else 'normal_stop_brake_preview' if self.stop_complete else 'last_simulated_sample',
                fault_output_pwm=0 if self.status else None)
            if self.post_control and self.shutdown_sample and self.t>self.shutdown_sample['t']:
                diagnostics['output_state']='post_control_brake_motion'
                diagnostics['command_A']=[0,0]

            # Raw quintic derivatives are per unit VIRTUAL time, not per
            # wall-clock second. Export separately from effective LQR refs.
            raw_ref=self.trajectory.profile.evaluate(self.trajectory.phase_s)
            trajectory=self.trajectory.snapshot().__dict__
            local_position=trajectory['position_ref_m']
            offset=self.course_offset
            trajectory['position_ref_m']+=offset
            trajectory['raw_position_ref_m']+=offset
            if getattr(self,'slalom_enabled',False) and not self.controller.dll.sim_course_distance(self.course_stage):
                trajectory.update(position_ref_m=offset,velocity_ref_m_s=0.,acceleration_ref_m_s2=0.,raw_position_ref_m=offset,raw_velocity_ref_m_s=0.,raw_acceleration_ref_m_s2=0.)
                raw_ref=type(raw_ref)(0.,0.,0.,0.)
                local_position=0.
            elif self.course_phase in ('stabilize','turn','hold'):

                target=0 if self.course_phase=='stabilize' else self.trajectory.distance_m if self.course_phase=='turn' else 2*self.trajectory.distance_m
                trajectory.update(position_ref_m=target,velocity_ref_m_s=0.,acceleration_ref_m_s2=0.)
            return dict(trajectory_raw=dict(
                position_m=raw_ref.position+offset,local_position_m=raw_ref.position,
                velocity_m_per_virtual_s=raw_ref.velocity,
                acceleration_m_per_virtual_s2=raw_ref.acceleration,
                configured_distance_m=self.trajectory.distance_m),
                trajectory=trajectory,course_offset_m=offset,course_phase_elapsed_s=max(0.,self.t-self.course_phase_start),trajectory_local_position_ref_m=local_position,balance_assist_active=self.balance_assist_active,balance_assist_ever=self.balance_assist_ever,
                balance_assist_force_N=self.balance_assist_force_N,balance_assist_reference_m=self.balance_assist_reference_m,balance_assist_phase=self.balance_assist_phase,
                headroom_policy=self.headroom_policy,headroom_warning=self.headroom_warning,headroom_warning_count=self.headroom_warning_count,headroom_warning_active=self.headroom_warning_active,
                headroom_warning_time=self.headroom_warning_time,headroom_warning_speed=self.headroom_warning_speed,
                post_control=self.post_control,contact=self.contact,geometry=GEOMETRY,shutdown_sample=self.shutdown_sample,running=self.running,stopping=self.stopping,stop_complete=self.stop_complete,auto_stop=self.auto_stop,auto_stop_time=self.auto_stop_time,auto_stop_speed=self.auto_stop_speed,stale=self.stale,building=self.building,message=self.message,
                t=self.t,x=self.x[:],command=self.command[:],status=self.status,fell=self.fell,
                course_stage=self.course_stage,course_hold_s=self.course_hold_s,course_complete=self.course_stage==22,course_phase=self.course_phase,yaw_odometry=self.yaw.snapshot(),applied_voltages=self.applied_voltages[:],
                yaw_balance_metrics=dict(max_abs_lean_deg=self.max_abs_lean_deg,
                    traction_limited_samples=self.traction_limit_count,
                    total_control_samples=self.traction_sample_count,
                    yaw_limited_samples=self.yaw_limited_count,
                    max_abs_lateral_force_N=self.max_abs_lateral_force_N,
                    peak_current_A=self.peak_current,
                    traction_limited_now=self.yaw.traction_limited,
                    current_limit_exceeded=self.current_limit_exceeded),
                force=force,currents=currents,current_diagnostics=diagnostics,acceleration=(force/7.0 if self.contact else rhs(self.x,self.applied_voltages,c,self.push if self.t<self.push_until else 0,yaw_rate=self.yaw.rate)[1]),peak_current=self.peak_current,trace=list(self.trace),
                push=self.push if self.t<self.push_until else 0,
                counts=round(self.x[0]/(2*math.pi*c['radius'])*c['cpr']),
                rate=self.rate,config=c,K=self.controller.K,build=self.controller.stamp[:12],
                sources=[str(p) for p in SOURCES],initial=self.initial,battery=self.battery)
    def action(self,data):
        action=data.get('action')
        if action in ('configure_run','configure_reset'):
            # One atomic PC-only transaction: validate all settings before
            # mutating the active controller or resetting its state.
            traj=data.get('trajectory',{})
            yaw=data.get('yaw',{})
            course=data.get('course_enabled',False)
            slalom=data.get('slalom_enabled',False)
            if type(slalom) is not bool:raise ValueError('Slalom enabled must be boolean')
            if slalom:course=True
            if type(course) is not bool:raise ValueError('Course enabled must be boolean')
            enabled=traj.get('enabled',False)
            warp=traj.get('time_warp_enabled',False)
            distance=float(traj.get('distance_m',5.0))
            duration=float(traj.get('duration_s',8.0))
            yaw_enabled=yaw.get('enabled',False)
            yaw_target=float(yaw.get('target_deg',-90.0))
            yaw_duration=float(yaw.get('duration_s',6.0))
            angle=float(data.get('initial',self.initial))
            battery=float(data.get('battery',self.battery))
            if course:enabled=True;yaw_enabled=True
            # Validate using detached generators to avoid partial updates.
            validated_trajectory=TimeWarpedTrajectory(enabled,distance,duration,warp)
            validated_yaw=LiveYaw(dict(self.controller.config))
            validated_yaw.configure(yaw_enabled,yaw_target,yaw_duration)
            scales=tuple(float(yaw.get(k,1.0)) for k in ('inertia_scale','damping_scale','scrub_scale'))
            validated_yaw.configure_plant(*scales)
            tire=(float(yaw.get('wheelbase_m',.381)),float(yaw.get('tire_mu',.65)))
            validated_yaw.configure_tires(*tire)
            c=self.controller.config
            if not math.isfinite(angle) or abs(math.radians(angle))>=c['balance_failure_angle'] or (c['angle_limit']>0 and abs(math.radians(angle))>=c['angle_limit']):
                raise ValueError('Initial lean must be inside the compiled tilt limit')
            if not math.isfinite(battery) or not c['battery_min']<=battery<=c['battery_max']:
                raise ValueError('Battery is outside the compiled voltage limits')
            with self.lock:
                if self.running or self.building or self.stopping:
                    raise ValueError('Pause before configuring a new simulation run')
                if action=='configure_run':
                    if fingerprint()!=self.controller.stamp:self.stale=True
                    if self.stale:raise ValueError('Rebuild the changed C source before running')
                self.course_enabled=course
                self.slalom_enabled=slalom
                self.trajectory=validated_trajectory
                self.yaw_plant_scales=scales
                self.yaw_tire_settings=tire
                self.yaw_enabled=yaw_enabled
                self.yaw_target_deg=yaw_target
                self.yaw_duration_s=yaw_duration
                self.initial=angle;self.battery=battery
                self.reset()
                if action=='configure_run':
                    self.running=True
                    self.wall_start=time.perf_counter()
                    self.sim_start=self.t
                    self.viewer=time.monotonic()
                    self.message='Running fresh PC simulation with configured trajectory and yaw.'
                else:
                    self.message='Simulation reset with configured trajectory and yaw. Ready to run.'
            return
        if action=='set_yaw':
            enabled=data.get('enabled',False)
            target=float(data.get('target_deg',-90))
            duration=float(data.get('duration_s',6))
            with self.lock:
                if self.running or self.post_control or self.building or self.stopping:
                    raise ValueError('Pause and reset before changing yaw')
                self.yaw.configure(enabled,target,duration)
                self.yaw_enabled=enabled;self.yaw_target_deg=target;self.yaw_duration_s=duration
                self.reset()
                self.message='PC yaw experiment '+('enabled' if enabled else 'disabled')+'.'
            return
        if action=='set_trajectory':
            enabled=data.get('enabled')
            distance=float(data.get('distance_m',5.0))
            duration=float(data.get('duration_s',8.0))
            time_warp_enabled=data.get('time_warp_enabled',True)
            with self.lock:
                if self.running or self.post_control or self.building or self.stopping:
                    raise ValueError('Pause and reset before changing trajectory')
                self.trajectory.configure(enabled,distance,duration,time_warp_enabled)
                self.reset()
                self.message=('Position tracking enabled ('+('time-warped' if time_warp_enabled else 'unwarped')+').'
                              if enabled else 'Trajectory tracking disabled; original balance reference.')
            return
        if action=='set_headroom_policy':
            policy=data.get('policy')
            if policy not in ('auto_stop','warn_only','balance_aware'):raise ValueError('Unknown simulation headroom policy')
            with self.lock:
                if self.running or self.post_control or self.building:raise ValueError('Pause/reset before changing headroom policy')
                self.headroom_policy=policy
                self.reset()
                self.message=('Automatic slowdown selected: balance disengages on headroom warning.'
                    if policy=='auto_stop' else 'Diagnostic only: headroom warning logged; LQR remains active until fault or fall. No hardware output.'
                    if policy=='warn_only' else 'Balance-aware experiment: progressive speed bias with LQR active. No physical output.')
            return
        if action=='rebuild':
            with self.lock:
                if self.building:raise ValueError('Build already in progress')
                self.running=False;self.building=True;self.message='Compiling C controller...'
            try:
                new=build(force=True)
                with self.lock:
                    self.controller=new;self.stale=False
                    # New limits may invalidate an old initial angle or battery.
                    if new.config['angle_limit']>0:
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
                if self.post_control or self.fell or self.status or self.auto_stop:raise ValueError('Reset after a stopped run')
                self.stopping=False;self.stop_complete=False;self.stop_state=[0,0]
                self.running=True;self.wall_start=time.perf_counter();self.sim_start=self.t
                self.viewer=time.monotonic();self.message='Running live C controller.'
            elif action=='stop':
                if self.post_control or self.status or not self.running:raise ValueError('Run before requesting a normal stop')
                if not self.stopping:self.stopping=True;self.stop_state=[0,0]
                self.push=0;self.push_until=0
                self.message='Slowing motor using estimated current; pendulum balancing is disengaged.'
            elif action=='pause':self.running=False;self.stopping=False;self.message='Paused immediately.'
            elif action=='reset':
                angle=float(data.get('initial',self.initial));battery=float(data.get('battery',self.battery))
                c=self.controller.config
                if not math.isfinite(angle) or abs(math.radians(angle))>=c['balance_failure_angle'] or (c['angle_limit']>0 and abs(math.radians(angle))>=c['angle_limit']):raise ValueError('Initial lean must be inside the compiled tilt limit')
                if not math.isfinite(battery) or not c['battery_min']<=battery<=c['battery_max']:raise ValueError('Battery is outside the compiled voltage limits')
                self.initial=angle;self.battery=battery;self.reset()
            elif action=='force':
                force=float(data.get('force',0));duration=float(data.get('duration',.2))
                if not math.isfinite(force) or abs(force)>100:raise ValueError('Force must be within +/-100 N')
                if not math.isfinite(duration) or not .01<=duration<=10:raise ValueError('Duration must be .01 to 10 s')
                if force and (not self.running or self.stopping or self.post_control):raise ValueError('Run before applying force')
                self.push=force;self.push_until=math.inf if data.get('continuous') is True else self.t+duration
            elif action=='push':
                direction=float(data.get('direction',1))
                if not self.running or self.stopping or self.post_control or direction not in (-1,1):raise ValueError('Run the simulation before applying a push')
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
            if path in ('/app.js','/model.js','/simulation.js','/trajectory_charts.js','/xlsx-export.js','/course_status.js'):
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
