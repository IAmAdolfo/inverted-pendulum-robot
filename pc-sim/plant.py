"""Nominal nonlinear plant; only mechanics/motors live here, never LQR gains.
State order: position [m], velocity [m/s], lean [rad], lean rate [rad/s].
The C core holds two voltages; equal side speeds imply straight travel.
"""
import math
import ctypes as ct
from native import dynamics_function

# Cache function pointers per loaded DLL; server rebuild reloads this cache.
_functions={}
def _call(name,size,*args):
    if name not in _functions: _functions[name]=dynamics_function(name)
    out=(ct.c_double*size)()
    if not _functions[name](*args,out): raise ValueError('Invalid shared dynamics input')
    return list(out)

def _inputs(x,v,c,track=.4064):
    return ((ct.c_double*4)(*x),(ct.c_double*2)(*v),(ct.c_double*10)(c['radius'],c['ke'],c['R'],c['kt'],c['b'],c['motors'],c.get('tire_mu',.65),c.get('wheelbase_m',.381),c.get('tire_scrub_scale',1.),track))

# This Python plant is separate from the shared C controller: the C code
# selects voltages, and this function predicts motor current and wheel force
# from voltage and wheel speed (including back-EMF).
# MDD20A PWM-low shorts both outputs low: 0 V means BRAKE, not coast.
# This algebraic average-voltage model omits inductance, PWM ripple, driver
# resistance and thermal effects; its brake value is not a measured transient.
# Experimental traction-circle assumptions; not calibrated tire data.
TIRE_FRICTION_MU = 0.65
EFFECTIVE_MASS_KG = 7.0
GRAVITY_M_S2 = 9.81

def traction_forces(x,voltages,c,yaw_rate=0.0,track_width=0.4064):
    """Per-side drive forces limited by a shared lateral/longitudinal budget.

    A quasi-steady lateral demand m*v*r is split equally between sides.
    It reduces available longitudinal grip via a friction circle. No tire
    relaxation, load transfer, lateral chassis DOF, or suspension compliance.
    """
    if not all(math.isfinite(v) for v in (*voltages,yaw_rate,track_width)):
        raise ValueError('Nonfinite traction inputs')
    o=_call('traction',35,*_inputs(x,voltages,c,track_width),yaw_rate)
    wheels=[dict(zip(('x','y','fx','fy','vy','available'),o[i:i+6])) for i in range(11,35,6)]
    return o[:2],o[2:4],dict(requested_forces_N=o[4:6],lateral_demand_N=o[6],
        lateral_grip_saturated=bool(o[7]),longitudinal_grip_per_side_N=o[8],
        traction_limited=bool(o[9]),scrub_moment_Nm=o[10],wheels=wheels)

def motor(x,voltages,c,yaw_rate=0.0,track_width=0.4064):
    """Two side-specific wheel speeds and currents (one motor equivalent per side).

    Yaw rate is held over a longitudinal RK4 substep; the yaw solver updates
    its own rate each control sample. This is a quasi-static coupled motor
    approximation, not a full lateral tire/contact dynamics model.
    """
    forces,currents,_=traction_forces(x,voltages,c,yaw_rate,track_width)
    return sum(forces),currents

def rhs(x,voltages,c,push=0,yaw_rate=0.0):
    return _call('rhs',4,*_inputs(x,voltages,c),push,yaw_rate)

# Fourth-order Runge-Kutta integrates the nonlinear motion between
# controller samples using four derivative evaluations per small time step.
# No actual hardware or sensor is involved in the PC-only simulation.
def rk4(x,voltages,c,h,push=0,yaw_rate=0.0):
    return _call('rk4',4,*_inputs(x,voltages,c),h,push,yaw_rate)

def advance(x,voltages,c,push=0,yaw_rate=0.0):
    """Hold voltage for exactly one C control sample. Locate a tilt stop.
    Do not clamp current inside integration: this is voltage, not current hold.
    """
    n=math.ceil(c['dt']/0.0005);h=c['dt']/n;peak=0
    limit=c['balance_failure_angle']
    if c['angle_limit']>0:limit=min(limit,c['angle_limit'])
    for j in range(n):
        peak=max(peak,*map(abs,motor(x,voltages,c,yaw_rate)[1]))
        y=rk4(x,voltages,c,h,push,yaw_rate)
        if not all(math.isfinite(v) for v in y): raise ValueError('Nonfinite plant state')
        if abs(y[2])>=limit:
            lo,hi=0,h
            for _ in range(25):
                mid=(lo+hi)/2
                if abs(rk4(x,voltages,c,mid,push,yaw_rate)[2])<limit:lo=mid
                else:hi=mid
            y=rk4(x,voltages,c,hi,push,yaw_rate)
            return y,True,j*h+hi,max(peak,*map(abs,motor(y,voltages,c,yaw_rate)[1]))
        x=y
    return x,False,c['dt'],max(peak,*map(abs,motor(x,voltages,c,yaw_rate)[1]))


# PC fall/contact geometry. Rod length matches matlab/model/rover_setup.m.
# Pivot height and footprint supplied by user; footprint orientation assumed.
GEOMETRY = dict(rod_length_m=1.0, pivot_height_m=0.127,
                chassis_length_m=0.450, chassis_width_m=0.400)

def advance_after_control(x, c):
    """Unpowered MDD20A brake model plus frictionless, inelastic tip contact.
    Floor only: no chassis collision, bounce, compliance or rover tipping.
    Contact removes angular motion while preserving horizontal momentum.
    """
    limit=math.acos(-GEOMETRY['pivot_height_m']/GEOMETRY['rod_length_m'])
    x=list(x);n=math.ceil(c['dt']/0.0005);h=c['dt']/n;peak=0;contact=False
    for _ in range(n):
        peak=max(peak,*map(abs,motor(x,[0,0],c)[1]))
        if abs(x[2])>=limit-1e-10 and x[2]*x[3]>=0:
            # Supported tip slides on the floor; only motor braking acts in x.
            x[2]=math.copysign(limit,x[2]);x[3]=0;contact=True
            damping=c['motors']*(c['kt']*c['ke']/c['R']+c['b'])/c['radius']**2/7.0
            decay=math.exp(-damping*h)
            x[0]+=x[1]*(1-decay)/damping
            x[1]*=decay
        else:
            y=rk4(x,[0,0],c,h)
            if abs(y[2])>=limit:
                lo,hi=0,h
                for _ in range(25):
                    mid=(lo+hi)/2
                    if abs(rk4(x,[0,0],c,mid)[2])<limit:lo=mid
                    else:hi=mid
                y=rk4(x,[0,0],c,hi)
                y[2]=math.copysign(limit,y[2])
                y[1]+=2.0*.875*math.cos(y[2])*y[3]/7.0
                y[3]=0;contact=True
                damping=c['motors']*(c['kt']*c['ke']/c['R']+c['b'])/c['radius']**2/7.0
                decay=math.exp(-damping*(h-hi))
                y[0]+=y[1]*(1-decay)/damping;y[1]*=decay
            x=y
        if not all(math.isfinite(v) for v in x):raise ValueError('Nonfinite contact state')
        peak=max(peak,*map(abs,motor(x,[0,0],c)[1]))
    return x,contact,peak
