"""Nominal nonlinear plant; only mechanics/motors live here, never LQR gains.
State order: position [m], velocity [m/s], lean [rad], lean rate [rad/s].
The C core holds two voltages; equal side speeds imply straight travel.
"""
import math

# This Python plant is separate from the shared C controller: the C code
# selects voltages, and this function predicts motor current and wheel force
# from voltage and wheel speed (including back-EMF).
def motor(x,voltages,c):
    w=x[1]/c['radius']
    currents=[(v-c['ke']*w)/c['R'] for v in voltages]
    force=sum(c['motors']/2*(c['kt']*i-c['b']*w)/c['radius'] for i in currents)
    return force,currents

def rhs(x,voltages,c,push=0):
    M,m,L,J,g=5.0,2.0,0.875,5.0/3,9.81
    sn,cs=math.sin(x[2]),math.cos(x[2])
    force=motor(x,voltages,c)[0]+push
    den=J*(M+m)-m*m*L*L*cs*cs
    acceleration=(J*force+J*m*L*x[3]**2*sn-m*m*g*L*L*sn*cs)/den
    alpha=(m*g*L*sn-m*L*acceleration*cs)/J
    return [x[1],acceleration,x[3],alpha]

# Fourth-order Runge-Kutta integrates the nonlinear motion between
# controller samples using four derivative evaluations per small time step.
# No actual hardware or sensor is involved in the PC-only simulation.
def rk4(x,voltages,c,h,push=0):
    k1=rhs(x,voltages,c,push)
    k2=rhs([v+h*k/2 for v,k in zip(x,k1)],voltages,c,push)
    k3=rhs([v+h*k/2 for v,k in zip(x,k2)],voltages,c,push)
    k4=rhs([v+h*k for v,k in zip(x,k3)],voltages,c,push)
    return [v+h*(a+2*b+2*d+e)/6 for v,a,b,d,e in zip(x,k1,k2,k3,k4)]

def advance(x,voltages,c,push=0):
    """Hold voltage for exactly one C control sample. Locate a tilt stop.
    Do not clamp current inside integration: this is voltage, not current hold.
    """
    n=math.ceil(c['dt']/0.0005);h=c['dt']/n;peak=0
    for j in range(n):
        peak=max(peak,*map(abs,motor(x,voltages,c)[1]))
        y=rk4(x,voltages,c,h,push)
        if not all(math.isfinite(v) for v in y): raise ValueError('Nonfinite plant state')
        if abs(y[2])>=c['angle_limit']:
            lo,hi=0,h
            for _ in range(25):
                mid=(lo+hi)/2
                if abs(rk4(x,voltages,c,mid,push)[2])<c['angle_limit']:lo=mid
                else:hi=mid
            y=rk4(x,voltages,c,hi,push)
            return y,True,j*h+hi,max(peak,*map(abs,motor(y,voltages,c)[1]))
        x=y
    return x,False,c['dt'],max(peak,*map(abs,motor(x,voltages,c)[1]))
