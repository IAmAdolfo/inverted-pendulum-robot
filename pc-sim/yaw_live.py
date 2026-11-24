"""Optional PC-only yaw dynamics attached to the existing longitudinal plant.

This is a provisional decoupled skid-steer model, NOT a validated 4-wheel
plant. Yaw is driven by left/right motor voltages, with independent wheel
travel and quantized encoder odometry. No STM32 or hardware commands.
"""
import math
from minimum_jerk import MinimumJerk
from yaw_guidance import MinimumJerkHeading, YawController, YawGains
from yaw_odometry import EncoderOdometry
from plant import motor, traction_forces

TRACK_WIDTH_M = 0.4064
YAW_INERTIA_KG_M2 = 0.65  # unmeasured
YAW_DAMPING_NM_S = 0.45   # unmeasured
SCRUB_TORQUE_NM = 0.30   # unmeasured, baseline turning resistance
SCRUB_SPEED_COEFFICIENT_NM_S_M = 0.12  # unmeasured speed-dependent scrub
ROVER_MASS_KG = 7.0  # longitudinal model effective mass, not measured lateral mass


class LiveYaw:
    def __init__(self, c):
        self.c=c
        self.plant_scales=(1.0,1.0,1.0)
        self.odometry=EncoderOdometry(c['radius'],c['cpr'],TRACK_WIDTH_M)
        self.enabled=False
        self.target_deg=-90.0
        self.duration_s=6.0
        self.controller=YawController(YawGains(1.8,1.7,YAW_INERTIA_KG_M2,1.2))
        self.reset()

    def configure(self, enabled, target_deg=-90.0, duration_s=6.0):
        if type(enabled) is not bool or not math.isfinite(target_deg) or abs(target_deg)>180:
            raise ValueError('Yaw enabled must be boolean, target within +/-180 degrees')
        if not math.isfinite(duration_s) or not 2<=duration_s<=60:
            raise ValueError('Yaw duration must be 2-60 seconds')
        self.enabled=enabled;self.target_deg=target_deg;self.duration_s=duration_s
        self.reset()

    def configure_plant(self, inertia=1.0, damping=1.0, scrub=1.0):
        scales=(inertia,damping,scrub)
        if not all(math.isfinite(v) and .25<=v<=3.0 for v in scales):
            raise ValueError('Plant yaw scales must be between 0.25 and 3')
        self.plant_scales=scales
        self.c['tire_scrub_scale']=scrub

    def configure_tires(self, wheelbase=.381, mu=.65):
        if not (.15<=wheelbase<=.8 and .05<=mu<=1.5):
            raise ValueError('Invalid wheelbase or tire friction')
        self.c['wheelbase_m']=wheelbase
        self.c['tire_mu']=mu

    def reset(self):
        self.psi=0.0;self.rate=0.0;self.time=0.0
        self.left_m=0.0;self.right_m=0.0
        self.left_counts=0;self.right_counts=0
        self.voltages=[0.0,0.0];self.requested_moment=0.0
        self.applied_moment=0.0;self.limited=False
        self.wheels=[];self.scrub_resistance=0.0;self.lateral_acceleration=0.0
        self.left_force_N=0.0;self.right_force_N=0.0
        self.longitudinal_force_N=0.0;self.yaw_headroom_fraction=0.0
        self.traction_limited=False;self.longitudinal_grip_per_side_N=0.0
        self.lateral_grip_saturated=False
        self.estimated_lateral_force=0.0;self.pivot_lateral_force=0.0
        self.ref_heading=0.0;self.ref_rate=0.0
        self.odometry.reset()
        self.heading=MinimumJerkHeading(0,math.radians(self.target_deg),self.duration_s)

    def mix(self, base_voltages, battery, speed, dt, allow_yaw=True):
        """Preserve the LQR's common-mode voltage; spend only spare headroom.

        The C balance allocator is unchanged. Side-specific voltage/current
        feasibility is checked using predicted wheel speed and back EMF.
        """
        c=self.c
        if len(base_voltages)!=2 or not all(math.isfinite(z) for z in (*base_voltages,battery,speed,dt)) or dt<=0:
            raise ValueError('Invalid yaw mixer input')
        ref=self.heading.evaluate(self.time if self.enabled else 0.0)
        self.ref_heading=ref.heading_rad;self.ref_rate=ref.yaw_rate_rad_s
        self.requested_moment=(self.controller.command(ref,self.odometry.yaw_rad,
                                 self.odometry.yaw_rate_rad_s)
                               if self.enabled and allow_yaw else 0.0)
        if self.enabled and allow_yaw:
            estimated_rate=self.odometry.yaw_rate_rad_s
            resistance=YAW_DAMPING_NM_S*estimated_rate+(SCRUB_TORQUE_NM+SCRUB_SPEED_COEFFICIENT_NM_S_M*abs(speed))*math.tanh(estimated_rate/.08)
            cap=self.controller.gains.max_yaw_moment_Nm
            self.requested_moment=max(-cap,min(cap,self.requested_moment+resistance))
        # Convert requested yaw moment into per-side force difference, then
        # per-motor current and differential terminal voltage.
        per_side_force=self.requested_moment/TRACK_WIDTH_M
        # Invert the differential motor force model, including back EMF
        # and viscous motor drag. Preserve common-mode balance voltage.
        half_speed_difference=self.rate*TRACK_WIDTH_M/(2*c['radius'])
        compensation=(c['ke']+c['R']*c['b']/c['kt'])*half_speed_difference
        desired_delta=(per_side_force*c['radius']*c['R']/(c['motors']/2*c['kt'])
                       +compensation) if self.enabled and allow_yaw else 0.0
        vmax=battery*c['duty_cap']
        bounds=[]
        for sign in (-1,1):
            side_speed=speed+sign*self.rate*TRACK_WIDTH_M/2
            emf=c['ke']*side_speed/c['radius']
            lo=max(-vmax,emf-c['R']*c['current_cap'])
            hi=min(vmax,emf+c['R']*c['current_cap'])
            if lo>hi:raise ValueError('Yaw motor electrical headroom unavailable')
            bounds.append((lo,hi))
        # The base LQR command is sacrosanct: if its voltage is infeasible
        # under side-speed back EMF, zero yaw and clamp for safe simulation.
        if any(v<lo-1e-7 or v>hi+1e-7 for v,(lo,hi) in zip(base_voltages,bounds)):
            self.voltages=[max(lo,min(hi,v)) for v,(lo,hi) in zip(base_voltages,bounds)]
            self.limited=True
        else:
            lower=max(base_voltages[0]-bounds[0][1],bounds[1][0]-base_voltages[1])
            upper=min(base_voltages[0]-bounds[0][0],bounds[1][1]-base_voltages[1])
            delta=max(lower,min(upper,desired_delta))
            self.voltages=[base_voltages[0]-delta,base_voltages[1]+delta]
            self.limited=abs(delta-desired_delta)>1e-6
        self.yaw_headroom_fraction=(abs(self.voltages[1]-self.voltages[0])/(2*vmax) if vmax>0 else 0.0)
        self.limited=self.limited and self.enabled and allow_yaw
        self.applied_moment=0.0  # updated from actual modeled side forces in advance
        return self.voltages

    def advance(self, old_position, new_position, dt, theta=0.0, theta_rate=0.0):
        c=self.c
        ds=new_position-old_position
        v=ds/dt
        speeds=[v-self.rate*TRACK_WIDTH_M/2,v+self.rate*TRACK_WIDTH_M/2]
        forces,currents,traction=traction_forces([0.0,v,0.0,0.0],self.voltages,c,
                         yaw_rate=self.rate,track_width=TRACK_WIDTH_M)
        self.wheels=traction['wheels']
        self.traction_limited=traction['traction_limited']
        self.longitudinal_grip_per_side_N=traction['longitudinal_grip_per_side_N']
        self.lateral_grip_saturated=traction['lateral_grip_saturated']
        self.left_force_N,self.right_force_N=forces
        self.longitudinal_force_N=sum(forces)
        self.applied_moment=(forces[1]-forces[0])*TRACK_WIDTH_M/2
        self.scrub_resistance=-traction['scrub_moment_Nm']
        resist=self.plant_scales[1]*YAW_DAMPING_NM_S*self.rate+self.scrub_resistance
        J=5.0/3.0
        inertia=self.plant_scales[0]*YAW_INERTIA_KG_M2+J*math.sin(theta)**2
        inertia_rate=2*J*math.sin(theta)*math.cos(theta)*theta_rate
        acceleration=(self.applied_moment-resist-inertia_rate*self.rate)/inertia
        next_rate=self.rate+dt*acceleration
        dpsi=dt*(self.rate+next_rate)/2
        self.psi+=dpsi;self.rate=next_rate
        self.lateral_acceleration=v*self.rate
        self.estimated_lateral_force=ROVER_MASS_KG*self.lateral_acceleration
        # Lateral pivot load is not determined by this 1-DOF model.
        self.pivot_lateral_force=0.0
        self.left_m+=ds-dpsi*TRACK_WIDTH_M/2
        self.right_m+=ds+dpsi*TRACK_WIDTH_M/2
        unit=2*math.pi*c['radius']/c['cpr']
        self.left_counts=round(self.left_m/unit)
        self.right_counts=round(self.right_m/unit)
        self.odometry.update(self.left_counts,self.right_counts,dt)
        if self.enabled:self.time+=dt

    def snapshot(self):
        return dict(**self.odometry.snapshot(),enabled=self.enabled,
                    true_heading_deg=math.degrees(self.psi),
                    true_yaw_rate_deg_s=math.degrees(self.rate),
                    target_heading_deg=self.target_deg,
                    duration_s=self.duration_s,
                    reference_heading_deg=math.degrees(self.ref_heading),
                    reference_yaw_rate_deg_s=math.degrees(self.ref_rate),
                    requested_yaw_moment_Nm=self.requested_moment,
                    applied_yaw_moment_Nm=self.applied_moment,
                    turning_limited=self.limited,
                    model='four_contact_quasistatic',
                    wheelbase_m=self.c.get('wheelbase_m',.381),tire_mu=self.c.get('tire_mu',.65),wheel_contacts=self.wheels,
                    yaw_inertia_kg_m2=YAW_INERTIA_KG_M2*self.plant_scales[0],
                    plant_inertia_scale=self.plant_scales[0],plant_damping_scale=self.plant_scales[1],plant_scrub_scale=self.plant_scales[2],
                    scrub_torque_Nm=SCRUB_TORQUE_NM,
                    modeled_scrub_resistance_Nm=self.scrub_resistance,
                    left_wheel_force_N=self.left_force_N,right_wheel_force_N=self.right_force_N,
                    total_longitudinal_force_N=self.longitudinal_force_N,
                    yaw_voltage_headroom_fraction=self.yaw_headroom_fraction,
                    traction_limited=self.traction_limited,
                    longitudinal_grip_per_side_N=self.longitudinal_grip_per_side_N,
                    lateral_grip_saturated=self.lateral_grip_saturated,
                    lateral_acceleration_m_s2=self.lateral_acceleration,
                    estimated_chassis_lateral_force_N=self.estimated_lateral_force,
                    lateral_force_model='diagnostic_only_not_applied_to_pendulum',
                    scrub_speed_coefficient_Nm_s_m=SCRUB_SPEED_COEFFICIENT_NM_S_M)
