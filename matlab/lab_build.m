function [s,o]=lab_build(c,row)
% Turns one experiment row into a complete setup plus sensor/timing options.
% Rebuilding through rover_setup recalculates mass, inertia, radius and LQR weights.
% Angles named in degrees are converted before entering the radian-based model.
% Always rebuild derived parameters from INPUTS.
% lab_run gives us one row from lab_cases. We convert that row into
% updated rover inputs (s) and measurement/timing options (o), then
% digital_lqr_sim uses both to simulate precisely that case.
b=rover_setup(false,c.motor,c.base);ov=c.base;
o=struct('delay_samples',0,'noise_std',zeros(4,1),'initial_angular_rate',0);
q=ones(4,1);rm=1;names=fieldnames(row);
for j=1:numel(names)
 key=names{j};v=row.(key);
 switch key
  case {'case_id','repeat'}
  case 'q_position_multiplier',q(1)=v;
  case 'q_velocity_multiplier',q(2)=v;
  case 'q_angle_multiplier',q(3)=v;
  case 'q_rate_multiplier',q(4)=v;
  case 'r_multiplier',rm=v;
% Keep chassis and rod mass fixed when changing payload; update total mass too.
  case 'payload_kg'
   ov.m_load=v;ov.total_mass=b.M+b.m_rod+v;
  case 'initial_rate_deg_s',o.initial_angular_rate=v*pi/180;
  case 'delay_s' % converted after fs override is applied
  case 'noise_multiplier'
   assert(v>=0,'Noise multiplier must be nonnegative.');
   % Synthetic independent state measurement noise, NOT an IMU/estimator model.
   o.noise_std=v*[0.001;0.01;0.1*pi/180;0.5*pi/180];
  otherwise,ov.(key)=v;
 end
end
assert(all(q>0)&&rm>0,'Weight multipliers must be positive.');
% Since Q uses inverse squared scales, dividing a scale by sqrt(q)
% multiplies its state penalty by q. The force scale applies the same rule to R.
ov.state_scales=b.state_scales./sqrt(q);ov.force_scale=b.force_scale/sqrt(rm);
s=rover_setup(false,c.motor,ov);
if isfield(row,'delay_s')
 assert(row.delay_s>=0,'Delay must be nonnegative.');
 o.delay_samples=round(row.delay_s*s.fs);
end
end
