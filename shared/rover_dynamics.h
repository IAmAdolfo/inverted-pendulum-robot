#ifndef ROVER_DYNAMICS_H
#define ROVER_DYNAMICS_H
#include <stdbool.h>
/* Parameters: radius, ke, R, kt, drag, motors, mu, wheelbase, scrub scale, track. */
bool rover_traction(const double x[4],const double v[2],const double c[10],double rate,double out[35]);
bool rover_dynamics_rhs(const double x[4],const double v[2],const double c[10],double push,double rate,double out[4]);
bool rover_dynamics_rk4(const double x[4],const double v[2],const double c[10],double h,double push,double rate,double out[4]);
bool rover_yaw_dynamics(double rate,double theta,double omega,double moment,double scrub,double inertia_scale,double damping_scale,double dt,double out[2]);
#endif
