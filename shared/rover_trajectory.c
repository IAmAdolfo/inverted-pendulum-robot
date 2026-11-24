#include "rover_trajectory.h"
#include <math.h>
bool rover_trajectory_evaluate(double start,double end,double duration,double start_time,double time,RoverTrajectoryReference *out) {
    if(!out || !isfinite(start)||!isfinite(end)||!isfinite(duration)||duration<=0||
       !isfinite(start_time)||!isfinite(time)||!isfinite(start_time+duration)||!isfinite(end-start))return false;
    RoverTrajectoryReference r={0};
    if(time<=start_time)r.position=start;
    else if(time>=start_time+duration){r.position=end;r.completed=true;}
    else {
        double u=(time-start_time)/duration,d=end-start,w=1-u;
        r.position=start+d*u*u*u*(10+u*(-15+6*u));
        r.velocity=d/duration*(30*u*u*w*w);
        r.acceleration=d/(duration*duration)*(60*u*w*(1-2*u));
        r.jerk=d/(duration*duration*duration)*(60-360*u+360*u*u);
    }
    if(!isfinite(r.position)||!isfinite(r.velocity)||!isfinite(r.acceleration)||!isfinite(r.jerk))return false;
    *out=r;return true;
}
