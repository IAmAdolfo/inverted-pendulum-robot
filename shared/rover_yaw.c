#include "rover_yaw.h"
#include <math.h>
static double clip(double x,double lo,double hi){return fmax(lo,fmin(hi,x));}
bool rover_yaw_command(double kp,double kd,double inertia,double cap,double ref,double ref_rate,double ref_accel,double heading,double rate,double *out){
    const double pi=3.14159265358979323846;
    double a[]={kp,kd,inertia,cap,ref,ref_rate,ref_accel,heading,rate};
    for(int i=0;i<9;i++)if(!isfinite(a[i]))return false;
    if(!out||kp<0||kd<0||inertia<=0||cap<=0)return false;
    double e=fmod(ref-heading+pi,2*pi);
    if(e<0)e+=2*pi;
    double m=inertia*ref_accel+kp*(e-pi)+kd*(ref_rate-rate);
    if(!isfinite(m))return false;
    *out=clip(m,-cap,cap);return true;
}
bool rover_yaw_allocate(double force,double moment,double lc,double rc,double track,double conversion,double out[7]){
    double a[]={force,moment,lc,rc,track,conversion};
    for(int i=0;i<6;i++)if(!isfinite(a[i]))return false;
    if(!out||lc<0||rc<0||track<=0||conversion<=0)return false;
    double lcap=lc*conversion,rcap=rc*conversion;
    if(!isfinite(lcap+rcap))return false;
    double lo=fmax(-lcap,force-rcap),hi=fmin(lcap,force+rcap),l,r,m,shortfall,limited;
    if(lo>hi){
        double total=copysign(fmin(fabs(force),lcap+rcap),force);
        l=lcap+rcap?total*lcap/(lcap+rcap):0;
        r=total-l;l=clip(l,-lcap,lcap);r=clip(r,-rcap,rcap);
        m=0;shortfall=force-l-r;limited=1;
    }else{
        l=clip(.5*force-moment/track,lo,hi);r=force-l;
        m=.5*track*(r-l);shortfall=0;limited=fabs(m-moment)>1e-9;
    }
    double v[]={l,r,m,l/conversion,r/conversion,shortfall,limited};
    for(int i=0;i<7;i++)if(!isfinite(v[i]))return false;
    for(int i=0;i<7;i++)out[i]=v[i];
    return true;
}
