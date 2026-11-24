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

bool rover_yaw_mix(const double in[15],bool enabled,double out[4]){
    if(!in||!out)return false;
    for(int i=0;i<15;i++)if(!isfinite(in[i]))return false;
    double battery=in[2],speed=in[3],rate=in[4],moment=in[5],track=in[6],radius=in[7],
        ke=in[8],R=in[9],b=in[10],kt=in[11],motors=in[12],duty=in[13],current=in[14];
    if(battery<0||track<=0||radius<=0||ke<0||R<=0||b<0||kt<=0||motors<=0||duty<0||duty>1||current<0)return false;
    double vmax=battery*duty,lo[2],hi[2],v[2],desired=0;
    if(enabled)desired=moment/track*radius*R/(motors/2*kt)+(ke+R*b/kt)*rate*track/(2*radius);
    if(!isfinite(desired)||!isfinite(vmax))return false;
    bool infeasible=false,limited=false;
    for(int j=0;j<2;j++){
        double emf=ke*(speed+(j?1:-1)*rate*track/2)/radius;
        lo[j]=fmax(-vmax,emf-R*current);hi[j]=fmin(vmax,emf+R*current);
        if(lo[j]>hi[j])return false;
        if(in[j]<lo[j]-1e-7||in[j]>hi[j]+1e-7)infeasible=true;
    }
    if(infeasible){for(int j=0;j<2;j++)v[j]=clip(in[j],lo[j],hi[j]);limited=true;}
    else{
        double lower=fmax(in[0]-hi[0],lo[1]-in[1]),upper=fmin(in[0]-lo[0],hi[1]-in[1]);
        double delta=fmax(lower,fmin(upper,desired));
        v[0]=in[0]-delta;v[1]=in[1]+delta;limited=fabs(delta-desired)>1e-6;
    }
    double fraction=vmax>0?fabs(v[1]-v[0])/(2*vmax):0;
    if(!isfinite(v[0])||!isfinite(v[1])||!isfinite(fraction))return false;
    out[0]=v[0];out[1]=v[1];out[2]=fraction;out[3]=limited&&enabled?1:0;return true;
}
