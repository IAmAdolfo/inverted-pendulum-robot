#include "rover_dynamics.h"
#include <math.h>
#ifdef STM32G431xx
static float clip(float x,float lo,float hi){return fmaxf(lo,fminf(hi,x));}
static bool finite_array(const float *x,int n){for(int i=0;i<n;i++)if(!isfinite(x[i]))return false;return true;}
static bool rover_traction_f(const float x[4],const float v[2],const float c[10],float rate,float out[35]){
 if(!x||!v||!c||!out||!finite_array(x,4)||!finite_array(v,2)||!finite_array(c,10)||!isfinite(rate)||c[0]<=0||c[2]<=0||c[5]<=0||c[6]<0||c[7]<=0||c[8]<0||c[9]<=0)return false;
 float a[11]={0},grip=c[6]*7*9.81f/4,demand=7*x[1]*rate/4,available[2]={0};
 a[6]=4*demand;
 for(int j=0;j<2;j++){
  float w=(x[1]+(j?1:-1)*rate*c[9]/2)/c[0];
  a[2+j]=(v[j]-c[1]*w)/c[2];
  a[4+j]=(c[5]/2)*(c[3]*a[2+j]-c[4]*w)/c[0];
  for(int k=0;k<2;k++){
   float longitudinal=(k?-1:1)*c[7]/2,vy=rate*longitudinal;
   float fy=clip(demand-grip*(rate==0.0f?0.0f:tanhf(c[8]*vy/.15f)),-grip,grip);
   float avail=sqrtf(fmaxf(0,grip*grip-fy*fy)),fx=clip(a[4+j]/2,-avail,avail);
   a[j]+=fx;available[j]+=avail;a[10]+=longitudinal*fy;
   if(fabsf(fy)>=grip)a[7]=1;
   int i=11+6*(2*j+k);
   {out[i]=longitudinal;out[i+1]=(j?-1:1)*c[9]/2;out[i+2]=fx;out[i+3]=fy;out[i+4]=vy;out[i+5]=avail;}
  }
 }
 a[8]=fminf(available[0],available[1]);a[9]=fabsf(a[0]-a[4])>1e-6f||fabsf(a[1]-a[5])>1e-6f;
 for(int i=0;i<11;i++){out[i]=a[i];}
 return finite_array(out,35);
}
static bool rover_dynamics_rhs_f(const float x[4],const float v[2],const float c[10],float push,float rate,float out[4]){
 float t[35];if(!out||!isfinite(push)||!rover_traction_f(x,v,c,rate,t))return false;
 const float m=2,L=.875f,J=5.0f/3,g=9.81f;
 float sn=sinf(x[2]),cs=cosf(x[2]),den=J*7-m*m*L*L*cs*cs;
 float torque=m*g*L*sn+J*rate*rate*sn*cs;
 float acc=(J*(t[0]+t[1]+push)+J*m*L*x[3]*x[3]*sn-m*L*cs*torque)/den;
 out[0]=x[1];out[1]=acc;out[2]=x[3];out[3]=(torque-m*L*acc*cs)/J;return finite_array(out,4);
}
static bool rover_dynamics_rk4_f(const float x[4],const float v[2],const float c[10],float h,float push,float rate,float out[4]){
 float k[4][4],z[4];if(!out||!isfinite(h)||h<0||!rover_dynamics_rhs_f(x,v,c,push,rate,k[0]))return false;
 for(int j=1;j<4;j++){for(int i=0;i<4;i++)z[i]=x[i]+h*k[j-1][i]*(j==3?1:.5f);if(!rover_dynamics_rhs_f(z,v,c,push,rate,k[j]))return false;}
 for(int i=0;i<4;i++){out[i]=x[i]+h*(k[0][i]+2*k[1][i]+2*k[2][i]+k[3][i])/6;}
 return finite_array(out,4);
}
static bool rover_yaw_dynamics_f(float rate,float theta,float omega,float moment,float scrub,float inertia_scale,float damping_scale,float dt,float out[2]){
 float a[]={rate,theta,omega,moment,scrub,inertia_scale,damping_scale,dt};
 if(!out||!finite_array(a,8)||inertia_scale<=0||damping_scale<0||dt<=0)return false;
 float J=5.0f/3,s=sinf(theta),inertia=.65f*inertia_scale+J*s*s;
 float acceleration=(moment-.45f*damping_scale*rate-scrub-2*J*s*cosf(theta)*omega*rate)/inertia;
 out[0]=rate+dt*acceleration;out[1]=dt*(rate+out[0])/2;return finite_array(out,2);
}

static void narrow(const double *src,float *dst,int n){for(int i=0;i<n;i++)dst[i]=(float)src[i];}
static void widen(const float *src,double *dst,int n){for(int i=0;i<n;i++)dst[i]=src[i];}
bool rover_traction(const double x[4],const double v[2],const double c[10],double rate,double out[35]){
 if(!x||!v||!c||!out)return false;float a[4],b[2],d[10],z[35];narrow(x,a,4);narrow(v,b,2);narrow(c,d,10);if(!rover_traction_f(a,b,d,(float)rate,z))return false;widen(z,out,35);return true;
}
bool rover_dynamics_rhs(const double x[4],const double v[2],const double c[10],double push,double rate,double out[4]){
 if(!x||!v||!c||!out)return false;float a[4],b[2],d[10],z[4];narrow(x,a,4);narrow(v,b,2);narrow(c,d,10);if(!rover_dynamics_rhs_f(a,b,d,(float)push,(float)rate,z))return false;widen(z,out,4);return true;
}
bool rover_dynamics_rk4(const double x[4],const double v[2],const double c[10],double h,double push,double rate,double out[4]){
 if(!x||!v||!c||!out)return false;float a[4],b[2],d[10],z[4];narrow(x,a,4);narrow(v,b,2);narrow(c,d,10);if(!rover_dynamics_rk4_f(a,b,d,(float)h,(float)push,(float)rate,z))return false;widen(z,out,4);return true;
}
bool rover_yaw_dynamics(double rate,double theta,double omega,double moment,double scrub,double inertia_scale,double damping_scale,double dt,double out[2]){
 float z[2];if(!out||!rover_yaw_dynamics_f(rate,theta,omega,moment,scrub,inertia_scale,damping_scale,dt,z))return false;widen(z,out,2);return true;
}
#else
static double clip(double x,double lo,double hi){return fmax(lo,fmin(hi,x));}
static bool finite_array(const double *x,int n){for(int i=0;i<n;i++)if(!isfinite(x[i]))return false;return true;}
bool rover_traction(const double x[4],const double v[2],const double c[10],double rate,double out[35]){
 if(!x||!v||!c||!out||!finite_array(x,4)||!finite_array(v,2)||!finite_array(c,10)||!isfinite(rate)||c[0]<=0||c[2]<=0||c[5]<=0||c[6]<0||c[7]<=0||c[8]<0||c[9]<=0)return false;
 double a[11]={0},grip=c[6]*7*9.81/4,demand=7*x[1]*rate/4,available[2]={0};
 a[6]=4*demand;
 for(int j=0;j<2;j++){
  double w=(x[1]+(j?1:-1)*rate*c[9]/2)/c[0];
  a[2+j]=(v[j]-c[1]*w)/c[2];
  a[4+j]=(c[5]/2)*(c[3]*a[2+j]-c[4]*w)/c[0];
  for(int k=0;k<2;k++){
   double longitudinal=(k?-1:1)*c[7]/2,vy=rate*longitudinal;
   double fy=clip(demand-grip*tanh(c[8]*vy/.15),-grip,grip);
   double avail=sqrt(fmax(0,grip*grip-fy*fy)),fx=clip(a[4+j]/2,-avail,avail);
   a[j]+=fx;available[j]+=avail;a[10]+=longitudinal*fy;
   if(fabs(fy)>=grip)a[7]=1;
   int i=11+6*(2*j+k);
   {out[i]=longitudinal;out[i+1]=(j?-1:1)*c[9]/2;out[i+2]=fx;out[i+3]=fy;out[i+4]=vy;out[i+5]=avail;}
  }
 }
 a[8]=fmin(available[0],available[1]);a[9]=fabs(a[0]-a[4])>1e-9||fabs(a[1]-a[5])>1e-9;
 for(int i=0;i<11;i++){out[i]=a[i];}
 return finite_array(out,35);
}
bool rover_dynamics_rhs(const double x[4],const double v[2],const double c[10],double push,double rate,double out[4]){
 double t[35];if(!out||!isfinite(push)||!rover_traction(x,v,c,rate,t))return false;
 const double m=2,L=.875,J=5.0/3,g=9.81;
 double sn=sin(x[2]),cs=cos(x[2]),den=J*7-m*m*L*L*cs*cs;
 double torque=m*g*L*sn+J*rate*rate*sn*cs;
 double acc=(J*(t[0]+t[1]+push)+J*m*L*x[3]*x[3]*sn-m*L*cs*torque)/den;
 out[0]=x[1];out[1]=acc;out[2]=x[3];out[3]=(torque-m*L*acc*cs)/J;return finite_array(out,4);
}
bool rover_dynamics_rk4(const double x[4],const double v[2],const double c[10],double h,double push,double rate,double out[4]){
 double k[4][4],z[4];if(!out||!isfinite(h)||h<0||!rover_dynamics_rhs(x,v,c,push,rate,k[0]))return false;
 for(int j=1;j<4;j++){for(int i=0;i<4;i++)z[i]=x[i]+h*k[j-1][i]*(j==3?1:.5);if(!rover_dynamics_rhs(z,v,c,push,rate,k[j]))return false;}
 for(int i=0;i<4;i++){out[i]=x[i]+h*(k[0][i]+2*k[1][i]+2*k[2][i]+k[3][i])/6;}
 return finite_array(out,4);
}
bool rover_yaw_dynamics(double rate,double theta,double omega,double moment,double scrub,double inertia_scale,double damping_scale,double dt,double out[2]){
 double a[]={rate,theta,omega,moment,scrub,inertia_scale,damping_scale,dt};
 if(!out||!finite_array(a,8)||inertia_scale<=0||damping_scale<0||dt<=0)return false;
 double J=5.0/3,s=sin(theta),inertia=.65*inertia_scale+J*s*s;
 double acceleration=(moment-.45*damping_scale*rate-scrub-2*J*s*cos(theta)*omega*rate)/inertia;
 out[0]=rate+dt*acceleration;out[1]=dt*(rate+out[0])/2;return finite_array(out,2);
}

#endif
