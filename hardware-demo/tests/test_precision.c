#include "rover_dynamics.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
bool rover_traction_embedded(const double*,const double*,const double*,double,double*);
bool rover_dynamics_rhs_embedded(const double*,const double*,const double*,double,double,double*);
bool rover_dynamics_rk4_embedded(const double*,const double*,const double*,double,double,double,double*);
bool rover_yaw_dynamics_embedded(double,double,double,double,double,double,double,double,double*);
static double peak;
static void compare(const double *a,const double *b,int n,int traction){
 for(int i=0;i<n;i++){
  if(traction && (i==7||i==9))continue; /* boundary flags checked separately */
  double e=fabs(a[i]-b[i]);if(e>peak)peak=e;
  assert(isfinite(a[i])&&isfinite(b[i]));
  assert(e<=0.0002+0.0001*fabs(a[i]));
 }
}
int main(void){
 const double c[10]={.03,.035,2.18,.035,.0001,4,.7,.35,1,.35};
 unsigned cases=0;
 for(int p=-2;p<=2;p++)for(int w=-2;w<=2;w++)for(int t=-3;t<=3;t++)
 for(int y=-2;y<=2;y++)for(int u=-2;u<=2;u++){
  double x[4]={p*.2,w*.25,t*.0872664626,w*.3},v[2]={u*3.,u*3.+y},a[35],b[35];
  double rate=y*.5,push=p*2.;
  assert(rover_traction(x,v,c,rate,a)&&rover_traction_embedded(x,v,c,rate,b));
  compare(a,b,35,1);
  for(int j=0;j<2;j++)assert(fabs(b[j])<=2*c[6]*7*9.81/4+1e-4);
  assert(rover_dynamics_rhs(x,v,c,push,rate,a)&&rover_dynamics_rhs_embedded(x,v,c,push,rate,b));compare(a,b,4,0);
  assert(rover_dynamics_rk4(x,v,c,.01,push,rate,a)&&rover_dynamics_rk4_embedded(x,v,c,.01,push,rate,b));compare(a,b,4,0);
  assert(rover_yaw_dynamics(rate,x[2],x[3],u,p,.9,1,.01,a)&&rover_yaw_dynamics_embedded(rate,x[2],x[3],u,p,.9,1,.01,b));compare(a,b,2,0);
  cases++;
 }
 double x[4]={0},v[2]={0},a[35];x[2]=NAN;
 assert(!rover_traction_embedded(x,v,c,0,a));
 printf("Precision grid passed: %u cases, peak absolute difference %.9g\n",cases,peak);
 return 0;
}
