/* Converts mounted sensor axes into forward/up acceleration and pitch rate.
   Stationary upright calibration estimates gyro bias and the zero-angle offset.
   The complementary filter corrects slow gyro drift using gravity-based tilt. */
#include "rover_tilt.h"
#include <math.h>
#include <string.h>
static bool sign_ok(int s) {return s==1 || s==-1;}
static float wrap(float a) {return atan2f(sinf(a),cosf(a));}
bool rover_tilt_init(RoverTilt *t,const RoverTiltConfig *c) {
    if(!t || !c || c->forward_axis>2 || c->up_axis>2 || c->gyro_axis>2 ||
       c->forward_axis==c->up_axis || c->gyro_axis==c->forward_axis ||
       c->gyro_axis==c->up_axis || !sign_ok(c->forward_sign) ||
       !sign_ok(c->up_sign) || !sign_ok(c->gyro_sign) ||
       !isfinite(c->correction_tau_s) || c->correction_tau_s<=0) return false;
    memset(t,0,sizeof(*t));t->config=*c;return true;
}
/* Called when a new IMU sample arrives. Accelerometer gravity direction
 * gives a drift-resistant angle; the gyroscope gives angular rate and
 * short-term angle change. Calibration must finish while held upright.
 * These estimates will become theta and omega inputs to the LQR controller.
 */
bool rover_tilt_update(RoverTilt *t,const float a[3],const float g[3],uint32_t ms) {
    if(!t || !a || !g) return false;
    for(unsigned j=0;j<3;j++) if(!isfinite(a[j]) || !isfinite(g[j])) {t->valid=false;return false;}
    float af=a[t->config.forward_axis]*t->config.forward_sign;
    float au=a[t->config.up_axis]*t->config.up_sign;
    float rate=g[t->config.gyro_axis]*t->config.gyro_sign;
    float norm=sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
    float gnorm=sqrtf(g[0]*g[0]+g[1]*g[1]+g[2]*g[2]);
    if(!isfinite(norm) || !isfinite(gnorm) || norm<0.1f || norm>55 || gnorm>8.5f) {
        t->valid=false;return false;
    }
    if(!t->calibrated) {
        /* Must be held physically upright; near-upright test prevents bad tare. */
        if(norm<8.8f || norm>10.8f || gnorm>0.15f || au<9.0f || fabsf(af)>1.7f) {
            t->calibration_samples=0;t->sum_g=t->sum_g2=t->sum_forward=t->sum_up=0;
            t->valid=false;return false;
        }
        t->sum_g+=rate;t->sum_g2+=rate*rate;t->sum_forward+=af;t->sum_up+=au;
        t->calibration_samples++;
        if(t->calibration_samples<400) return false;
/* The second moment minus mean squared estimates gyro variance. Excess
      motion discards the calibration; a steady sample alone cannot prove true vertical. */
        float mean=t->sum_g/400;
        if(t->sum_g2/400-mean*mean>0.0004f) {
            RoverTiltConfig c=t->config;(void)rover_tilt_init(t,&c);return false;
        }
        t->bias=mean;t->zero_angle=atan2f(-t->sum_forward,t->sum_up);
        t->theta=0;t->omega=0;t->calibrated=true;t->valid=true;t->last_ms=ms;return true;
    }
    uint32_t delta=ms-t->last_ms;
    if(delta==0 || delta>30) {t->valid=false;return false;}
    float dt=delta*0.001f;
    t->omega=rate-t->bias;
/* Integrate bias-corrected angular rate first. Wrapped angle differences
      make the accelerometer correction follow the shorter angular direction. */
    float predicted=wrap(t->theta+t->omega*dt);
    /* Norm gating rejects large acceleration, but cannot remove all horizontal
       acceleration errors. This is a starting complementary filter, not an EKF. */
    if(norm>8.8f && norm<10.8f) {
        float angle=wrap(atan2f(-af,au)-t->zero_angle);
        float correction=dt/(t->config.correction_tau_s+dt);
        predicted=wrap(predicted+correction*wrap(angle-predicted));
    }
    t->theta=predicted;t->last_ms=ms;t->valid=true;return true;
}
