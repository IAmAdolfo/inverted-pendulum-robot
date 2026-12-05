#ifndef ROVER_COURSE_H
#define ROVER_COURSE_H
#include <stdbool.h>
#include <math.h>
typedef struct { unsigned stage; double dwell, elapsed; } RoverCourse;
/* Stages 1,3,5 translate; 2,4 turn; 6 holds final pose. */
static inline double rover_course_distance(unsigned stage){return stage==5?3:5;}
static inline bool rover_course_ready(RoverCourse *c,double dt,bool ready){
    c->elapsed+=dt;
    c->dwell=ready?c->dwell+dt:0;
    if(c->dwell<.5)return false;
    c->stage++;c->dwell=0;c->elapsed=0;return true;
}
/* Optional mode 4 extends the legacy course. Coordinates are relative to the
 * 3 m mark on leg 3: forward x, left y. Stop/turn waypoints reserve the full
 * 0.45 x 0.40 m footprint, including rotation, around 0.25 m square bases.
 * Cone centers: (0,0), (1,0), (2,0).
 */
#define ROVER_SLALOM_HOLD_STAGE 21u
#define ROVER_SLALOM_COMPLETE_STAGE 22u
/* Enter intermediate-stage settling at 0.3 degree. Once settling has
 * started, tolerate bounded heading ripple rather than chatter at that
 * boundary. Any other failed readiness check resets dwell and re-arms the
 * precise entry condition. Final hold retains its continuous 0.1-degree gate.
 */
static inline double rover_slalom_heading_tolerance(unsigned stage,double dwell) {
    if(stage>0 && stage<ROVER_SLALOM_HOLD_STAGE)
        return dwell>0 ? .008726646260 : .005235987756; /* 0.5 / 0.3 degree */
    return .001745329252; /* Final hold: 0.1 degree, radians */
}
static inline double rover_slalom_distance(unsigned stage) {
    switch(stage) {
    case 1: case 3:return 5; case 5:return 2.1;
    case 7: case 19:return .7;
    case 9:return 1.4; case 13:return 1;
    case 11: case 15:return 1.4;
    case 17:return 1.35;
    default:return 0;
    }
}
static inline double rover_slalom_turn(unsigned stage) {
    switch(stage) {
    case 2:case 4:case 8:case 10:case 16:case 18:return -1.5707963267948966;
    case 6:case 12:case 14:case 20:return 1.5707963267948966;
    default:return 0;
    }
}
#endif
