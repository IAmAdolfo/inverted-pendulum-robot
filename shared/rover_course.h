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
#endif
