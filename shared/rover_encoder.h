#ifndef ROVER_ENCODER_H
#define ROVER_ENCODER_H
#include "rover_types.h"
typedef struct {
    uint32_t previous;
    uint64_t modulus;
    int sign;
    int64_t total_counts;
    float position_m, velocity_m_s;
} RoverEncoder;
bool rover_encoder_init(RoverEncoder *e, uint32_t count, uint32_t arr, int sign);
bool rover_encoder_update(RoverEncoder *e, uint32_t count, float dt,
                          const RoverConfig *c);
#endif
