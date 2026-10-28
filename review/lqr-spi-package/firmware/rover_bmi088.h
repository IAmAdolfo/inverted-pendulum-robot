/* Sensor driver state persists across polls, including Bosch configuration,
   latest accel/gyro timestamps and estimator calibration. accel[] is m/s^2;
   gyro[] is rad/s; the snapshot exposes lean/rate after axis mapping. */
#ifndef ROVER_BMI088_H
#define ROVER_BMI088_H
#include "main.h"
#include "bmi08x.h"
#include "rover_tilt.h"
/* One physical SPI device selection. Both BMI088 parts share an SPI bus,
   but each has its OWN active-low chip select (CSB1 accel, CSB2 gyro). */
typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
} RoverBmiEndpoint;
typedef struct {
    struct bmi08_dev dev;
    RoverBmiEndpoint accel_endpoint,gyro_endpoint;
    RoverTilt tilt;
    float accel[3],gyro[3];
    uint32_t last_poll_ms,accel_ms,gyro_ms;
    bool pending_accel,pending_gyro,initialized;
    int8_t last_error;
} RoverBmi088;
/* Configure 8-bit, MSB-first, full-duplex master, software NSS, mode 0 or 3.
   Sensor PS must select SPI. Keep the bus <=10 MHz; start lower on breadboards.
   Configure CS GPIOs HIGH before calling. Neither endpoint may be NULL.
   Endpoint descriptors are copied, so caller-local descriptors are allowed. */
bool rover_bmi088_init(RoverBmi088 *b,const RoverBmiEndpoint *accel,
                      const RoverBmiEndpoint *gyro,const RoverTiltConfig *mount);
/* Main-context only. Calls bounded polling SPI transfers, nominally every 5 ms.
   Never call from a control ISR. Does not enable STM32 external interrupts. */
void rover_bmi088_poll(RoverBmi088 *b);
bool rover_bmi088_snapshot(RoverBmi088 *b,float *theta,float *omega,uint32_t *stamp);
#endif
