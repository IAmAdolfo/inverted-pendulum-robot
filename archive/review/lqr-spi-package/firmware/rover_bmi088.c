/* Adapts Bosch SensorAPI callbacks to STM32 SPI and manual chip selects.
   Initialization is blocking with motors off; polling converts new raw samples
   to SI units and passes them to the complementary tilt estimator. */
#include "rover_bmi088.h"
#include <string.h>
#include <stdlib.h>
#define ROVER_SPI_PAYLOAD_MAX 64u

static bool endpoint_ok(const RoverBmiEndpoint *e) {
    /* A CS mask must identify exactly one pin. */
    return e && e->spi && e->spi->Instance && e->cs_port && e->cs_pin &&
           !(e->cs_pin & (e->cs_pin-1u));
}

/* Bosch owns the read/write address bit AND the accelerometer's extra dummy
   byte. Its read callback receives len INCLUDING that dummy for the accel.
   We remove only the byte received while transmitting the register address.
   Never discard another byte here: Bosch removes the accel dummy itself. */
/* Bosch sensor API asks for a register read. Select the correct SPI
 * chip, perform the transaction, release chip select even on error,
 * and hand the received bytes back to Bosch's decoder. This code is
 * an IMU interface, not the LQR algorithm or the motor PWM routine.
 */
static BMI08_INTF_RET_TYPE bus_read(uint8_t reg,uint8_t *data,uint32_t len,void *ctx) {
    RoverBmiEndpoint *e=ctx;
    if(!endpoint_ok(e) || !data || !len || len>ROVER_SPI_PAYLOAD_MAX) return -1;
    uint8_t tx[ROVER_SPI_PAYLOAD_MAX+1u]={0},rx[ROVER_SPI_PAYLOAD_MAX+1u]={0};
    tx[0]=reg;
    HAL_GPIO_WritePin(e->cs_port,e->cs_pin,GPIO_PIN_RESET);
    HAL_StatusTypeDef status=HAL_SPI_TransmitReceive(e->spi,tx,rx,(uint16_t)(len+1u),2);
    /* Always release CS, including timeout/error. No other client may use this
       SPI peripheral concurrently; use one main-context owner for the bus. */
    HAL_GPIO_WritePin(e->cs_port,e->cs_pin,GPIO_PIN_SET);
    if(status!=HAL_OK) return -1;
    memcpy(data,rx+1,len);
    return 0;
}
static BMI08_INTF_RET_TYPE bus_write(uint8_t reg,const uint8_t *data,uint32_t len,void *ctx) {
    RoverBmiEndpoint *e=ctx;
    if(!endpoint_ok(e) || !data || !len || len>ROVER_SPI_PAYLOAD_MAX) return -1;
    uint8_t tx[ROVER_SPI_PAYLOAD_MAX+1u]={0},rx[ROVER_SPI_PAYLOAD_MAX+1u]={0};
    tx[0]=reg;memcpy(tx+1,data,len);
    HAL_GPIO_WritePin(e->cs_port,e->cs_pin,GPIO_PIN_RESET);
    /* Full-duplex also drains received bytes during writes, avoiding stale RX. */
    HAL_StatusTypeDef status=HAL_SPI_TransmitReceive(e->spi,tx,rx,(uint16_t)(len+1u),2);
    HAL_GPIO_WritePin(e->cs_port,e->cs_pin,GPIO_PIN_SET);
    return status==HAL_OK ? 0 : -1;
}
static void delay_us(uint32_t us,void *ctx) {
    (void)ctx;
    /* Rounded UP: slower initialization is acceptable. Never called in ISR. */
    HAL_Delay((us+999u)/1000u);
}
static bool result(RoverBmi088 *b,int8_t code) {
    b->last_error=code;
    if(code!=BMI08_OK) {b->initialized=false;b->tilt.valid=false;return false;}
    return true;
}
bool rover_bmi088_init(RoverBmi088 *b,const RoverBmiEndpoint *accel,
                      const RoverBmiEndpoint *gyro,const RoverTiltConfig *mount) {
    if(!b || !endpoint_ok(accel) || !endpoint_ok(gyro) ||
       accel->spi!=gyro->spi ||
       (accel->cs_port==gyro->cs_port && accel->cs_pin==gyro->cs_pin)) return false;
    SPI_HandleTypeDef *bus=accel->spi;
    if(bus->Init.Mode!=SPI_MODE_MASTER || bus->Init.Direction!=SPI_DIRECTION_2LINES ||
       bus->Init.DataSize!=SPI_DATASIZE_8BIT || bus->Init.FirstBit!=SPI_FIRSTBIT_MSB ||
       bus->Init.NSS!=SPI_NSS_SOFT ||
       !((bus->Init.CLKPolarity==SPI_POLARITY_LOW && bus->Init.CLKPhase==SPI_PHASE_1EDGE) ||
         (bus->Init.CLKPolarity==SPI_POLARITY_HIGH && bus->Init.CLKPhase==SPI_PHASE_2EDGE))) return false;
    /* Copy before clearing b so callers may also pass its existing endpoints. */
    RoverBmiEndpoint ac=*accel,gc=*gyro;
    memset(b,0,sizeof(*b));
    if(!rover_tilt_init(&b->tilt,mount)) return false;
    b->accel_endpoint=ac;b->gyro_endpoint=gc;
    HAL_GPIO_WritePin(ac.cs_port,ac.cs_pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(gc.cs_port,gc.cs_pin,GPIO_PIN_SET);
    b->dev.intf=BMI08_SPI_INTF;b->dev.variant=BMI088_VARIANT;
    b->dev.intf_ptr_accel=&b->accel_endpoint;b->dev.intf_ptr_gyro=&b->gyro_endpoint;
    b->dev.read=bus_read;b->dev.write=bus_write;b->dev.delay_us=delay_us;b->dev.read_write_len=32;
    HAL_Delay(100);
    /* Bosch bmi08xa_init performs the initial dummy read/CS rising edge to
       select accel SPI, then a real chip-ID read. It is repeated after reset. */
    if(!result(b,bmi08xa_init(&b->dev)) || !result(b,bmi08g_init(&b->dev))) return false;
    if(!result(b,bmi08a_soft_reset(&b->dev)) || !result(b,bmi08g_soft_reset(&b->dev))) return false;
    HAL_Delay(100);
    if(!result(b,bmi08xa_init(&b->dev)) || !result(b,bmi08g_init(&b->dev)) ||
       !result(b,bmi08a_load_config_file(&b->dev))) return false;
    b->dev.accel_cfg.odr=BMI08_ACCEL_ODR_200_HZ;
    b->dev.accel_cfg.range=BMI088_ACCEL_RANGE_6G;
    b->dev.accel_cfg.power=BMI08_ACCEL_PM_ACTIVE;b->dev.accel_cfg.bw=BMI08_ACCEL_BW_NORMAL;
    b->dev.gyro_cfg.odr=BMI08_GYRO_BW_64_ODR_200_HZ;
    b->dev.gyro_cfg.bw=BMI08_GYRO_BW_64_ODR_200_HZ;
    b->dev.gyro_cfg.range=BMI08_GYRO_RANGE_500_DPS;b->dev.gyro_cfg.power=BMI08_GYRO_PM_NORMAL;
    if(!result(b,bmi08a_set_power_mode(&b->dev)) || !result(b,bmi08xa_set_meas_conf(&b->dev)) ||
       !result(b,bmi08g_set_power_mode(&b->dev)) || !result(b,bmi08g_set_meas_conf(&b->dev))) return false;
    /* Enable internal data-ready status, as in Bosch's polling example.
       INT1/INT3 become active-high outputs; leave unconnected or use MCU inputs. */
    struct bmi08_accel_int_channel_cfg ai={0};struct bmi08_gyro_int_channel_cfg gi={0};
    ai.int_channel=BMI08_INT_CHANNEL_1;ai.int_type=BMI08_ACCEL_INT_DATA_RDY;
    ai.int_pin_cfg.output_mode=BMI08_INT_MODE_PUSH_PULL;ai.int_pin_cfg.lvl=BMI08_INT_ACTIVE_HIGH;
    ai.int_pin_cfg.enable_int_pin=BMI08_ENABLE;
    gi.int_channel=BMI08_INT_CHANNEL_3;gi.int_type=BMI08_GYRO_INT_DATA_RDY;
    gi.int_pin_cfg.output_mode=BMI08_INT_MODE_PUSH_PULL;gi.int_pin_cfg.lvl=BMI08_INT_ACTIVE_HIGH;
    gi.int_pin_cfg.enable_int_pin=BMI08_ENABLE;
    if(!result(b,bmi08a_set_int_config(&ai,&b->dev)) || !result(b,bmi08g_set_int_config(&gi,&b->dev))) return false;
    HAL_Delay(100);b->last_poll_ms=HAL_GetTick();b->initialized=true;return true;
}
void rover_bmi088_poll(RoverBmi088 *b) {
    if(!b || !b->initialized) return;
    uint32_t now=HAL_GetTick();if((uint32_t)(now-b->last_poll_ms)<5) return;
    b->last_poll_ms=now;uint8_t as=0,gs=0;
    if(!result(b,bmi08a_get_data_int_status(&as,&b->dev)) ||
       !result(b,bmi08g_get_data_int_status(&gs,&b->dev))) return;
    struct bmi08_sensor_data raw;
    if(as&BMI08_ACCEL_DATA_READY_INT) {
        if(!result(b,bmi08a_get_data(&raw,&b->dev))) return;
        if(abs(raw.x)>32000 || abs(raw.y)>32000 || abs(raw.z)>32000) {
            b->tilt.valid=false;b->initialized=false;return;
        }
        const float scale=6.0f*9.80665f/32768.0f;
        b->accel[0]=raw.x*scale;b->accel[1]=raw.y*scale;b->accel[2]=raw.z*scale;
        b->accel_ms=now;b->pending_accel=true;
    }
    if(gs&BMI08_GYRO_DATA_READY_INT) {
        if(!result(b,bmi08g_get_data(&raw,&b->dev))) return;
        if(abs(raw.x)>32000 || abs(raw.y)>32000 || abs(raw.z)>32000) {
            b->tilt.valid=false;b->initialized=false;return;
        }
        const float scale=500.0f*0.0174532925199f/32768.0f;
        b->gyro[0]=raw.x*scale;b->gyro[1]=raw.y*scale;b->gyro[2]=raw.z*scale;
        b->gyro_ms=now;b->pending_gyro=true;
    }
/* Require a fresh pair before advancing the estimator. Sequential polling
      does not make accelerometer and gyro hardware-synchronized measurements. */
    if(b->pending_accel && b->pending_gyro) {
        if((uint32_t)(now-b->accel_ms)>10 || (uint32_t)(now-b->gyro_ms)>10) {
            b->tilt.valid=false;return;
        }
        /* Timestamp of gyro acquisition; sensor filter/ODR delay is additional. */
        (void)rover_tilt_update(&b->tilt,b->accel,b->gyro,b->gyro_ms);
        b->pending_accel=b->pending_gyro=false;
    }
}
/* Return cached estimates without SPI traffic so the control callback stays
      bounded. The caller still checks the returned timestamp for freshness. */
bool rover_bmi088_snapshot(RoverBmi088 *b,float *theta,float *omega,uint32_t *stamp) {
    if(!b || !theta || !omega || !stamp || !b->initialized || !b->tilt.valid || !b->tilt.calibrated) return false;
    *theta=b->tilt.theta;*omega=b->tilt.omega;*stamp=b->tilt.last_ms;return true;
}
