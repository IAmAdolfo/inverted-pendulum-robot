/* Mock sensor tests exercise this project's transport framing, including
   accelerometer dummy bytes and CS release on failures. Fake Bosch functions
   do not validate the real sensor configuration sequence on physical hardware. */
/* Fake Bosch API and SPI slave: tests OUR adapter's wire framing and fault
   paths. This is not a substitute for testing the Bosch driver on real silicon. */
#include "mex.h"
#include "rover_bmi088.h"
#include <math.h>
#include <string.h>
static bool bus_failed;
static GPIO_TypeDef cs_gpio;
static unsigned transfers,writes,accel_reads,gyro_reads;
static int16_t acc_raw[3]={0,0,5461},gyr_raw[3]={0,0,0};
static void req(bool ok,const char *m) {if(!ok)mexErrMsgIdAndTxt("Rover:BMI","%s",m);}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *bus,uint8_t *tx,
    uint8_t *rx,uint16_t n,uint32_t timeout) {
    (void)bus;
    bool acc=(cs_gpio.bits&1)==0,gyro=(cs_gpio.bits&2)==0;
    req(acc!=gyro,"Exactly one chip selected during transaction");
    req(timeout==2 && n>=2 && n<=65,"Bounded transfer length/timeout");
    transfers++;
    if(bus_failed)return HAL_ERROR;
    memset(rx,0,n);rx[0]=0xEE; /* Address-phase byte must be discarded. */
    uint8_t reg=tx[0]&0x7F;
    if(!(tx[0]&0x80)){writes++;return HAL_OK;}
    unsigned offset=acc?2:1;
    if(acc){rx[1]=0xDD;accel_reads++;}else gyro_reads++;
    req(n>offset,"Read includes sensor payload after dummy byte");
    if(reg==0)rx[offset]=acc?0x1E:0x0F;
    else if(reg==(acc?0x1D:0x0A))rx[offset]=0x80;
    else if(reg==(acc?0x12:0x02)) {
        req(n==offset+6,"Burst read length: accel 8, gyro 7 wire bytes");
        int16_t *raw=acc?acc_raw:gyr_raw;
        for(unsigned i=0;i<3;i++) {
            rx[offset+2*i]=(uint8_t)raw[i];
            rx[offset+2*i+1]=(uint8_t)((uint16_t)raw[i]>>8);
        }
    }
    return HAL_OK;
}
/* Mimic the official API's contract: it supplies the read bit, includes the
   accelerometer dummy in callback length, and strips that dummy afterwards. */
static int8_t api_read(struct bmi08_dev *d,bool acc,uint8_t reg,uint8_t *data,uint32_t n) {
    uint8_t wire[65];unsigned dummy=acc?1:0;
    if(d->read(reg|0x80,wire,n+dummy,acc?d->intf_ptr_accel:d->intf_ptr_gyro))return -1;
    memcpy(data,wire+dummy,n);return BMI08_OK;
}
int8_t bmi08xa_init(struct bmi08_dev *d) {
    req(d->intf==BMI08_SPI_INTF,"SPI interface selected");d->dummy_byte=1;
    uint8_t id=0;
    if(api_read(d,true,0,&id,1)||api_read(d,true,0,&id,1))return -1;
    req(id==0x1E,"Accel dummy handling/chip ID");return BMI08_OK;
}
int8_t bmi08g_init(struct bmi08_dev *d) {
    uint8_t id=0;if(api_read(d,false,0,&id,1))return -1;
    req(id==0x0F,"Gyro has no extra dummy");return BMI08_OK;
}
int8_t bmi08a_soft_reset(struct bmi08_dev *d) {
    uint8_t x=0xB6;return d->write(0x7E,&x,1,d->intf_ptr_accel);
}
int8_t bmi08g_soft_reset(struct bmi08_dev *d) {
    uint8_t x=0xB6;return d->write(0x14,&x,1,d->intf_ptr_gyro);
}
int8_t bmi08a_load_config_file(struct bmi08_dev *d) {
    uint8_t x[32]={0};return d->write(0x5E,x,32,d->intf_ptr_accel);
}
#define OK_FUNC(name) int8_t name(struct bmi08_dev *d) {(void)d;return BMI08_OK;}
OK_FUNC(bmi08a_set_power_mode) OK_FUNC(bmi08xa_set_meas_conf)
OK_FUNC(bmi08g_set_power_mode) OK_FUNC(bmi08g_set_meas_conf)
int8_t bmi08a_set_int_config(const struct bmi08_accel_int_channel_cfg *c,struct bmi08_dev *d) {
    (void)c;(void)d;return BMI08_OK;
}
int8_t bmi08g_set_int_config(const struct bmi08_gyro_int_channel_cfg *c,struct bmi08_dev *d) {
    (void)c;(void)d;return BMI08_OK;
}
int8_t bmi08a_get_data_int_status(uint8_t *s,struct bmi08_dev *d) {return api_read(d,true,0x1D,s,1);}
int8_t bmi08g_get_data_int_status(uint8_t *s,struct bmi08_dev *d) {return api_read(d,false,0x0A,s,1);}
static int8_t raw_data(struct bmi08_sensor_data *r,struct bmi08_dev *d,bool acc) {
    uint8_t x[6];if(api_read(d,acc,acc?0x12:0x02,x,6))return -1;
    r->x=(int16_t)((uint16_t)x[0]|((uint16_t)x[1]<<8));
    r->y=(int16_t)((uint16_t)x[2]|((uint16_t)x[3]<<8));
    r->z=(int16_t)((uint16_t)x[4]|((uint16_t)x[5]<<8));return BMI08_OK;
}
int8_t bmi08a_get_data(struct bmi08_sensor_data *r,struct bmi08_dev *d) {return raw_data(r,d,true);}
int8_t bmi08g_get_data(struct bmi08_sensor_data *r,struct bmi08_dev *d) {return raw_data(r,d,false);}
void rover_bmi_self_test(void) {
    RoverTiltConfig map={0,2,1,1,1,1,0.5f};RoverBmi088 b;
    SPI_HandleTypeDef bus={0};bus.Instance=(void*)1;
    bus.Init.Mode=SPI_MODE_MASTER;bus.Init.Direction=SPI_DIRECTION_2LINES;
    bus.Init.DataSize=SPI_DATASIZE_8BIT;bus.Init.FirstBit=SPI_FIRSTBIT_MSB;
    bus.Init.NSS=SPI_NSS_SOFT;bus.Init.CLKPolarity=SPI_POLARITY_LOW;bus.Init.CLKPhase=SPI_PHASE_1EDGE;
    RoverBmiEndpoint ac={&bus,&cs_gpio,1},gc={&bus,&cs_gpio,2};
    cs_gpio.bits=3;bus_failed=false;transfers=writes=accel_reads=gyro_reads=0;
    req(!rover_bmi088_init(&b,&ac,&ac,&map),"Reject shared CS");
    bus.Init.CLKPhase=SPI_PHASE_2EDGE;
    req(!rover_bmi088_init(&b,&ac,&gc,&map),"Reject mode 1");
    bus.Init.CLKPhase=SPI_PHASE_1EDGE;
    req(rover_bmi088_init(&b,&ac,&gc,&map),"SPI mode 0 init");
    req(writes>=3 && accel_reads>=4 && gyro_reads>=2,"Initialization uses both endpoints");
    req(cs_gpio.bits==3,"Both CS released after init");
    uint8_t data[65]={0};unsigned prior=transfers;
    req(b.dev.read(0x80,data,65,b.dev.intf_ptr_accel)!=0,"Oversize read rejected");
    req(b.dev.read(0x80,NULL,1,b.dev.intf_ptr_accel)!=0,"Null buffer rejected");
    req(transfers==prior,"Bad buffer never enters HAL");
    float theta,omega;uint32_t stamp;
    req(!rover_bmi088_snapshot(&b,&theta,&omega,&stamp),"No sample before calibration");
    for(int i=0;i<400;i++){HAL_Delay(5);rover_bmi088_poll(&b);}
    req(rover_bmi088_snapshot(&b,&theta,&omega,&stamp),"Calibrated snapshot");
    req(fabsf(theta)<1e-6f && fabsf(b.accel[2]-9.80665f)<0.003f,"Accel SI units");
    gyr_raw[1]=-100;HAL_Delay(5);rover_bmi088_poll(&b);
    req(rover_bmi088_snapshot(&b,&theta,&omega,&stamp),"Rate snapshot");
    req(fabsf(omega+100*500*0.0174532925199f/32768)<1e-6f && theta<0,"Signed gyro SI units");
    bus_failed=true;
    req(b.dev.write(0x14,data,1,b.dev.intf_ptr_gyro)!=0 && cs_gpio.bits==3,"Write error releases CS");
    HAL_Delay(5);rover_bmi088_poll(&b);
    req(!rover_bmi088_snapshot(&b,&theta,&omega,&stamp) && cs_gpio.bits==3,"Read error releases CS and invalidates data");
    bus_failed=false;gyr_raw[1]=0;
    bus.Init.CLKPolarity=SPI_POLARITY_HIGH;bus.Init.CLKPhase=SPI_PHASE_2EDGE;
    req(rover_bmi088_init(&b,&ac,&gc,&map),"SPI mode 3 init");
    RoverTilt t;req(rover_tilt_init(&t,&map),"tilt init");
    float a[3]={0,0,9.80665f},g[3]={0,0.03f,0};
    for(unsigned i=1;i<=400;i++)(void)rover_tilt_update(&t,a,g,i*5);
    req(t.calibrated && fabsf(t.bias-0.03f)<1e-5f,"Gyro bias calibration");
    a[0]=-9.80665f*sinf(0.1f);a[2]=9.80665f*cosf(0.1f);
    for(unsigned i=401;i<=1000;i++)req(rover_tilt_update(&t,a,g,i*5),"tilt update");
    req(fabsf(t.theta-0.1f)<0.001f,"Static tilt convergence");
    req(!rover_tilt_update(&t,a,g,5100) && !t.valid,"Tilt sample gap reject");
    mexPrintf("BMI088 SPI tests passed: CS selection/release, dummy bytes, bursts, modes 0/3, SI units, calibration and faults (mock Bosch API/slave).\n");
}
