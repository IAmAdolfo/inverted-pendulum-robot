/* Small fake HAL surface for host tests: timer counters, GPIO bits and SPI
   configuration live in ordinary RAM. Timing and electrical behavior are not emulated. */
#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
typedef struct { uint32_t count,arr,ccr[4],running; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { uint32_t Mode,Direction,DataSize,FirstBit,NSS,CLKPolarity,CLKPhase; } SPI_InitTypeDef;
typedef struct { void *Instance; SPI_InitTypeDef Init; } SPI_HandleTypeDef;
typedef struct { uint16_t bits; } GPIO_TypeDef;
typedef enum {GPIO_PIN_RESET=0,GPIO_PIN_SET=1} GPIO_PinState;
typedef enum {HAL_OK=0,HAL_ERROR=1} HAL_StatusTypeDef;
#define TIM_CHANNEL_1 0u
#define TIM_CHANNEL_2 4u
#define TIM_CHANNEL_3 8u
#define TIM_CHANNEL_4 12u
#define TIM_CHANNEL_ALL 60u
#define SPI_MODE_MASTER 1u
#define SPI_DIRECTION_2LINES 2u
#define SPI_DATASIZE_8BIT 8u
#define SPI_FIRSTBIT_MSB 0u
#define SPI_NSS_SOFT 1u
#define SPI_POLARITY_LOW 0u
#define SPI_POLARITY_HIGH 1u
#define SPI_PHASE_1EDGE 0u
#define SPI_PHASE_2EDGE 1u
#define __HAL_TIM_GET_COUNTER(t) ((t)->Instance->count)
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->Instance->arr)
#define __HAL_TIM_SET_COMPARE(t,ch,v) ((t)->Instance->ccr[(ch)/4]=(v))
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *,uint8_t *,uint8_t *,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *,uint32_t);
void HAL_GPIO_WritePin(GPIO_TypeDef *,uint16_t,GPIO_PinState);
#endif
