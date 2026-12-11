#ifndef SRF05_TEST_HAL_H
#define SRF05_TEST_HAL_H

#include <stddef.h>
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t level; } GPIO_TypeDef;
typedef struct
{
  uint32_t ARR, CNT, SR, CCR3, DIER, CCER, polarity;
} TIM_TypeDef;
typedef struct
{
  TIM_TypeDef *Instance;
  uint32_t Channel;
} TIM_HandleTypeDef;

#define RESET 0u
#define TIM_CHANNEL_1 0u
#define TIM_CHANNEL_2 4u
#define TIM_CHANNEL_3 8u
#define TIM_CHANNEL_4 12u
#define HAL_TIM_ACTIVE_CHANNEL_1 1u
#define HAL_TIM_ACTIVE_CHANNEL_2 2u
#define HAL_TIM_ACTIVE_CHANNEL_3 4u
#define HAL_TIM_ACTIVE_CHANNEL_4 8u
#define TIM_FLAG_UPDATE (1u << 0)
#define TIM_FLAG_CC1 (1u << 1)
#define TIM_FLAG_CC2 (1u << 2)
#define TIM_FLAG_CC3 (1u << 3)
#define TIM_FLAG_CC4 (1u << 4)
#define TIM_FLAG_CC1OF (1u << 9)
#define TIM_FLAG_CC2OF (1u << 10)
#define TIM_FLAG_CC3OF (1u << 11)
#define TIM_FLAG_CC4OF (1u << 12)
#define TIM_IT_UPDATE TIM_FLAG_UPDATE
#define TIM_INPUTCHANNELPOLARITY_RISING 0u
#define TIM_INPUTCHANNELPOLARITY_FALLING 1u
#define TIM_CCx_DISABLE 0u
#define TIM_CCx_ENABLE 1u

#define __HAL_TIM_GET_FLAG(timer, mask) (((timer)->Instance->SR & (mask)) == (mask))
#define __HAL_TIM_CLEAR_FLAG(timer, mask) ((timer)->Instance->SR &= ~(mask))
#define __HAL_TIM_ENABLE_IT(timer, mask) ((timer)->Instance->DIER |= (mask))
#define __HAL_TIM_DISABLE_IT(timer, mask) ((timer)->Instance->DIER &= ~(mask))
#define __HAL_TIM_GET_AUTORELOAD(timer) ((timer)->Instance->ARR)
#define __HAL_TIM_GET_COUNTER(timer) ((timer)->Instance->CNT)
#define __HAL_TIM_SET_CAPTUREPOLARITY(timer, channel, value) ((timer)->Instance->polarity = (value))

extern uint32_t SystemCoreClock;
uint32_t HAL_GetTick(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState level);
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *timer, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_IC_Stop_IT(TIM_HandleTypeDef *timer, uint32_t channel);
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *timer, uint32_t channel);
void TIM_CCxChannelCmd(TIM_TypeDef *timer, uint32_t channel, uint32_t enabled);
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *timer);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer);

static inline uint32_t __get_PRIMASK(void) { return 0u; }
static inline uint32_t __get_BASEPRI(void) { return 0u; }
static inline uint32_t __get_FAULTMASK(void) { return 0u; }
static inline uint32_t __get_IPSR(void) { return 0u; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
static inline void __NOP(void) {}

#endif
