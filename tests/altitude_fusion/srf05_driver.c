#include "srf05.h"

#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>

uint32_t SystemCoreClock = 168000000u;
static uint32_t tick;
static TIM_TypeDef registers;
static TIM_HandleTypeDef timer = {.Instance = &registers, .Channel = HAL_TIM_ACTIVE_CHANNEL_3};
static GPIO_TypeDef trigger;

uint32_t HAL_GetTick(void) { return tick; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState level)
{
  assert(pin == 2u);
  port->level = level;
}

void TIM_CCxChannelCmd(TIM_TypeDef *tim, uint32_t channel, uint32_t enabled)
{
  tim->CCER = (tim->CCER & ~(1u << channel)) | (enabled << channel);
}

HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *tim, uint32_t channel)
{
  TIM_CCxChannelCmd(tim->Instance, channel, TIM_CCx_ENABLE);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_IC_Stop_IT(TIM_HandleTypeDef *tim, uint32_t channel)
{
  TIM_CCxChannelCmd(tim->Instance, channel, TIM_CCx_DISABLE);
  return HAL_OK;
}

uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *tim, uint32_t channel)
{
  assert(channel == TIM_CHANNEL_3);
  tim->Instance->SR &= ~TIM_FLAG_CC3;
  return tim->Instance->CCR3;
}

static void Start(uint32_t trigger_ms)
{
  tick = trigger_ms;
  registers = (TIM_TypeDef){.ARR = 19999u, .CCER = 1u}; /* Motor PWM on CH1. */
  const SRF05_Config_t config = {.timer = &timer, .captureChannel = TIM_CHANNEL_3,
      .triggerPort = &trigger, .triggerPin = 2u, .timer_tick_us = 1.0f};
  assert(SRF05_Init(config) == HAL_OK);
  assert(SRF05_StartMeasurement() == HAL_OK && trigger.level == GPIO_PIN_RESET);
}

static void Edge(uint32_t ms, uint32_t ccr, uint32_t flags)
{
  tick = ms;
  registers.CCR3 = ccr;
  registers.CNT = ccr + 5u;
  /* The HAL has cleared the original capture interrupt before the callback. */
  registers.SR = flags;
  HAL_TIM_IC_CaptureCallback(&timer);
  assert((registers.CCER & 1u) != 0u);
}

int main(void)
{
  float cm = -1.0f;
  uint32_t timestamp = 42u;

  Start(UINT32_MAX - 1u);
  Edge(UINT32_MAX, 19900u, 0u);
  assert(registers.polarity == TIM_INPUTCHANNELPOLARITY_FALLING);
  Edge(2u, 2800u, TIM_FLAG_UPDATE);
  assert(SRF05_ReadMeasurement(&cm, &timestamp) == HAL_OK);
  assert(fabsf(cm - 50.0f) < 0.001f && timestamp == 2u);
  assert(SRF05_StartMeasurement() == HAL_BUSY);

  Start(100u);
  Edge(101u, 1000u, 0u);
  Edge(104u, 3900u, TIM_FLAG_CC3);
  cm = -1.0f;
  timestamp = 42u;
  assert(SRF05_ReadMeasurement(&cm, &timestamp) == HAL_ERROR);
  assert(cm == -1.0f && timestamp == 42u);

  Start(200u);
  Edge(201u, 1000u, 0u);
  Edge(204u, 3900u, TIM_FLAG_CC3OF);
  assert(SRF05_ReadMeasurement(&cm, &timestamp) == HAL_ERROR);

  Start(300u);
  Edge(301u, 1000u, 0u);
  Edge(304u, 10000u, 0u);
  assert(SRF05_ReadMeasurement(&cm, &timestamp) == HAL_ERROR);
  assert(cm == -1.0f && timestamp == 42u);

  Start(400u);
  Edge(401u, 1000u, 0u);
  Edge(419u, 18400u, 0u);
  assert(SRF05_ReadMeasurement(&cm, &timestamp) == HAL_OK);
  assert(fabsf(cm - 300.0f) < 0.001f);
  puts("SRF05 accepts consistent pulses across timer rollover and rejects overwritten captures and timing mismatches.");
  return 0;
}
