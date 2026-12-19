/* 보드 입출력. 핀 배치와 비트 뜻은 board_io.h */
#include "board_io.h"
#include "main.h"

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  uint8_t bit;      /* HMI 입력 또는 출력 상태 워드의 비트 */
} IoPin;

static const IoPin inputs[] =
{
  /* 입력은 모두 PD8~PD15 에 화면 순서대로 모은다 (회로 설계가 쉽게) */
  { GPIOD, GPIO_PIN_8,  1U  },  /* START       → 시작/정지 */
  { GPIOD, GPIO_PIN_9,  8U  },  /* SERVO_ALARM → 서보 알람 */
  { GPIOD, GPIO_PIN_10, 9U  },  /* SERVO_READY */
  { GPIOD, GPIO_PIN_11, 10U },  /* IN_POSITION */
  { GPIOD, GPIO_PIN_12, 11U },  /* PRINT_DONE */
  { GPIOD, GPIO_PIN_13, 12U },  /* CLAMP_OK */
  { GPIOD, GPIO_PIN_14, 13U },  /* SAFETY_OK */
  { GPIOD, GPIO_PIN_15, 14U },  /* MARK_SENSOR */
};

#define INPUT_COUNT (sizeof(inputs) / sizeof(inputs[0]))

/* 출력: POSITIVE 방식 (High = 켜짐). bit = HMI 출력 상태 워드의 비트 */
static const IoPin outputs[] =
{
  { GPIOE, GPIO_PIN_0, 10U },  /* CLAMP       → 제품고정 */
  { GPIOE, GPIO_PIN_1, 11U },  /* PRINT_START → 인쇄 시작 */
  { GPIOE, GPIO_PIN_4, 1U  },  /* DIR         → 방향 */
  { GPIOE, GPIO_PIN_5, 0U  },  /* PULSE       → 펄스 (나중에 TIM9_CH1 로 바꾼다) */
  { GPIOE, GPIO_PIN_7, 3U  },  /* ALARM_RESET → 알람클리어 */
  { GPIOE, GPIO_PIN_8, 4U  },  /* SERVO_ON    → 서보 ON */
};

#define OUTPUT_COUNT (sizeof(outputs) / sizeof(outputs[0]))

/* 출력 6개를 먼저 Low(꺼짐)로 정한 뒤 출력으로 바꾼다: 바꾸는 순간에도 켜지지 않는다 */
static void OutputInit(void)
{
  __HAL_RCC_GPIOE_CLK_ENABLE();

  GPIO_InitTypeDef init = {0};
  init.Mode = GPIO_MODE_OUTPUT_PP;
  init.Pull = GPIO_NOPULL;           /* 리셋 중에는 핀이 떠 있다: 회로의 풀다운 저항이 꺼진 상태를 잡는다 */
  init.Speed = GPIO_SPEED_FREQ_LOW;
  for (uint32_t i = 0; i < OUTPUT_COUNT; i++)
  {
    HAL_GPIO_WritePin(outputs[i].port, outputs[i].pin, GPIO_PIN_RESET);
    init.Pin = outputs[i].pin;
    HAL_GPIO_Init(outputs[i].port, &init);
  }
}

/* TIM2 엔코더 모드: PA0 = CH1 (A), PB3 = CH2 (B), 두 에지 모두 셈(4체배), 32비트 */
static void EncoderInit(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();

  GPIO_InitTypeDef init = {0};
  init.Mode = GPIO_MODE_AF_PP;
  init.Pull = GPIO_PULLUP;
  init.Speed = GPIO_SPEED_FREQ_HIGH;
  init.Alternate = GPIO_AF1_TIM2;
  init.Pin = GPIO_PIN_0;
  HAL_GPIO_Init(GPIOA, &init);
  init.Pin = GPIO_PIN_3;
  HAL_GPIO_Init(GPIOB, &init);

  TIM2->CR1 = 0U;
  TIM2->PSC = 0U;
  TIM2->ARR = 0xFFFFFFFFU;
  TIM2->CCMR1 = (1U << TIM_CCMR1_CC1S_Pos) | (1U << TIM_CCMR1_CC2S_Pos)          /* TI1, TI2 입력 */
              | (3U << TIM_CCMR1_IC1F_Pos) | (3U << TIM_CCMR1_IC2F_Pos);        /* 잡음 거르기: 8 클록 */
  TIM2->CCER = 0U;                                                                /* 반전 없음 */
  TIM2->SMCR = 3U << TIM_SMCR_SMS_Pos;                                            /* 엔코더 모드 3 */
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CNT = 0U;
  TIM2->CR1 = TIM_CR1_CEN;
}

void BoardIo_Init(void)
{
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  GPIO_InitTypeDef init = {0};
  init.Mode = GPIO_MODE_INPUT;
  init.Pull = GPIO_PULLUP;
  init.Speed = GPIO_SPEED_FREQ_LOW;
  for (uint32_t i = 0; i < INPUT_COUNT; i++)
  {
    init.Pin = inputs[i].pin;
    HAL_GPIO_Init(inputs[i].port, &init);
  }
  OutputInit();
  EncoderInit();
}

uint16_t BoardIo_Inputs(void)
{
  uint16_t word = 0U;
  for (uint32_t i = 0; i < INPUT_COUNT; i++)
  {
    if (HAL_GPIO_ReadPin(inputs[i].port, inputs[i].pin) == GPIO_PIN_RESET)   /* Low = 켜짐 */
    {
      word |= (uint16_t)(1U << inputs[i].bit);
    }
  }
  return word;
}

int32_t BoardIo_Encoder(void)
{
  return (int32_t)TIM2->CNT;
}

/* 핀에 실제로 내보내는 값 (ODR). 지금은 켜는 명령이 없어 모두 0 */
uint16_t BoardIo_Outputs(void)
{
  uint16_t word = 0U;
  for (uint32_t i = 0; i < OUTPUT_COUNT; i++)
  {
    if ((outputs[i].port->ODR & outputs[i].pin) != 0U)   /* High = 켜짐 */
    {
      word |= (uint16_t)(1U << outputs[i].bit);
    }
  }
  return word;
}
