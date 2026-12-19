/* 보드 입출력: 이더넷(RMII)과 겹치지 않게 다시 배치한 핀 (.ioc 에도 같은 배치)
 *
 *  입력 (풀업, 가정: Low = 켜짐 — 센서가 GND 로 당긴다)
 *    모두 포트 D 에 모음:
 *    PD8  START         PD9  SERVO_ALARM   PD10 SERVO_READY   PD11 IN_POSITION
 *    PD12 PRINT_DONE    PD13 CLAMP_OK      PD14 SAFETY_OK     PD15 MARK_SENSOR
 *    (PC8~PC12, PD2 는 보드의 SD카드(SDIO) 자리라 쓰지 않는다)
 *  출력 (POSITIVE 방식: High = 켜짐. 켜질 때 모두 Low(꺼짐)로 정한 뒤 출력으로 바꾼다. 켜는 것은 지금 출력 점검뿐: machine.c)
 *    리셋 중에는 핀이 떠 있으므로 회로에 풀다운 저항(10k)을 둔다
 *    PE0, PE1, PE4, PE5, PE7, PE8 에 모음 (장비 신호 PE0~PE1, 서보 신호 PE4, PE5, PE7, PE8. PE2, PE3, PE6, PE9~PE12 는 보드의 다른 곳에서 씀):
 *    PE0  CLAMP   PE1  PRINT_START   PE4  DIR   PE5  PULSE (TIM9_CH1, AF3)   PE7  ALARM_RESET   PE8  SERVO_ON
 *    펄스는 TIM9 (APB2 168 MHz, 16비트): 이전 설계의 TIM1 설정(PSC 15, ARR 999)을 그대로 옮기면 10.5 kHz
 *  엔코더 (TIM2 엔코더 모드, 32비트, A/B 4체배, 풀업)
 *    PA0  ENCODER_A (TIM2_CH1)   PB3  ENCODER_B (TIM2_CH2)  — PA1 은 이더넷 기준 클록이라 B 를 PB3 으로 옮김
 *    HMI 엔코더 위치(보유 레지스터 0x24 상위, 0x25 하위)로 보낸다
 *  디버그는 SWD 만 쓴다 (PB3 을 엔코더에 쓰므로 SWO 없음)
 *
 *  HMI 입력 상태 워드(보유 레지스터 6)의 비트
 *    1 시작/정지 = START, 8 서보 알람 = SERVO_ALARM  (SHINE 에도 있는 항목)
 *    9 SERVO_READY, 10 IN_POSITION, 11 PRINT_DONE, 12 CLAMP_OK, 13 SAFETY_OK, 14 MARK_SENSOR  (이 보드에만 있는 항목, HMI 입출력 화면에 보임)
 *    나머지(원점, 발판, 비상정지, 상승/하강, 좌/우 감지)는 핀이 없어 0
 *  HMI 출력 상태 워드(보유 레지스터 8)의 비트: 핀에 실제로 내보내는 값
 *    0 펄스 = PE5, 1 방향 = PE4, 3 알람클리어 = PE7, 4 서보 ON = PE8, 10 제품고정 = PE0, 11 인쇄 시작 = PE1
 */
#ifndef BOARD_IO_H
#define BOARD_IO_H

#include <stdint.h>

void BoardIo_Init(void);
uint16_t BoardIo_Inputs(void);   /* HMI 입력 상태 워드 */
uint16_t BoardIo_Outputs(void);  /* HMI 출력 상태 워드 */
int32_t BoardIo_Encoder(void);    /* 엔코더 위치 (펄스, 4체배). 켜질 때 0 */
/* 출력 점검: HMI 출력 상태 워드의 비트 하나만 켠다 (0 이나 보드에 없는 비트, 두 개 이상이면 모두 끔).
   펄스(bit 0)는 TIM9_CH1 로 1 kHz 시험 펄스 */
void BoardIo_TestOutput(uint16_t bits);

#endif
