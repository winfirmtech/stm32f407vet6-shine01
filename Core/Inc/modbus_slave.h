/* 터치(HMI)와 통신하는 최소 Modbus 슬레이브: 국번 1
 *  - RS232 (USART1), RS485 (USART2): Modbus RTU, 115200 8N1
 *  - ETHERNET: Modbus TCP, 포트 502
 *  - 보유 레지스터 0x0000~0x02FF: 0 = 주소표 버전(1), 1 = 생존 카운터(0.1초마다 +1), 6 = 입력 상태, 8 = 출력 상태, 0x24~0x25 = 엔코더 위치 (board_io.h)
 *    상태 영역 0x0000~0x002F 는 보드가 채우며 터치가 써도 덮지 않는다. 명령(0x0100~)과 설정(0x0200~)은 machine.c 가 처리
 *  - 코일 0~15: 코일 15 = LED3 (PE15, 연결 표시). 2초 동안 Modbus 요청이 없으면 끈다
 *  - LED1: 0.5초마다 깜박임(동작 중), LED2: 시리얼 요청을 처리할 때마다 바뀜
 * 인쇄 동작은 아직 없다: 장비 상태는 준비 안 됨(0). 수량·설정 명령만 처리한다 (machine.c)
 */
#ifndef MODBUS_SLAVE_H
#define MODBUS_SLAVE_H

void ModbusSlave_Init(void);     /* MX_LWIP_Init() 다음에 한 번 */
void ModbusSlave_Process(void);  /* while(1) 에서 계속 */

#endif
