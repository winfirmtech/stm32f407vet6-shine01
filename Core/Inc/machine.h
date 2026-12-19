/* 장비 상태와 HMI 명령·설정 처리. 자세한 규칙은 machine.c 맨 위 */
#ifndef MACHINE_H
#define MACHINE_H

#include <stdint.h>

/* 10 ms 마다 부른다. regs = Modbus 보유 레지스터 전체 (0x0000~0x02FF) */
void Machine_Process(uint16_t *regs);

#endif
