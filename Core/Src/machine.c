/* 장비 상태와 HMI 명령·설정 처리 (HMI 주소표와 같은 번호, HMI 의 모의 장치와 같은 규칙)
 *
 *  지금 하는 것 (장비를 움직이지 않는 것만):
 *    - 명령 번호(0x0103)가 바뀌면 다음 주기에 한 번만 처리하고 처리한 번호(0x0010)와 결과(0x0011)를 낸다
 *    - 설정 적용(9): 값을 검사해 맞으면 보관하고 적용된 설정 번호(0x000F)를 낸다. 틀리면 그 주소(0x0012)
 *    - 수량 복원(8), 현재/전체 수량·개당 시간 지우기(2, 3, 4)
 *    - 시작 정보(0x0013): 수량 복원 필요 bit0, 설정 필요 bit1
 *    - 출력 점검(0x010A 켤 출력 비트, 0x010B 누름 유지 카운터): 준비 안 됨이나 수동일 때만, 카운터가 0.3초 안에 바뀌는 동안만
 *      그 출력 하나를 켠다. 끊기면 끈다
 *  아직 하지 않는 것: 해제(1), 자동(5), 수동(6), 원점(7) → 결과 1 (지금은 안 됨). 장비 상태는 준비 안 됨(0)
 */
#include "machine.h"
#include "board_io.h"
#include "main.h"

/* 상태 (보드 → HMI) */
#define R_STATE           0x0002U
#define R_PRINT_STEP      0x0003U
#define R_ALARM           0x0004U
#define R_COUNT_NOW       0x000AU   /* 2워드, 앞 주소가 상위 */
#define R_COUNT_TOTAL     0x000CU
#define R_SEC_PER_EA      0x000EU
#define R_APPLIED_NO      0x000FU
#define R_DONE_SEQ        0x0010U
#define R_RESULT          0x0011U
#define R_BAD_ADDRESS     0x0012U
#define R_START_INFO      0x0013U

/* 명령 (HMI → 보드) */
#define R_CMD_CODE        0x0101U
#define R_CMD_SEQ         0x0103U
#define R_RESTORE_NOW     0x0106U
#define R_RESTORE_TOTAL   0x0108U

/* 설정 (HMI → 보드) */
#define R_CONFIG_NO       0x0200U
#define R_CLAMP_DELAY     0x0201U
#define R_PRINT_AFTER     0x0206U
#define R_TIME_LIMIT      0x0207U
#define R_OPTIONS         0x0208U
#define R_AIR_TIMING      0x0209U
#define R_COUNTER_TARGET  0x020AU
#define R_ORIGIN_SPEED    0x0240U
#define R_MOVE_POSITION   0x0242U
#define R_MOVE_SPEED      0x0244U
#define R_PULSE_PER_TURN  0x0246U
#define R_MAX_TURNS       0x0248U
#define R_ACCEL_MS        0x0249U
#define CONFIG_END        0x0250U   /* 보관할 설정 범위: 0x0200~0x024F */

#define CMD_RELEASE        1U
#define CMD_CLEAR_NOW      2U
#define CMD_CLEAR_TOTAL    3U
#define CMD_CLEAR_SEC      4U
#define CMD_AUTO           5U
#define CMD_MANUAL         6U
#define CMD_HOME           7U
#define CMD_RESTORE        8U
#define CMD_APPLY_CONFIG   9U

#define RESULT_OK          0U
#define RESULT_NOT_NOW     1U
#define RESULT_OUT_OF_RANGE 2U
#define RESULT_UNKNOWN     3U

#define STATE_NOT_READY    0U
#define STATE_MANUAL       7U

#define R_OUT_TEST         0x010AU
#define R_OUT_TEST_HOLD    0x010BU
#define OUT_TEST_HOLD_MS   300U

static uint16_t config[CONFIG_END - R_CONFIG_NO];   /* 적용된 설정 (나중에 인쇄 동작이 읽는다) */
static uint32_t countNow, countTotal;
static uint16_t secPerEa, appliedNo, result, badAddress, doneSeq;
static uint16_t lastSeq, pendingSeq;
static uint8_t needCounter = 1U, needConfig = 1U;
static uint16_t lastTestHold;
static uint32_t testAt;
static uint8_t testSeen;

static int32_t Get32(const uint16_t *regs, uint16_t a) { return (int32_t)(((uint32_t)regs[a] << 16) | regs[a + 1U]); }
static void Put32(uint16_t *regs, uint16_t a, uint32_t v) { regs[a] = (uint16_t)(v >> 16); regs[a + 1U] = (uint16_t)v; }

/* 틀린 값의 주소, 모두 맞으면 0 (HMI 모의 장치의 FindInvalid 와 같은 범위) */
static uint16_t FindInvalid(const uint16_t *regs)
{
  for (uint16_t a = R_CLAMP_DELAY; a <= R_PRINT_AFTER; a++) if (regs[a] > 600U) return a;
  if (regs[R_TIME_LIMIT] < 5U || regs[R_TIME_LIMIT] > 600U) return R_TIME_LIMIT;
  if (regs[R_OPTIONS] > 0x7FU) return R_OPTIONS;
  if (regs[R_AIR_TIMING] > 1U) return R_AIR_TIMING;
  int32_t target = Get32(regs, R_COUNTER_TARGET);
  if (target < 1 || target > 999999) return R_COUNTER_TARGET;
  int32_t origin = Get32(regs, R_ORIGIN_SPEED);
  if (origin < 1 || origin > 100000) return R_ORIGIN_SPEED;
  int32_t turn = Get32(regs, R_PULSE_PER_TURN);
  if (turn < 0 || turn > 10000000) return R_PULSE_PER_TURN;
  int32_t pos = Get32(regs, R_MOVE_POSITION);
  if (pos < 0 || (turn > 0 && pos > turn)) return R_MOVE_POSITION;
  int32_t speed = Get32(regs, R_MOVE_SPEED);
  if (speed < 1 || speed > 100000) return R_MOVE_SPEED;
  if (regs[R_MAX_TURNS] < 1U || regs[R_MAX_TURNS] > 10U) return R_MAX_TURNS;
  if (regs[R_ACCEL_MS] < 10U || regs[R_ACCEL_MS] > 2000U) return R_ACCEL_MS;
  return 0U;
}

static void Apply(const uint16_t *regs)
{
  badAddress = FindInvalid(regs);
  if (badAddress != 0U) { result = RESULT_OUT_OF_RANGE; return; }
  for (uint16_t a = R_CONFIG_NO; a < CONFIG_END; a++) config[a - R_CONFIG_NO] = regs[a];
  appliedNo = regs[R_CONFIG_NO];
  needConfig = 0U;
}

static void Execute(const uint16_t *regs, uint16_t code)
{
  result = RESULT_OK;
  switch (code)
  {
    case CMD_CLEAR_NOW:   countNow = 0U; break;
    case CMD_CLEAR_TOTAL: countTotal = 0U; break;
    case CMD_CLEAR_SEC:   secPerEa = 0U; break;
    case CMD_RESTORE:
      if (needCounter)
      {
        countNow = (uint32_t)Get32(regs, R_RESTORE_NOW);
        countTotal = (uint32_t)Get32(regs, R_RESTORE_TOTAL);
        needCounter = 0U;
      }
      else result = RESULT_NOT_NOW;
      break;
    case CMD_APPLY_CONFIG: Apply(regs); break;
    case CMD_RELEASE:
    case CMD_AUTO:
    case CMD_MANUAL:
    case CMD_HOME:
      result = RESULT_NOT_NOW;   /* 장비 상태를 바꾸는 명령은 인쇄 동작을 만들 때 넣는다 */
      break;
    default: result = RESULT_UNKNOWN; break;
  }
}

void Machine_Process(uint16_t *regs)
{
  /* 번호를 본 다음 주기에 처리한다: 이어 쓰는 값까지 모두 들어온 뒤다 */
  uint16_t seq = regs[R_CMD_SEQ];
  if (seq != lastSeq)
  {
    if (seq == pendingSeq)
    {
      lastSeq = seq;
      Execute(regs, regs[R_CMD_CODE]);
      doneSeq = seq;
    }
    pendingSeq = seq;
  }

  regs[R_STATE] = STATE_NOT_READY;

  /* 출력 점검: HMI 가 누름 유지 카운터를 계속 바꾸는 동안만 켠다 */
  uint32_t now = HAL_GetTick();
  if (regs[R_OUT_TEST_HOLD] != lastTestHold)
  {
    lastTestHold = regs[R_OUT_TEST_HOLD];
    testAt = now;
    testSeen = 1U;
  }
  uint8_t alive = testSeen && (now - testAt) < OUT_TEST_HOLD_MS;
  uint8_t allowed = regs[R_STATE] == STATE_NOT_READY || regs[R_STATE] == STATE_MANUAL;
  BoardIo_TestOutput(alive && allowed ? regs[R_OUT_TEST] : 0U);

  regs[R_PRINT_STEP] = 0U;
  regs[R_ALARM] = 0U;
  Put32(regs, R_COUNT_NOW, countNow);
  Put32(regs, R_COUNT_TOTAL, countTotal);
  regs[R_SEC_PER_EA] = secPerEa;
  regs[R_APPLIED_NO] = appliedNo;
  regs[R_DONE_SEQ] = doneSeq;
  regs[R_RESULT] = result;
  regs[R_BAD_ADDRESS] = badAddress;
  regs[R_START_INFO] = (uint16_t)((needCounter ? 1U : 0U) | (needConfig ? 2U : 0U));
}
