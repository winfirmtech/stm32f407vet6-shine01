/* 최소 Modbus 슬레이브 (RTU: RS232·RS485, TCP: 502). 설명은 modbus_slave.h */
#include "modbus_slave.h"
#include "main.h"
#include "usart.h"
#include "lwip.h"
#include "lwip/tcp.h"
#include "board_io.h"
#include "machine.h"
#include <string.h>

#define SLAVE_ID          1U
#define REG_COUNT         0x0300U   /* 보유 레지스터 0x0000~0x02FF (HMI 주소표 전체) */
#define COIL_COUNT        16U
#define COIL_LINK_LAMP    15U       /* LED3 (PE15) */
#define REG_MAP_VERSION   0x0000U
#define REG_HEARTBEAT     0x0001U
#define REG_INPUTS        0x0006U   /* 입력 상태 (board_io.h) */
#define REG_OUTPUTS       0x0008U   /* 출력 상태 */
#define REG_ENCODER       0x0024U   /* 엔코더 위치: 0x24 상위, 0x25 하위 */
#define STATUS_END        0x0030U   /* 상태 영역 0x0000~0x002F: 보드가 채운다 */
#define REG_FW_VERSION    0x0014U   /* 펌웨어 버전: 0x0100 = 1.00 */
#define REG_RESET_CAUSE   0x0015U   /* 마지막 리셋 이유 비트 (modbus_slave.h) */
#define REG_UPTIME        0x0016U   /* 켜진 뒤 시간(초): 0x16 상위, 0x17 하위 */
#define REG_COMM_COUNTS   0x0018U   /* RS232 정상·오류, RS485 정상·오류, TCP 정상·오류 (0x18~0x1D) */
#define FW_VERSION        0x0100U
#define IO_MS             10U
#define MAP_VERSION       1U
#define HEARTBEAT_MS      100U
#define QUIET_OFF_MS      2000U     /* 이 시간 동안 요청이 없으면 LED3 를 끈다 */

#define FRAME_MAX         256U      /* RTU 한 프레임 최대 길이 */
#define REPLY_DELAY_MS    2U        /* 115200 에서 3.5 문자(0.3ms)보다 길게, 상대가 수신으로 바뀔 시간 */
#define TCP_PORT          502U
#define TCP_CONN_MAX      4U
#define TCP_BUF           (7U + 253U)

/* ---- 메모리 ---- */

static uint16_t regs[REG_COUNT];
static uint16_t coils;              /* 비트 n = 코일 n */
static uint32_t lastRequestTick;
static uint8_t heardOnce;

static void SetCoil(uint16_t n, uint8_t on)
{
  if (on) coils |= (uint16_t)(1U << n);
  else coils &= (uint16_t)~(1U << n);
  if (n == COIL_LINK_LAMP)
  {
    /* LED 는 Low 에서 켜진다 */
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
  }
}

/* 보드 입출력과 엔코더를 레지스터에 담는다 */
static void UpdateIo(void)
{
  regs[REG_INPUTS] = BoardIo_Inputs();
  regs[REG_OUTPUTS] = BoardIo_Outputs();
  uint32_t enc = (uint32_t)BoardIo_Encoder();
  regs[REG_ENCODER] = (uint16_t)(enc >> 16);
  regs[REG_ENCODER + 1U] = (uint16_t)enc;
}

/* 보드가 채우는 상태 영역: 터치가 써도 덮지 않는다 */
static uint8_t BoardOwned(uint16_t a)
{
  return (uint8_t)(a < STATUS_END);
}

static uint16_t Get16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static void Put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

static uint16_t Exception(const uint8_t *pdu, uint8_t code, uint8_t *out)
{
  out[0] = (uint8_t)(pdu[0] | 0x80U);
  out[1] = code;
  return 2U;
}

/* PDU(기능 코드부터) 하나를 처리하고 응답 PDU 길이를 돌려준다 */
static uint16_t HandlePdu(const uint8_t *pdu, uint16_t len, uint8_t *out)
{
  if (len < 1U) return 0U;
  lastRequestTick = HAL_GetTick();
  heardOnce = 1U;

  uint8_t fc = pdu[0];
  if (len < 5U) return Exception(pdu, 0x03U, out);
  uint16_t addr = Get16(&pdu[1]);
  uint16_t qty = Get16(&pdu[3]);

  switch (fc)
  {
    case 0x01: /* 코일 읽기 */
    {
      if (qty < 1U || qty > 2000U) return Exception(pdu, 0x03U, out);
      if ((uint32_t)addr + qty > COIL_COUNT) return Exception(pdu, 0x02U, out);
      uint8_t bytes = (uint8_t)((qty + 7U) / 8U);
      out[0] = fc;
      out[1] = bytes;
      memset(&out[2], 0, bytes);
      for (uint16_t i = 0; i < qty; i++)
      {
        if (coils & (1U << (addr + i))) out[2U + i / 8U] |= (uint8_t)(1U << (i % 8U));
      }
      return (uint16_t)(2U + bytes);
    }

    case 0x03: /* 보유 레지스터 읽기 */
    {
      if (qty < 1U || qty > 125U) return Exception(pdu, 0x03U, out);
      if ((uint32_t)addr + qty > REG_COUNT) return Exception(pdu, 0x02U, out);
      out[0] = fc;
      out[1] = (uint8_t)(qty * 2U);
      for (uint16_t i = 0; i < qty; i++) Put16(&out[2U + i * 2U], regs[addr + i]);
      return (uint16_t)(2U + qty * 2U);
    }

    case 0x05: /* 코일 하나 쓰기: FF00 = 켬, 0000 = 끔 */
    {
      if (qty != 0xFF00U && qty != 0x0000U) return Exception(pdu, 0x03U, out);
      if (addr >= COIL_COUNT) return Exception(pdu, 0x02U, out);
      SetCoil(addr, qty == 0xFF00U);
      memcpy(out, pdu, 5U);
      return 5U;
    }

    case 0x06: /* 레지스터 하나 쓰기 */
    {
      if (addr >= REG_COUNT) return Exception(pdu, 0x02U, out);
      if (!BoardOwned(addr)) regs[addr] = qty;   /* 보드가 쓰는 값은 덮지 않는다 */
      memcpy(out, pdu, 5U);
      return 5U;
    }

    case 0x0F: /* 코일 여러 개 쓰기 */
    {
      if (len < 6U) return Exception(pdu, 0x03U, out);
      uint8_t bytes = pdu[5];
      if (qty < 1U || qty > 1968U || bytes != (qty + 7U) / 8U || len < 6U + bytes) return Exception(pdu, 0x03U, out);
      if ((uint32_t)addr + qty > COIL_COUNT) return Exception(pdu, 0x02U, out);
      for (uint16_t i = 0; i < qty; i++) SetCoil((uint16_t)(addr + i), (pdu[6U + i / 8U] >> (i % 8U)) & 1U);
      memcpy(out, pdu, 5U);
      return 5U;
    }

    case 0x10: /* 레지스터 여러 개 쓰기 */
    {
      if (len < 6U) return Exception(pdu, 0x03U, out);
      uint8_t bytes = pdu[5];
      if (qty < 1U || qty > 123U || bytes != qty * 2U || len < 6U + bytes) return Exception(pdu, 0x03U, out);
      if ((uint32_t)addr + qty > REG_COUNT) return Exception(pdu, 0x02U, out);
      for (uint16_t i = 0; i < qty; i++)
      {
        uint16_t a = (uint16_t)(addr + i);
        if (!BoardOwned(a)) regs[a] = Get16(&pdu[6U + i * 2U]);
      }
      memcpy(out, pdu, 5U);
      return 5U;
    }

    default:
      return Exception(pdu, 0x01U, out);
  }
}

/* ---- RTU (RS232, RS485) ---- */

typedef struct
{
  UART_HandleTypeDef *uart;
  GPIO_TypeDef *dePort;         /* RS232 는 NULL */
  uint16_t dePin;
  volatile uint16_t rxLen;      /* 0 이면 받은 프레임 없음 */
  volatile uint32_t rxTick;
  uint16_t okCount;             /* 답한 요청 수 (65535 다음은 0) */
  uint16_t errCount;            /* 짧거나 CRC 가 틀린 프레임, 수신 오류 */
  uint8_t rx[FRAME_MAX];
  uint8_t tx[FRAME_MAX];
} SerialLink;

static SerialLink rs232 = { .uart = &huart1 };
static SerialLink rs485 = { .uart = &huart2, .dePort = RS485_DE_GPIO_Port, .dePin = RS485_DE_Pin };

static uint16_t Crc16(const uint8_t *p, uint16_t len)
{
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0; i < len; i++)
  {
    crc ^= p[i];
    for (uint8_t b = 0; b < 8U; b++) crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
  }
  return crc;
}

static SerialLink *FindLink(const UART_HandleTypeDef *uart)
{
  return (uart == rs232.uart) ? &rs232 : (uart == rs485.uart) ? &rs485 : NULL;
}

/* 프레임 끝(IDLE) 또는 버퍼가 다 찼을 때 (인터럽트) */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  SerialLink *s = FindLink(huart);
  if (s != NULL)
  {
    s->rxTick = HAL_GetTick();
    s->rxLen = Size;
  }
}

/* 수신 오류(잡음, 프레이밍, 넘침): 세고 다시 받는다 (인터럽트) */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  SerialLink *s = FindLink(huart);
  if (s != NULL) s->errCount++;
}

/* 마지막 정지 비트까지 나간 뒤 호출된다 (인터럽트) */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  SerialLink *s = FindLink(huart);
  if (s != NULL && s->dePort != NULL)
  {
    HAL_GPIO_WritePin(s->dePort, s->dePin, GPIO_PIN_RESET);
  }
}

static void SerialProcess(SerialLink *s)
{
  if (s->uart->gState != HAL_UART_STATE_READY)
  {
    return; /* 보내는 중 */
  }

  /* 수신이 멈춰 있고 처리할 프레임도 없으면 다시 시작한다 (처음, 응답 뒤, 수신 오류 뒤).
     RxState 를 rxLen 보다 먼저 읽어야 그 사이에 끝난 프레임을 잃지 않는다 */
  if (s->uart->RxState == HAL_UART_STATE_READY && s->rxLen == 0U)
  {
    if (HAL_UARTEx_ReceiveToIdle_DMA(s->uart, s->rx, FRAME_MAX) == HAL_OK)
    {
      __HAL_DMA_DISABLE_IT(s->uart->hdmarx, DMA_IT_HT); /* 절반 수신 알림은 쓰지 않는다 */
    }
    return;
  }

  uint16_t len = s->rxLen;
  if (len == 0U || (HAL_GetTick() - s->rxTick) < REPLY_DELAY_MS)
  {
    return;
  }

  /* 국번 + PDU + CRC. 다른 국번이나 CRC 가 틀린 프레임은 답하지 않는다 */
  uint16_t out = 0U;
  uint8_t id = s->rx[0];
  if (len < 4U || ((id == SLAVE_ID || id == 0U) && Crc16(s->rx, len) != 0U))
  {
    s->errCount++;               /* 다른 국번으로 가는 프레임은 오류가 아니다 (RS485 여러 대) */
  }
  else if (id == SLAVE_ID || id == 0U)
  {
    s->okCount++;
    uint16_t n = HandlePdu(&s->rx[1], (uint16_t)(len - 3U), &s->tx[1]);
    HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    if (id == SLAVE_ID && n > 0U)  /* 0(전체 방송)은 답하지 않는다 */
    {
      s->tx[0] = SLAVE_ID;
      uint16_t crc = Crc16(s->tx, (uint16_t)(n + 1U));
      s->tx[n + 1U] = (uint8_t)crc;          /* CRC 는 낮은 바이트 먼저 */
      s->tx[n + 2U] = (uint8_t)(crc >> 8);
      out = (uint16_t)(n + 3U);
    }
  }
  s->rxLen = 0U;
  if (out == 0U)
  {
    return;
  }

  if (s->dePort != NULL)
  {
    HAL_GPIO_WritePin(s->dePort, s->dePin, GPIO_PIN_SET);
  }
  if (HAL_UART_Transmit_IT(s->uart, s->tx, out) != HAL_OK && s->dePort != NULL)
  {
    HAL_GPIO_WritePin(s->dePort, s->dePin, GPIO_PIN_RESET);
  }
}

/* ---- TCP (502) ---- */

typedef struct
{
  struct tcp_pcb *pcb;          /* NULL 이면 빈 자리 */
  uint16_t len;
  uint8_t buf[TCP_BUF];
} TcpConn;

static TcpConn conns[TCP_CONN_MAX];
static uint16_t tcpOk, tcpErr;

static void TcpClose(TcpConn *c, struct tcp_pcb *pcb)
{
  tcp_arg(pcb, NULL);
  tcp_recv(pcb, NULL);
  tcp_err(pcb, NULL);
  if (c != NULL) c->pcb = NULL;
  if (tcp_close(pcb) != ERR_OK) tcp_abort(pcb);
}

/* 쌓인 데이터에서 MBAP(7바이트) + PDU 를 하나씩 꺼내 답한다 */
static err_t TcpHandle(TcpConn *c)
{
  uint8_t reply[7U + 253U];
  while (c->len >= 7U)
  {
    uint16_t length = Get16(&c->buf[4]);          /* 국번 + PDU 길이 */
    if (Get16(&c->buf[2]) != 0U || length < 2U || length > 254U)
    {
      tcpErr++;
      return ERR_VAL;                             /* Modbus 가 아니다: 연결을 끊는다 */
    }
    uint16_t total = (uint16_t)(6U + length);
    if (c->len < total) break;                    /* 아직 다 오지 않았다 */

    uint16_t n = HandlePdu(&c->buf[7], (uint16_t)(length - 1U), &reply[7]);
    tcpOk++;
    if (n > 0U)
    {
      memcpy(reply, c->buf, 4U);                  /* 거래 번호, 프로토콜 */
      Put16(&reply[4], (uint16_t)(n + 1U));
      reply[6] = c->buf[6];                       /* 국번은 받은 그대로 */
      if (tcp_write(c->pcb, reply, (uint16_t)(7U + n), TCP_WRITE_FLAG_COPY) != ERR_OK) return ERR_MEM;
    }
    memmove(c->buf, &c->buf[total], (size_t)(c->len - total));
    c->len = (uint16_t)(c->len - total);
  }
  tcp_output(c->pcb);
  return ERR_OK;
}

static err_t TcpRecv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
  TcpConn *c = (TcpConn *)arg;
  LWIP_UNUSED_ARG(err);

  if (p == NULL || c == NULL) /* 상대가 연결을 닫음 */
  {
    if (p != NULL) pbuf_free(p);
    TcpClose(c, pcb);
    return ERR_OK;
  }

  uint16_t room = (uint16_t)(TCP_BUF - c->len);
  if (p->tot_len > room)
  {
    pbuf_free(p);
    TcpClose(c, pcb);
    return ERR_OK;
  }
  pbuf_copy_partial(p, &c->buf[c->len], p->tot_len, 0);
  c->len = (uint16_t)(c->len + p->tot_len);
  tcp_recved(pcb, p->tot_len);
  pbuf_free(p);

  if (TcpHandle(c) != ERR_OK)
  {
    tcp_abort(pcb);
    c->pcb = NULL;
    return ERR_ABRT;
  }
  return ERR_OK;
}

static void TcpError(void *arg, err_t err)
{
  LWIP_UNUSED_ARG(err);
  TcpConn *c = (TcpConn *)arg;
  if (c != NULL) c->pcb = NULL;   /* lwIP 가 이미 pcb 를 풀었다 */
}

static err_t TcpAccept(void *arg, struct tcp_pcb *pcb, err_t err)
{
  LWIP_UNUSED_ARG(arg);
  if (err != ERR_OK || pcb == NULL)
  {
    return ERR_VAL;
  }
  TcpConn *c = NULL;
  for (uint8_t i = 0; i < TCP_CONN_MAX; i++)
  {
    if (conns[i].pcb == NULL) { c = &conns[i]; break; }
  }
  if (c == NULL)
  {
    tcp_abort(pcb);               /* 자리가 없다 */
    return ERR_ABRT;
  }
  c->pcb = pcb;
  c->len = 0U;
  tcp_arg(pcb, c);
  tcp_recv(pcb, TcpRecv);
  tcp_err(pcb, TcpError);
  return ERR_OK;
}

/* ---- 시작과 주기 ---- */

/* 마지막 리셋 이유 (RCC_CSR). 읽은 뒤 지워 다음 리셋을 새로 본다 */
static uint16_t ReadResetCause(void)
{
  uint32_t csr = RCC->CSR;
  uint16_t bits = 0U;
  if (csr & RCC_CSR_PORRSTF)  bits |= 1U << 0;   /* 전원 켜짐 */
  if (csr & RCC_CSR_PINRSTF)  bits |= 1U << 1;   /* 리셋 핀 (버튼, 디버거) */
  if (csr & RCC_CSR_SFTRSTF)  bits |= 1U << 2;   /* 소프트웨어 */
  if (csr & RCC_CSR_IWDGRSTF) bits |= 1U << 3;   /* 독립 워치독 */
  if (csr & RCC_CSR_WWDGRSTF) bits |= 1U << 4;   /* 창 워치독 */
  if (csr & RCC_CSR_LPWRRSTF) bits |= 1U << 5;   /* 저전력 */
  if (csr & RCC_CSR_BORRSTF)  bits |= 1U << 6;   /* 저전압 */
  RCC->CSR |= RCC_CSR_RMVF;
  return bits;
}

/* 점검 값: 버전, 켜진 시간, 포트별 통신 수 */
static void UpdateDiag(uint32_t now)
{
  uint32_t up = now / 1000U;
  regs[REG_UPTIME] = (uint16_t)(up >> 16);
  regs[REG_UPTIME + 1U] = (uint16_t)up;
  regs[REG_COMM_COUNTS + 0U] = rs232.okCount;
  regs[REG_COMM_COUNTS + 1U] = rs232.errCount;
  regs[REG_COMM_COUNTS + 2U] = rs485.okCount;
  regs[REG_COMM_COUNTS + 3U] = rs485.errCount;
  regs[REG_COMM_COUNTS + 4U] = tcpOk;
  regs[REG_COMM_COUNTS + 5U] = tcpErr;
}

void ModbusSlave_Init(void)
{
  regs[REG_MAP_VERSION] = MAP_VERSION;
  regs[REG_FW_VERSION] = FW_VERSION;
  regs[REG_RESET_CAUSE] = ReadResetCause();
  BoardIo_Init();
  UpdateIo();
  SetCoil(COIL_LINK_LAMP, 0U);

  struct tcp_pcb *pcb = tcp_new();
  if (pcb == NULL || tcp_bind(pcb, IP_ADDR_ANY, TCP_PORT) != ERR_OK)
  {
    Error_Handler();
  }
  pcb = tcp_listen(pcb);
  if (pcb == NULL)
  {
    Error_Handler();
  }
  tcp_accept(pcb, TcpAccept);
}

void ModbusSlave_Process(void)
{
  static uint32_t blinkTick, beatTick, ioTick;

  SerialProcess(&rs232);
  SerialProcess(&rs485);

  uint32_t now = HAL_GetTick();
  if (now - beatTick >= HEARTBEAT_MS)
  {
    beatTick = now;
    regs[REG_HEARTBEAT]++;          /* 65535 다음은 0 */
  }
  if (now - ioTick >= IO_MS)
  {
    ioTick = now;
    UpdateIo();
    Machine_Process(regs);
    UpdateDiag(now);
  }
  if (now - blinkTick >= 500U)
  {
    blinkTick = now;
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
  }
  if (heardOnce && (coils & (1U << COIL_LINK_LAMP)) && now - lastRequestTick >= QUIET_OFF_MS)
  {
    SetCoil(COIL_LINK_LAMP, 0U);    /* 터치가 2초 동안 조용하다: 연결 표시를 끈다 */
  }
}
