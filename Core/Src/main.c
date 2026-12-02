/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (Standalone Self-Balancing - Self-Contained)
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "board_config.h"
#include "icm20602.h"
#include "motor.h"
#include "balance_controller.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
UART_HandleTypeDef hlpuart1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
static ICM20602_t imu;
static Motor_System_t motor_sys;
static BalanceController_t controller;
static uint32_t last_cycles = 0;
static float last_exec_us = 0.0f;
static float max_exec_us = 0.0f;
static float min_period_us = 0.0f;
static float max_period_us = 0.0f;
static float last_imu_us = 0.0f;
static float max_imu_us = 0.0f;
static float last_ppo_us = 0.0f;
static uint32_t loop_exec_over_5ms_count = 0U;
static uint32_t loop_period_over_5500_count = 0U;
static uint32_t loop_total_count = 0U;
static bool user_disarmed = false;
static uint32_t last_imu_retry_ms = 0U;

/* TIM6 200 Hz tick & watchdog shared with TIM6_DAC_IRQHandler */
static volatile uint8_t tim6_pending = 0U;
static volatile uint32_t last_control_ms = 0U;
static volatile bool watchdog_armed = false;
static volatile bool deadline_fault = false;

/* Bộ đệm vòng độc lập cho từng kênh USART2 & LPUART1 (IT RX/TX không chặn vòng 200 Hz) */
#define UART_RX_RING_SIZE 128U
#define UART_TX_RING_SIZE 2048U
#define UART_RX_LINE_SIZE 64U
typedef struct
{
  UART_HandleTypeDef *huart;
  uint8_t rx_byte;
  volatile uint8_t rx_ring[UART_RX_RING_SIZE];
  volatile uint8_t rx_head;
  volatile uint8_t rx_tail;
  char rx_line[UART_RX_LINE_SIZE];
  uint8_t rx_idx;
  uint8_t tx_ring[UART_TX_RING_SIZE];
  volatile uint16_t tx_head;
  volatile uint16_t tx_tail;
  volatile uint16_t tx_chunk_len;
  volatile bool tx_busy;
} UartChannel_t;

static UartChannel_t u2_ch = { .huart = &huart2 };
static UartChannel_t lp_ch = { .huart = &hlpuart1 };
static volatile bool uart_estop_requested = false;

/* Chế độ đo PWM thủ công qua UART (đo deadband & đặc tuyến hai bánh) */
#define MANUAL_TEST_TIMEOUT_MS 15000U
static bool manual_test_active = false;
static uint32_t manual_start_ms = 0U;
static uint32_t manual_last_cmd_ms = 0U;
static uint32_t manual_last_log_ms = 0U;
static int16_t manual_req_left = 0;
static int16_t manual_req_right = 0;
static int32_t manual_prev_enc_left = 0;
static int32_t manual_prev_enc_right = 0;

/* Bộ đệm RAM ghi mẫu chẩn đoán rung 200 Hz (CAP / DUMP) */
#define CAP_SAMPLE_COUNT 200U
typedef struct
{
  uint32_t dt_cycles;
  float    th_deg;
  float    g_raw_dps;
  float    g_lpf_dps;
  float    x_m;
  float    pwm_cmd;
  int16_t  pwm_drv_l;
  int16_t  pwm_drv_r;
  uint8_t  imu_fresh;
} CapSample_t;

static CapSample_t cap_buf[CAP_SAMPLE_COUNT];
static uint32_t cap_start_cycles = 0U;
static uint16_t cap_count = 0U;
static bool cap_active = false;
static bool cap_ready = false;
static bool cap_done_notify = false;
static uint8_t cap_ctrl_mode = 0U;
static float cap_nominal_deg = 0.0f;
static int16_t cap_deadband = 0;
static uint8_t cap_dump_state = 0U; /* 0:idle, 1:meta, 2:csv_hdr, 3:rows, 4:end */
static uint16_t cap_dump_idx = 0U;
static uint8_t fast_log_mode = 3U;  /* 0:[STA] 1Hz, 1:5Hz MODE=, 2:50Hz F,..., 3:100Hz F,... (default LOG 3) */
static uint8_t fast_log_div = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */
static void MX_LPUART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static inline void Iwdg_Refresh(void)
{
  IWDG->KR = 0xAAAAU;
}

static void Iwdg_Init(void)
{
  /* Pause watchdog when halted on SWD/JTAG breakpoint, then configure ~2.0s timeout (LSI ~32kHz / 64 = 500 Hz) */
  __HAL_DBGMCU_FREEZE_IWDG();
  IWDG->KR = 0x5555U;
  IWDG->PR = 4U;      /* Prescaler /64 */
  IWDG->RLR = 1000U;  /* ~2.0 s @ 32 kHz LSI */
  uint32_t t0 = HAL_GetTick();
  while (IWDG->SR != 0U)
  {
    if (HAL_GetTick() - t0 > 50U)
    {
      break;
    }
  }
  IWDG->KR = 0xCCCCU;
  IWDG->KR = 0xAAAAU;
}

static const char *Format_ResetCause(uint32_t rcc_csr)
{
  if ((rcc_csr & RCC_CSR_IWDGRSTF) != 0U) return "IWDG";
  if ((rcc_csr & RCC_CSR_WWDGRSTF) != 0U) return "WWDG";
  if ((rcc_csr & RCC_CSR_SFTRSTF)  != 0U) return "SFT";
  if ((rcc_csr & RCC_CSR_BORRSTF)  != 0U) return "BOR";
  if ((rcc_csr & RCC_CSR_PINRSTF)  != 0U) return "PIN";
  if ((rcc_csr & RCC_CSR_LPWRRSTF) != 0U) return "LPWR";
  return "UNK";
}

static void Reset_TimingStats(void)
{
  max_exec_us = 0.0f;
  min_period_us = 0.0f;
  max_period_us = 0.0f;
  max_imu_us = 0.0f;
  controller.last_rl_step_us = 0.0f;
  controller.max_rl_step_us = 0.0f;
  loop_exec_over_5ms_count = 0U;
  loop_period_over_5500_count = 0U;
  loop_total_count = 0U;
}

static void SelfBalance_CalibrateAndArm(void)
{
  bool prev_wd = watchdog_armed;
  watchdog_armed = false;
  user_disarmed = false;
  BalanceController_EmergencyStop(&controller, "CALIB");
  bool ok = false;
  for (unsigned attempt = 0; attempt < 3U && !ok; attempt++)
  {
    Iwdg_Refresh();
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    ok = ICM20602_Init(&imu, &hi2c1) && ICM20602_Calibrate(&imu, IMU_CALIB_SAMPLES);
    if (!ok) HAL_Delay(30);
  }
  if (!ok && imu.error && strcmp(imu.error, "IMU_MOVING") == 0)
  {
    Iwdg_Refresh();
    ok = ICM20602_Recover(&imu, &hi2c1);
  }
  Iwdg_Refresh();
  if (ok)
  {
    (void)BalanceController_Arm(&controller);
  }
  Reset_TimingStats();
  last_cycles = DWT->CYCCNT;
  last_control_ms = HAL_GetTick();
  tim6_pending = 0U;
  watchdog_armed = prev_wd;
}

static void SelfBalance_TryRecoverImu(void)
{
  bool prev_wd = watchdog_armed;
  watchdog_armed = false;
  Iwdg_Refresh();
  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
  bool ok = ICM20602_Recover(&imu, &hi2c1);
  Iwdg_Refresh();
  if (ok && !user_disarmed)
  {
    (void)BalanceController_Arm(&controller);
  }
  Reset_TimingStats();
  last_cycles = DWT->CYCCNT;
  last_control_ms = HAL_GetTick();
  tim6_pending = 0U;
  watchdog_armed = prev_wd;
}

static void Uart_KickChannelTx(UartChannel_t *ch)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  if (!ch->tx_busy && ch->tx_tail != ch->tx_head)
  {
    uint16_t local_tail = ch->tx_tail;
    uint16_t chunk = (ch->tx_head > local_tail)
                   ? (uint16_t)(ch->tx_head - local_tail)
                   : (uint16_t)(UART_TX_RING_SIZE - local_tail);
    ch->tx_chunk_len = chunk;
    ch->tx_busy = true;
    if (HAL_UART_Transmit_IT(ch->huart, &ch->tx_ring[local_tail], chunk) != HAL_OK)
    {
      ch->tx_busy = false;
      ch->tx_chunk_len = 0U;
    }
  }
  __set_PRIMASK(key);
}

static void Uart_KickTx(void)
{
  Uart_KickChannelTx(&u2_ch);
  Uart_KickChannelTx(&lp_ch);
}

static void Uart_PushRing(UartChannel_t *ch, const uint8_t *data, uint16_t len)
{
  for (uint16_t i = 0U; i < len; i++)
  {
    uint16_t next = (uint16_t)((ch->tx_head + 1U) % UART_TX_RING_SIZE);
    if (next == ch->tx_tail)
    {
      break;
    }
    ch->tx_ring[ch->tx_head] = data[i];
    ch->tx_head = next;
  }
}

static void Uart_SendBytes(const uint8_t *data, uint16_t len)
{
  if (!data || len == 0U) return;

  uint32_t key = __get_PRIMASK();
  __disable_irq();
  Uart_PushRing(&u2_ch, data, len);
  Uart_PushRing(&lp_ch, data, len);
  __set_PRIMASK(key);

  Uart_KickTx();
}

static void Uart_SendStr(const char *s)
{
  if (!s) return;
  Uart_SendBytes((const uint8_t *)s, (uint16_t)strlen(s));
}

static uint16_t Uart_RingFree(const UartChannel_t *ch)
{
  uint16_t h = ch->tx_head;
  uint16_t t = ch->tx_tail;
  uint16_t used = (h >= t) ? (uint16_t)(h - t) : (uint16_t)(UART_TX_RING_SIZE - t + h);
  return (uint16_t)(UART_TX_RING_SIZE - 1U - used);
}

static bool Uart_TrySendLine(const char *s, uint16_t len)
{
  if (!s || len == 0U) return false;
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  bool can_u2 = (Uart_RingFree(&u2_ch) >= len);
  bool can_lp = (Uart_RingFree(&lp_ch) >= len);
  if (!can_u2 && !can_lp)
  {
    __set_PRIMASK(key);
    return false;
  }
  if (can_u2) Uart_PushRing(&u2_ch, (const uint8_t *)s, len);
  if (can_lp) Uart_PushRing(&lp_ch, (const uint8_t *)s, len);
  __set_PRIMASK(key);
  Uart_KickTx();
  return true;
}

static void Fmt_Fixed2(char *dst, size_t sz, float val)
{
  if (!isfinite(val))
  {
    snprintf(dst, sz, "0.00");
    return;
  }
  long scaled = lroundf(val * 100.0f);
  unsigned long mag = (unsigned long)(scaled < 0L ? -scaled : scaled);
  snprintf(dst, sz, "%s%lu.%02lu", (scaled < 0L) ? "-" : "", mag / 100UL, mag % 100UL);
}

static void Send_ModeLine(void)
{
  char a_s[16], r_s[16], gz_s[16], x_s[16], v_s[16], tr_s[16];
  char lbuf[256];
  const char *mode_str = manual_test_active ? "MANUAL" : (controller.armed ? "BALANCE" : "STOP");
  const char *imu_str = imu.ready ? "OK" : (imu.error ? imu.error : "ERR");
  const char *reason_str = (controller.armed && controller.fall_waiting)
                         ? "FALL_WAIT"
                         : (controller.reason ? controller.reason : "READY");
  float tref_val = (controller.ctrl_mode == CTRL_MODE_PPO_DIRECT)
                 ? (controller.rl_sb3.pos_int * 100.0f)
                 : controller.theta_ref;

  Fmt_Fixed2(a_s, sizeof(a_s), imu.pitch_kalman);
  Fmt_Fixed2(r_s, sizeof(r_s), imu.gyro_rate_pitch);
  Fmt_Fixed2(gz_s, sizeof(gz_s), imu.gz);
  Fmt_Fixed2(x_s, sizeof(x_s), controller.x * 100.0f);
  Fmt_Fixed2(v_s, sizeof(v_s), controller.v * 100.0f);
  Fmt_Fixed2(tr_s, sizeof(tr_s), tref_val);

  int len = snprintf(lbuf, sizeof(lbuf),
    "MODE=%s IMU=%s ANG=%s RATE=%s GZ=%s A=%d B=%d TURN=0 ENC=%ld,%ld X=%s V=%s TREF=%s REASON=%s N=%lu AGE=%lu\r\n",
    mode_str, imu_str, a_s, r_s, gz_s,
    (int)motor_sys.left, (int)motor_sys.right,
    (long)motor_sys.enc_left_total, (long)motor_sys.enc_right_total,
    x_s, v_s, tr_s, reason_str,
    (unsigned long)imu.sample_count,
    (unsigned long)(HAL_GetTick() - imu.last_sample_ms));
  if (len > 0)
  {
    uint16_t tx_len = (len < (int)sizeof(lbuf)) ? (uint16_t)len : (uint16_t)(sizeof(lbuf) - 1U);
    (void)Uart_TrySendLine(lbuf, tx_len);
  }
}

static void Send_StatusLine(void)
{
  char kp_s[16], ki_s[16], kd_s[16], z_s[16], sp_s[16], si_s[16], sd_s[16];
  char boost_s[16], lpf_s[16], pint_s[16], cpr_s[16];
  char lbuf[256];

  Send_ModeLine();

  Fmt_Fixed2(kp_s, sizeof(kp_s), controller.pid_angle.Kp);
  Fmt_Fixed2(ki_s, sizeof(ki_s), controller.pid_angle.Ki);
  Fmt_Fixed2(kd_s, sizeof(kd_s), controller.pid_angle.Kd);
  Fmt_Fixed2(z_s, sizeof(z_s), controller.nominal_balance_angle);
  Fmt_Fixed2(sp_s, sizeof(sp_s), controller.pid_pos.Kp);
  Fmt_Fixed2(si_s, sizeof(si_s), controller.pid_pos.Ki);
  Fmt_Fixed2(sd_s, sizeof(sd_s), controller.pid_pos.Kd);
  Fmt_Fixed2(cpr_s, sizeof(cpr_s), controller.enc_cpr);

  int len = snprintf(lbuf, sizeof(lbuf),
    "PID=%s,%s,%s ZERO=%s LIMIT=%d DEAD=%d RAMP=%d DIR=%d,%d SIGN=%d AXIS=%c PPID=%s,%s,%s CPR=%s EDIR=%d,%d ENC=%u ADDR=0x%02X WHO=0x%02X\r\n",
    kp_s, ki_s, kd_s, z_s, (int)motor_sys.limit, (int)motor_sys.deadband, (int)motor_sys.deadband_ramp,
    (int)motor_sys.left_sign, (int)motor_sys.right_sign, (int)controller.control_sign,
    (imu.tilt_axis == 0U) ? 'X' : 'Y', sp_s, si_s, sd_s, cpr_s,
    (int)motor_sys.enc_left_sign, (int)motor_sys.enc_right_sign,
    controller.encoder_enabled ? 1U : 0U,
    (unsigned)(imu.address >> 1), (unsigned)imu.whoami);
  if (len > 0)
  {
    uint16_t tx_len = (len < (int)sizeof(lbuf)) ? (uint16_t)len : (uint16_t)(sizeof(lbuf) - 1U);
    Uart_SendBytes((const uint8_t *)lbuf, tx_len);
  }

  Fmt_Fixed2(boost_s, sizeof(boost_s), controller.ppo_boost);
  Fmt_Fixed2(lpf_s, sizeof(lpf_s), controller.ppo_lpf_alpha);
  Fmt_Fixed2(pint_s, sizeof(pint_s), controller.rl_sb3.pos_int * 100.0f);
  len = snprintf(lbuf, sizeof(lbuf),
    "CTRL RL=%u MODE=%u BOOST=%s LPF=%s RLUS=%ld MAXUS=%ld PINT=%s\r\n",
    (controller.ctrl_mode == CTRL_MODE_PPO_DIRECT) ? 1U : 0U,
    (unsigned)controller.ctrl_mode,
    boost_s, lpf_s,
    lroundf(controller.last_rl_step_us),
    lroundf(controller.max_rl_step_us),
    pint_s);
  if (len > 0)
  {
    uint16_t tx_len = (len < (int)sizeof(lbuf)) ? (uint16_t)len : (uint16_t)(sizeof(lbuf) - 1U);
    Uart_SendBytes((const uint8_t *)lbuf, tx_len);
  }
}

static void Send_FastLogLine(void)
{
  char a_s[16], r_s[16], x_s[16], v_s[16], tr_s[16];
  char lbuf[160];
  float tref_val = (controller.ctrl_mode == CTRL_MODE_PPO_DIRECT)
                 ? (controller.rl_sb3.pos_int * 100.0f)
                 : controller.theta_ref;

  Fmt_Fixed2(a_s, sizeof(a_s), imu.pitch_kalman);
  Fmt_Fixed2(r_s, sizeof(r_s), imu.gyro_rate_pitch);
  Fmt_Fixed2(x_s, sizeof(x_s), controller.x * 100.0f);
  Fmt_Fixed2(v_s, sizeof(v_s), controller.v * 100.0f);
  Fmt_Fixed2(tr_s, sizeof(tr_s), tref_val);

  int len = snprintf(lbuf, sizeof(lbuf),
    "F,%lu,%s,%s,%d,%d,%s,%s,%s\r\n",
    (unsigned long)imu.sample_count,
    a_s, r_s,
    (int)motor_sys.left, (int)motor_sys.right,
    x_s, v_s, tr_s);
  if (len > 0)
  {
    uint16_t tx_len = (len < (int)sizeof(lbuf)) ? (uint16_t)len : (uint16_t)(sizeof(lbuf) - 1U);
    (void)Uart_TrySendLine(lbuf, tx_len);
  }
}

static void Cap_ServiceDump(void)
{
  if (cap_dump_state == 0U) return;
  if (controller.armed || manual_test_active)
  {
    cap_dump_state = 0U;
    return;
  }

  if (cap_dump_state == 1U)
  {
    long zero_cdeg = lroundf(cap_nominal_deg * 100.0f);
    char hdr[128];
    int hlen = snprintf(hdr, sizeof(hdr),
      "# CAP_BEGIN n=%u sample_B=%lu buf_B=%lu mode=%u zero=%s%ld.%02ld db=%d\r\n",
      (unsigned)CAP_SAMPLE_COUNT,
      (unsigned long)sizeof(CapSample_t),
      (unsigned long)sizeof(cap_buf),
      (unsigned)cap_ctrl_mode,
      (zero_cdeg < 0L) ? "-" : "", labs(zero_cdeg) / 100L, labs(zero_cdeg) % 100L,
      (int)cap_deadband);
    if (hlen > 0)
    {
      uint16_t tx_len = (hlen < (int)sizeof(hdr)) ? (uint16_t)hlen : (uint16_t)(sizeof(hdr) - 1U);
      if (!Uart_TrySendLine(hdr, tx_len)) return;
    }
    cap_dump_state = 2U;
  }

  if (cap_dump_state == 2U)
  {
    static const char csv_hdr[] =
      "idx,t_us,Th_deg,G_raw_dps,G_lpf_dps,X_mm,PWM_cmd,PWM_drv_L,PWM_drv_R,imu_fresh\r\n";
    if (!Uart_TrySendLine(csv_hdr, (uint16_t)(sizeof(csv_hdr) - 1U))) return;
    cap_dump_idx = 0U;
    cap_dump_state = 3U;
  }

  while (cap_dump_state == 3U && cap_dump_idx < CAP_SAMPLE_COUNT)
  {
    const CapSample_t *s = &cap_buf[cap_dump_idx];
    unsigned long t_us = (unsigned long)(((uint64_t)s->dt_cycles * 1000000ULL) / (uint64_t)SystemCoreClock);
    long th_cdeg = lroundf(s->th_deg * 100.0f);
    long graw_cdps = lroundf(s->g_raw_dps * 100.0f);
    long glpf_cdps = lroundf(s->g_lpf_dps * 100.0f);
    long x_mm = lroundf(s->x_m * 1000.0f);
    int pwm_cmd = (int)lroundf(s->pwm_cmd);

    char lbuf[128];
    int llen = snprintf(lbuf, sizeof(lbuf),
      "%u,%lu,%s%ld.%02ld,%s%ld.%02ld,%s%ld.%02ld,%ld,%d,%d,%d,%u\r\n",
      (unsigned)cap_dump_idx,
      t_us,
      (th_cdeg < 0L) ? "-" : "", labs(th_cdeg) / 100L, labs(th_cdeg) % 100L,
      (graw_cdps < 0L) ? "-" : "", labs(graw_cdps) / 100L, labs(graw_cdps) % 100L,
      (glpf_cdps < 0L) ? "-" : "", labs(glpf_cdps) / 100L, labs(glpf_cdps) % 100L,
      x_mm,
      pwm_cmd,
      (int)s->pwm_drv_l,
      (int)s->pwm_drv_r,
      (unsigned)s->imu_fresh);
    if (llen > 0)
    {
      uint16_t tx_len = (llen < (int)sizeof(lbuf)) ? (uint16_t)llen : (uint16_t)(sizeof(lbuf) - 1U);
      if (!Uart_TrySendLine(lbuf, tx_len)) return;
    }
    cap_dump_idx++;
    if (cap_dump_idx >= CAP_SAMPLE_COUNT)
    {
      cap_dump_state = 4U;
    }
  }

  if (cap_dump_state == 4U)
  {
    char end_msg[32];
    int elen = snprintf(end_msg, sizeof(end_msg), "# CAP_END n=%u\r\n", (unsigned)CAP_SAMPLE_COUNT);
    if (elen > 0)
    {
      uint16_t tx_len = (elen < (int)sizeof(end_msg)) ? (uint16_t)elen : (uint16_t)(sizeof(end_msg) - 1U);
      if (!Uart_TrySendLine(end_msg, tx_len)) return;
    }
    cap_dump_state = 0U;
  }
}

static UartChannel_t *Uart_FindChannel(const UART_HandleTypeDef *huart)
{
  if (!huart) return NULL;
  if (huart->Instance == USART2) return &u2_ch;
  if (huart->Instance == LPUART1) return &lp_ch;
  return NULL;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  UartChannel_t *ch = Uart_FindChannel(huart);
  if (!ch) return;

  ch->tx_tail = (uint16_t)((ch->tx_tail + ch->tx_chunk_len) % UART_TX_RING_SIZE);
  ch->tx_chunk_len = 0U;
  if (ch->tx_tail != ch->tx_head)
  {
    uint16_t local_tail = ch->tx_tail;
    uint16_t chunk = (ch->tx_head > local_tail)
                   ? (uint16_t)(ch->tx_head - local_tail)
                   : (uint16_t)(UART_TX_RING_SIZE - local_tail);
    ch->tx_chunk_len = chunk;
    ch->tx_busy = true;
    if (HAL_UART_Transmit_IT(huart, &ch->tx_ring[local_tail], chunk) != HAL_OK)
    {
      ch->tx_busy = false;
      ch->tx_chunk_len = 0U;
    }
  }
  else
  {
    ch->tx_busy = false;
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  UartChannel_t *ch = Uart_FindChannel(huart);
  if (!ch) return;

  uint8_t b = ch->rx_byte;
  if (b == 'x' || b == 'X')
  {
    Motor_EmergencyCut(&motor_sys);
    uart_estop_requested = true;
  }
  else
  {
    uint8_t next = (uint8_t)((ch->rx_head + 1U) % UART_RX_RING_SIZE);
    if (next != ch->rx_tail)
    {
      ch->rx_ring[ch->rx_head] = b;
      __DMB();
      ch->rx_head = next;
    }
  }
  (void)HAL_UART_Receive_IT(huart, &ch->rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  UartChannel_t *ch = Uart_FindChannel(huart);
  if (!ch) return;

  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);
  (void)HAL_UART_Receive_IT(huart, &ch->rx_byte, 1U);
}

static void Manual_StopTest(const char *reason)
{
  uint32_t elapsed = manual_test_active ? (HAL_GetTick() - manual_start_ms) : 0U;
  Motor_Stop(&motor_sys);
  manual_test_active = false;
  manual_req_left = 0;
  manual_req_right = 0;

  char msg[160];
  int len = snprintf(msg, sizeof(msg),
    "[MAN_END] reason=%s t=%lums EncTot(L,R)=%ld,%ld Drv(L,R)=%d,%d\r\n",
    reason ? reason : "STOP",
    (unsigned long)elapsed,
    (long)motor_sys.enc_left_total,
    (long)motor_sys.enc_right_total,
    (int)motor_sys.left,
    (int)motor_sys.right);
  if (len > 0)
  {
    uint16_t tx_len = (len < (int)sizeof(msg)) ? (uint16_t)len : (uint16_t)(sizeof(msg) - 1U);
    Uart_SendBytes((const uint8_t *)msg, tx_len);
  }
}

static void Arm_Via_UART(void)
{
  user_disarmed = false;
  if (manual_test_active)
  {
    Manual_StopTest("ARM");
  }
  if (!imu.ready)
  {
    SelfBalance_CalibrateAndArm();
  }
  if (!imu.ready)
  {
    Uart_SendStr("[ARM_ERR] IMU not ready\r\n");
    return;
  }

  if (BalanceController_Arm(&controller))
  {
    Reset_TimingStats();
    if (controller.fall_waiting)
    {
      float tilt_err = imu.pitch_kalman - controller.nominal_balance_angle;
      long th_cdeg = lroundf(tilt_err * 100.0f);
      char msg[128];
      int len = snprintf(msg, sizeof(msg),
        "[ARM] ARMED (FALL_WAIT, Th=%s%ld.%02ld deg -> lift <= 18 deg to balance)\r\n",
        (th_cdeg < 0L) ? "-" : "", labs(th_cdeg) / 100L, labs(th_cdeg) % 100L);
      if (len > 0)
      {
        uint16_t tx_len = (len < (int)sizeof(msg)) ? (uint16_t)len : (uint16_t)(sizeof(msg) - 1U);
        Uart_SendBytes((const uint8_t *)msg, tx_len);
      }
    }
    else
    {
      Uart_SendStr("[ARM] ARMED -> BALANCING\r\n");
    }
    Uart_SendStr("ARMED\r\n");
    Send_StatusLine();
  }
  else
  {
    Uart_SendStr("[ARM_ERR] BalanceController_Arm failed\r\n");
  }
}

/* Parse signed decimal float without sscanf("%f"), which is disabled under --specs=nano.specs. */
static bool Parse_SignedDecimal(const char *s, float *out_val)
{
  if (!s || !out_val) return false;
  while (*s == ' ' || *s == '\t') s++;
  if (*s == '\0') return false;

  float sign = 1.0f;
  if (*s == '-')
  {
    sign = -1.0f;
    s++;
  }
  else if (*s == '+')
  {
    s++;
  }

  float int_part = 0.0f;
  bool has_digit = false;
  while (*s >= '0' && *s <= '9')
  {
    has_digit = true;
    int_part = int_part * 10.0f + (float)(*s - '0');
    if (int_part > 1000.0f) return false;
    s++;
  }

  float frac_part = 0.0f;
  float frac_scale = 0.1f;
  if (*s == '.')
  {
    s++;
    while (*s >= '0' && *s <= '9')
    {
      has_digit = true;
      frac_part += (float)(*s - '0') * frac_scale;
      frac_scale *= 0.1f;
      s++;
    }
  }

  while (*s == ' ' || *s == '\t') s++;
  if (!has_digit || *s != '\0') return false;

  float val = sign * (int_part + frac_part);
  if (!isfinite(val)) return false;
  *out_val = val;
  return true;
}

static void Uart_HandleLine(char *line)
{
  while (*line == ' ' || *line == '\t') line++;
  size_t line_len = strlen(line);
  while (line_len > 0U && (line[line_len - 1U] == ' ' || line[line_len - 1U] == '\t'))
  {
    line[--line_len] = '\0';
  }
  if (*line == '\0') return;

  if (strcmp(line, "STOP") == 0 || strcmp(line, "stop") == 0 || strcmp(line, "S") == 0 || strcmp(line, "s") == 0)
  {
    user_disarmed = true;
    if (manual_test_active)
    {
      Manual_StopTest("UART_STOP");
    }
    if (controller.armed)
    {
      BalanceController_EmergencyStop(&controller, "UART_STOP");
    }
    Uart_SendStr("[STOP] Motors stopped, DISARMED\r\n");
    return;
  }

  if (strcmp(line, "ARM") == 0 || strcmp(line, "arm") == 0)
  {
    Arm_Via_UART();
    return;
  }

  if (strcmp(line, "DISARM") == 0 || strcmp(line, "disarm") == 0)
  {
    user_disarmed = true;
    if (manual_test_active)
    {
      Manual_StopTest("UART_DISARM");
    }
    BalanceController_EmergencyStop(&controller, "UART_DISARM");
    Uart_SendStr("[ARM] DISARMED\r\n");
    return;
  }

  if (strcmp(line, "C") == 0 || strcmp(line, "c") == 0 ||
      strcmp(line, "CALIB") == 0 || strcmp(line, "calib") == 0)
  {
    if (manual_test_active)
    {
      Manual_StopTest("UART_CALIB");
    }
    bool prev_wd = watchdog_armed;
    watchdog_armed = false;
    Uart_SendStr("CALIB: keep still...\r\n");
    BalanceController_EmergencyStop(&controller, "CALIB");
    bool cal_ok = false;
    for (unsigned attempt = 0U; attempt < 5U && !cal_ok; attempt++)
    {
      Iwdg_Refresh();
      HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
      cal_ok = ICM20602_Init(&imu, &hi2c1) && ICM20602_Calibrate(&imu, IMU_CALIB_SAMPLES);
      if (!cal_ok) HAL_Delay(30);
    }
    Iwdg_Refresh();
    user_disarmed = true;
    BalanceController_EmergencyStop(&controller, cal_ok ? "READY" : (imu.error ? imu.error : "IMU_ERR"));
    Reset_TimingStats();
    last_cycles = DWT->CYCCNT;
    last_control_ms = HAL_GetTick();
    tim6_pending = 0U;
    watchdog_armed = prev_wd;
    if (cal_ok)
    {
      Uart_SendStr("EVENT MOTOR_OFF REASON=READY\r\nCALIB OK. Motors OFF. Send ARM to balance.\r\n");
    }
    else
    {
      char emsg[96];
      int elen = snprintf(emsg, sizeof(emsg),
        "CALIB FAILED (%s). Fix wiring/hold still, send C.\r\n",
        imu.error ? imu.error : "IMU_ERR");
      if (elen > 0)
      {
        uint16_t tx_len = (elen < (int)sizeof(emsg)) ? (uint16_t)elen : (uint16_t)(sizeof(emsg) - 1U);
        Uart_SendBytes((const uint8_t *)emsg, tx_len);
      }
    }
    Send_StatusLine();
    return;
  }

  if (strcmp(line, "SETZERO") == 0 || strcmp(line, "setzero") == 0)
  {
    if (manual_test_active)
    {
      Uart_SendStr("ERR send X first\r\n");
      return;
    }
    if (!imu.ready || !isfinite(imu.pitch_kalman) || fabsf(imu.pitch_kalman) > 15.0f)
    {
      Uart_SendStr("ERR SETZERO requires ready IMU within +-15deg\r\n");
      return;
    }
    controller.nominal_balance_angle = imu.pitch_kalman;
    Send_StatusLine();
    return;
  }

  if ((strncmp(line, "ZERO", 4U) == 0 || strncmp(line, "zero", 4U) == 0) &&
      (line[4] == '\0' || line[4] == ' ' || line[4] == '\t'))
  {
    if (manual_test_active)
    {
      Uart_SendStr("[ZERO_ERR] Stop manual mode first\r\n");
      return;
    }
    if (!imu.ready)
    {
      Uart_SendStr("[ZERO_ERR] IMU not ready\r\n");
      return;
    }

    const char *arg = line + 4;
    while (*arg == ' ' || *arg == '\t') arg++;
    if (*arg == '\0')
    {
      controller.nominal_balance_angle = imu.pitch_kalman;
    }
    else
    {
      float deg = 0.0f;
      if (!Parse_SignedDecimal(arg, &deg) || deg < -15.0f || deg > 15.0f)
      {
        long kept_cdeg = lroundf(controller.nominal_balance_angle * 100.0f);
        char emsg[96];
        int elen = snprintf(emsg, sizeof(emsg),
          "[ZERO_ERR] Invalid angle (valid -15.0..+15.0 deg), kept nominal=%s%ld.%02ld deg\r\n",
          (kept_cdeg < 0L) ? "-" : "", labs(kept_cdeg) / 100L, labs(kept_cdeg) % 100L);
        if (elen > 0)
        {
          uint16_t tx_len = (elen < (int)sizeof(emsg)) ? (uint16_t)elen : (uint16_t)(sizeof(emsg) - 1U);
          Uart_SendBytes((const uint8_t *)emsg, tx_len);
        }
        return;
      }
      controller.nominal_balance_angle = deg;
    }

    long cdeg = lroundf(controller.nominal_balance_angle * 100.0f);
    char msg[96];
    int len = snprintf(msg, sizeof(msg),
      "[ZERO] nominal=%s%ld.%02ld deg\r\n",
      (cdeg < 0L) ? "-" : "", labs(cdeg) / 100L, labs(cdeg) % 100L);
    if (len > 0)
    {
      uint16_t tx_len = (len < (int)sizeof(msg)) ? (uint16_t)len : (uint16_t)(sizeof(msg) - 1U);
      Uart_SendBytes((const uint8_t *)msg, tx_len);
    }
    Send_StatusLine();
    return;
  }

  if (strcmp(line, "RSTSTAT") == 0 || strcmp(line, "rststat") == 0)
  {
    Reset_TimingStats();
    Uart_SendStr("[STAT] Reset timing counters OK\r\n");
    return;
  }

  if (strcmp(line, "CAP") == 0 || strcmp(line, "cap") == 0)
  {
    if (manual_test_active)
    {
      Uart_SendStr("[CAP_ERR] Stop manual mode first\r\n");
      return;
    }
    if (!imu.ready)
    {
      Uart_SendStr("[CAP_ERR] IMU not ready\r\n");
      return;
    }
    if (cap_dump_state != 0U)
    {
      Uart_SendStr("[CAP_ERR] Dump in progress\r\n");
      return;
    }
    cap_count = 0U;
    cap_ready = false;
    cap_done_notify = false;
    cap_ctrl_mode = controller.ctrl_mode;
    cap_nominal_deg = controller.nominal_balance_angle;
    cap_deadband = motor_sys.deadband;
    cap_active = true;
    Uart_SendStr("[CAP] Recording 200 samples at 200Hz...\r\n");
    return;
  }

  if (strcmp(line, "DUMP") == 0 || strcmp(line, "dump") == 0)
  {
    if (controller.armed || manual_test_active)
    {
      Uart_SendStr("[DUMP_ERR] Disarm/Stop motors first\r\n");
      return;
    }
    if (cap_active)
    {
      Uart_SendStr("[DUMP_ERR] Capture still running\r\n");
      return;
    }
    if (!cap_ready)
    {
      Uart_SendStr("[DUMP_ERR] No capture data. Send CAP first\r\n");
      return;
    }
    if (cap_dump_state != 0U)
    {
      Uart_SendStr("[DUMP_ERR] Dump already in progress\r\n");
      return;
    }
    cap_dump_idx = 0U;
    cap_dump_state = 1U;
    return;
  }

  int mode_val = -1;
  if (sscanf(line, "MODE %d", &mode_val) == 1 || sscanf(line, "mode %d", &mode_val) == 1)
  {
    if (mode_val >= 0 && mode_val <= 3)
    {
      BalanceController_SetMode(&controller, (uint8_t)mode_val);
      if (controller.armed && !controller.fall_waiting)
      {
        (void)BalanceController_Arm(&controller);
      }
      Reset_TimingStats();
      char mmsg[64];
      int mlen = snprintf(mmsg, sizeof(mmsg), "[MODE] ctrl_mode=%d\r\n", mode_val);
      if (mlen > 0)
      {
        uint16_t tx_len = (mlen < (int)sizeof(mmsg)) ? (uint16_t)mlen : (uint16_t)(sizeof(mmsg) - 1U);
        Uart_SendBytes((const uint8_t *)mmsg, tx_len);
      }
      Send_StatusLine();
    }
    else
    {
      Uart_SendStr("[MODE_ERR] Valid: MODE 0..3 (0:PID, 1:ADRC, 2:HYBRID, 3:PPO)\r\n");
    }
    return;
  }

  if (strcmp(line, "STATUS") == 0 || strcmp(line, "status") == 0)
  {
    Send_StatusLine();
    return;
  }

  if (strcmp(line, "PPO") == 0 || strcmp(line, "ppo") == 0)
  {
    BalanceController_SetMode(&controller, CTRL_MODE_PPO_DIRECT);
    BalanceController_SetPositionLoop(&controller, true);
    motor_sys.deadband = DEFAULT_DEADBAND;
    motor_sys.deadband_ramp = MOTOR_DEADBAND_RAMP;
    controller.ppo_boost = DEFAULT_PPO_BOOST;
    controller.ppo_lpf_alpha = DEFAULT_PPO_LPF_ALPHA;
    Send_StatusLine();
    return;
  }

  int dead_val = -1;
  if (sscanf(line, "DEAD %d", &dead_val) == 1 || sscanf(line, "dead %d", &dead_val) == 1)
  {
    if (dead_val >= 0 && dead_val <= 250 && dead_val < (int)motor_sys.limit)
    {
      motor_sys.deadband = (int16_t)dead_val;
      Send_StatusLine();
    }
    else
    {
      Uart_SendStr("[DEAD_ERR] Valid: 0..250 (< limit)\r\n");
    }
    return;
  }

  int ramp_val = -1;
  if (sscanf(line, "RAMP %d", &ramp_val) == 1 || sscanf(line, "ramp %d", &ramp_val) == 1)
  {
    if (ramp_val >= 1 && ramp_val <= 100)
    {
      motor_sys.deadband_ramp = (int16_t)ramp_val;
      Send_StatusLine();
    }
    else
    {
      Uart_SendStr("[RAMP_ERR] Valid: 1..100\r\n");
    }
    return;
  }

  if ((strncmp(line, "BOOST", 5U) == 0 || strncmp(line, "boost", 5U) == 0) &&
      (line[5] == ' ' || line[5] == '\t'))
  {
    float bv = 0.0f;
    if (Parse_SignedDecimal(line + 6, &bv) && bv >= 0.50f && bv <= 1.50f)
    {
      controller.ppo_boost = bv;
      Send_StatusLine();
    }
    else
    {
      Uart_SendStr("[BOOST_ERR] Valid: 0.50..1.50\r\n");
    }
    return;
  }

  if ((strncmp(line, "LPF", 3U) == 0 || strncmp(line, "lpf", 3U) == 0) &&
      (line[3] == ' ' || line[3] == '\t'))
  {
    float lv = 0.0f;
    if (Parse_SignedDecimal(line + 4, &lv) && lv >= 0.10f && lv <= 1.00f)
    {
      controller.ppo_lpf_alpha = lv;
      Send_StatusLine();
    }
    else
    {
      Uart_SendStr("[LPF_ERR] Valid: 0.10..1.00\r\n");
    }
    return;
  }

  int log_val = -1;
  if (sscanf(line, "LOG %d", &log_val) == 1 || sscanf(line, "log %d", &log_val) == 1)
  {
    if (log_val >= 0 && log_val <= 3)
    {
      fast_log_mode = (uint8_t)log_val;
      fast_log_div = 0U;
      if (log_val == 0) Uart_SendStr("LOG OFF\r\n");
      else if (log_val == 1) { Uart_SendStr("LOG ON\r\n"); Send_ModeLine(); }
      else if (log_val == 2) { Uart_SendStr("LOG FAST 50HZ\r\n"); Send_StatusLine(); }
      else { Uart_SendStr("LOG FAST 100HZ\r\n"); Send_StatusLine(); }
    }
    else
    {
      Uart_SendStr("[LOG_ERR] Valid: LOG 0..3 (0:off, 1:5Hz, 2:50Hz, 3:100Hz)\r\n");
    }
    return;
  }

  int enc_val = -1;
  if (sscanf(line, "ENC %d", &enc_val) == 1 || sscanf(line, "enc %d", &enc_val) == 1)
  {
    if (enc_val == 0 || enc_val == 1)
    {
      BalanceController_SetPositionLoop(&controller, enc_val != 0);
      Send_StatusLine();
    }
    else
    {
      Uart_SendStr("[ENC_ERR] Valid: ENC 0 or ENC 1\r\n");
    }
    return;
  }

  if (strcmp(line, "HELP") == 0 || strcmp(line, "help") == 0 || strcmp(line, "?") == 0)
  {
    Uart_SendStr(
      "[CMD] STOP, ARM, DISARM, ZERO [deg], CALIB, STATUS, MODE <0..3>, DEAD <0..250>, RAMP <1..100>, BOOST <0.5..1.5>, LPF <0.1..1.0>, LOG <0|2|3>, CAP, DUMP, M <L> <R>\r\n"
      "      PPO v3 test: STATUS -> LOG 3 -> ARM (or CAP then DISARM -> DUMP)\r\n");
    return;
  }

  int l_pwm = 0, r_pwm = 0;
  if (sscanf(line, "M %d %d", &l_pwm, &r_pwm) == 2 ||
      sscanf(line, "m %d %d", &l_pwm, &r_pwm) == 2 ||
      sscanf(line, "PWM %d %d", &l_pwm, &r_pwm) == 2 ||
      sscanf(line, "pwm %d %d", &l_pwm, &r_pwm) == 2)
  {
    user_disarmed = true;
    if (l_pwm == 0 && r_pwm == 0)
    {
      Manual_StopTest("M_ZERO");
      return;
    }
    if (l_pwm > MANUAL_MAX_PWM) l_pwm = MANUAL_MAX_PWM;
    if (l_pwm < -MANUAL_MAX_PWM) l_pwm = -MANUAL_MAX_PWM;
    if (r_pwm > MANUAL_MAX_PWM) r_pwm = MANUAL_MAX_PWM;
    if (r_pwm < -MANUAL_MAX_PWM) r_pwm = -MANUAL_MAX_PWM;

    if (controller.armed)
    {
      BalanceController_EmergencyStop(&controller, "MANUAL_MODE");
    }
    /* Cố định dấu encoder mặc định khi đo thủ công để không bị ảnh hưởng bởi EDIR từ lần cân bằng trước */
    motor_sys.enc_left_sign = DEFAULT_ENC_LEFT_SIGN;
    motor_sys.enc_right_sign = DEFAULT_ENC_RIGHT_SIGN;
    Motor_ResetEncoders(&motor_sys);
    manual_prev_enc_left = 0;
    manual_prev_enc_right = 0;
    manual_start_ms = HAL_GetTick();
    manual_last_cmd_ms = manual_start_ms;
    manual_last_log_ms = manual_start_ms;
    manual_req_left = (int16_t)l_pwm;
    manual_req_right = (int16_t)r_pwm;

    if (Motor_Enable(&motor_sys) && Motor_SetManual(&motor_sys, manual_req_left, manual_req_right))
    {
      manual_test_active = true;
      char msg[160];
      int len = snprintf(msg, sizeof(msg),
        "[MAN_START] Req(L,R)=%d,%d Drv(L,R)=%d,%d (sign %d,%d)\r\n",
        (int)manual_req_left, (int)manual_req_right,
        (int)motor_sys.left, (int)motor_sys.right,
        (int)motor_sys.left_sign, (int)motor_sys.right_sign);
      if (len > 0)
      {
        uint16_t tx_len = (len < (int)sizeof(msg)) ? (uint16_t)len : (uint16_t)(sizeof(msg) - 1U);
        Uart_SendBytes((const uint8_t *)msg, tx_len);
      }
    }
    else
    {
      manual_test_active = false;
      Uart_SendStr("[MAN_ERR] Motor_Enable or Motor_SetManual failed\r\n");
    }
    return;
  }

  Uart_SendStr("[CMD_ERR] Unknown command. Send HELP\r\n");
}

static void Uart_PollChannel(UartChannel_t *ch)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  if (ch->huart->RxState == HAL_UART_STATE_READY)
  {
    __HAL_UART_CLEAR_OREFLAG(ch->huart);
    __HAL_UART_CLEAR_FEFLAG(ch->huart);
    __HAL_UART_CLEAR_NEFLAG(ch->huart);
    __HAL_UART_CLEAR_PEFLAG(ch->huart);
    (void)HAL_UART_Receive_IT(ch->huart, &ch->rx_byte, 1U);
  }
  __set_PRIMASK(key);

  Uart_KickChannelTx(ch);

  while (ch->rx_tail != ch->rx_head)
  {
    uint8_t b = ch->rx_ring[ch->rx_tail];
    ch->rx_tail = (uint8_t)((ch->rx_tail + 1U) % UART_RX_RING_SIZE);
    if (b == '\r' || b == '\n')
    {
      if (ch->rx_idx > 0U)
      {
        ch->rx_line[ch->rx_idx] = '\0';
        ch->rx_idx = 0U;
        Uart_HandleLine(ch->rx_line);
      }
    }
    else if (b >= 32U && b < 127U)
    {
      if (ch->rx_idx < (UART_RX_LINE_SIZE - 1U))
      {
        ch->rx_line[ch->rx_idx++] = (char)b;
      }
      else
      {
        ch->rx_idx = 0U; /* Drop overly long line safely */
      }
    }
  }
}

static void Uart_PollCommand(void)
{
  if (uart_estop_requested)
  {
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uart_estop_requested = false;
    u2_ch.rx_tail = u2_ch.rx_head;
    lp_ch.rx_tail = lp_ch.rx_head;
    __set_PRIMASK(key);

    u2_ch.rx_idx = 0U;
    lp_ch.rx_idx = 0U;
    user_disarmed = true;
    if (manual_test_active)
    {
      Manual_StopTest("STOP");
    }
    else
    {
      BalanceController_EmergencyStop(&controller, "STOP");
    }
    Uart_SendStr("EVENT MOTOR_OFF REASON=STOP\r\n");
    Send_ModeLine();
  }

  Uart_PollChannel(&u2_ch);
  Uart_PollChannel(&lp_ch);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  uint32_t boot_rcc_csr = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;
  const char *rst_cause = Format_ResetCause(boot_rcc_csr);

  MX_LPUART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __HAL_DBGMCU_FREEZE_TIM6();

  if (!Motor_Init(&motor_sys, &htim1, &htim2, &htim3))
  {
    Error_Handler();
  }
  BalanceController_Init(&controller, &imu, &motor_sys);

  /* Tự động hiệu chuẩn ICM-20602 (~0.6 giây) và ARM ngay khi bật nguồn giống Project_Motion / Project_self_tuning.
   * Nếu lúc bật xe đang nằm nghiêng (> 18 độ), xe vào FALL_WAIT (đèn nháy 200ms) và tự cân bằng ngay khi dựng thẳng. */
  SelfBalance_CalibrateAndArm();
  last_imu_retry_ms = HAL_GetTick();
  (void)HAL_UART_Receive_IT(&huart2, &u2_ch.rx_byte, 1U);
  (void)HAL_UART_Receive_IT(&hlpuart1, &lp_ch.rx_byte, 1U);
  if (imu.ready)
  {
    char bmsg[112];
    int blen = snprintf(bmsg, sizeof(bmsg),
      "[BOOT] ICM-20602 (0x%02X WHO=0x%02X) RST=%s -> %s\r\n",
      (unsigned)(imu.address >> 1), (unsigned)imu.whoami, rst_cause,
      controller.fall_waiting ? "FALL_WAIT (lift <= 18 deg)" : "BALANCING");
    if (blen > 0)
    {
      uint16_t tx_len = (blen < (int)sizeof(bmsg)) ? (uint16_t)blen : (uint16_t)(sizeof(bmsg) - 1U);
      Uart_SendBytes((const uint8_t *)bmsg, tx_len);
    }
    Send_StatusLine();
    if (fast_log_mode == 3U)
    {
      Uart_SendStr("LOG FAST 100HZ\r\n");
    }
  }
  else
  {
    char bmsg[96];
    int blen = snprintf(bmsg, sizeof(bmsg),
      "[BOOT] IMU not ready (RST=%s) -> Check wiring or send CALIB\r\n", rst_cause);
    if (blen > 0)
    {
      uint16_t tx_len = (blen < (int)sizeof(bmsg)) ? (uint16_t)blen : (uint16_t)(sizeof(bmsg) - 1U);
      Uart_SendBytes((const uint8_t *)bmsg, tx_len);
    }
  }

  Iwdg_Init();
  __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
  last_control_ms = HAL_GetTick();
  tim6_pending = 0U;
  watchdog_armed = true;
  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t b1_low_ms = 0U;
  uint32_t last_telemetry_tick = 0;

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Iwdg_Refresh();

    if (deadline_fault)
    {
      deadline_fault = false;
      user_disarmed = true;
      if (manual_test_active)
      {
        Manual_StopTest("DEADLINE");
      }
      else
      {
        BalanceController_EmergencyStop(&controller, "DEADLINE");
      }
      Uart_SendStr("EVENT MOTOR_OFF REASON=DEADLINE\r\n");
      Send_ModeLine();
    }

    Uart_PollCommand();

    bool tick_due = false;
    uint32_t tick_key = __get_PRIMASK();
    __disable_irq();
    if (tim6_pending > 0U)
    {
      tick_due = true;
      tim6_pending = 0U; /* Consume pending 5 ms tick without accumulating burst backlog */
    }
    __set_PRIMASK(tick_key);

    if (tick_due)
    {
      last_control_ms = HAL_GetTick();
      bool ran_calib = false;
      uint32_t t_loop_start = DWT->CYCCNT;
      uint32_t now_cycles = t_loop_start;
      float period_us = (loop_total_count > 0U && last_cycles != 0U)
                        ? ((float)(now_cycles - last_cycles) / ((float)SystemCoreClock / 1000000.0f))
                        : 5000.0f;
      if (loop_total_count > 0U && isfinite(period_us))
      {
        if (min_period_us == 0.0f || period_us < min_period_us) min_period_us = period_us;
        if (period_us > max_period_us) max_period_us = period_us;
      }
      float dt = last_cycles ? (float)(now_cycles - last_cycles) / (float)SystemCoreClock : 0.005f;
      last_cycles = now_cycles;
      if (!isfinite(dt) || dt < 0.002f || dt > 0.015f) dt = 0.005f;

      if (motor_sys.enc_ready)
      {
        Motor_ReadEncoders(&motor_sys);
      }

      if (manual_test_active)
      {
        uint32_t now_ms = HAL_GetTick();
        if (now_ms - manual_last_cmd_ms >= MANUAL_TEST_TIMEOUT_MS)
        {
          Manual_StopTest("TIMEOUT");
        }
        else if (now_ms - manual_last_log_ms >= 250U)
        {
          float dt_win_s = (float)(now_ms - manual_last_log_ms) / 1000.0f;
          if (dt_win_s < 0.05f) dt_win_s = 0.25f;
          int32_t d_left = motor_sys.enc_left_total - manual_prev_enc_left;
          int32_t d_right = motor_sys.enc_right_total - manual_prev_enc_right;
          manual_prev_enc_left = motor_sys.enc_left_total;
          manual_prev_enc_right = motor_sys.enc_right_total;
          manual_last_log_ms = now_ms;

          float cps_l = (float)d_left / dt_win_s;
          float cps_r = (float)d_right / dt_win_s;
          float rpm_l = (cps_l * 60.0f) / DEFAULT_ENC_CPR;
          float rpm_r = (cps_r * 60.0f) / DEFAULT_ENC_CPR;
          long cps_l_i = lroundf(cps_l);
          long cps_r_i = lroundf(cps_r);
          long rpm_l_x10 = lroundf(rpm_l * 10.0f);
          long rpm_r_x10 = lroundf(rpm_r * 10.0f);

          char mbuf[192];
          int mlen = snprintf(mbuf, sizeof(mbuf),
            "[MAN] t:%5lums | Req(L,R):%4d,%4d | Drv(L,R):%4d,%4d | EncTot:%7ld,%7ld | CPS:%6ld,%6ld | RPM:%s%ld.%ld,%s%ld.%ld\r\n",
            (unsigned long)(now_ms - manual_start_ms),
            (int)manual_req_left, (int)manual_req_right,
            (int)motor_sys.left, (int)motor_sys.right,
            (long)motor_sys.enc_left_total, (long)motor_sys.enc_right_total,
            cps_l_i, cps_r_i,
            (rpm_l_x10 < 0L) ? "-" : "", labs(rpm_l_x10) / 10L, labs(rpm_l_x10) % 10L,
            (rpm_r_x10 < 0L) ? "-" : "", labs(rpm_r_x10) / 10L, labs(rpm_r_x10) % 10L);
          if (mlen > 0)
          {
            uint16_t tx_len = (mlen < (int)sizeof(mbuf)) ? (uint16_t)mlen : (uint16_t)(sizeof(mbuf) - 1U);
            Uart_SendBytes((const uint8_t *)mbuf, tx_len);
          }
        }
      }
      else if (!imu.ready)
      {
        uint32_t now_ms = HAL_GetTick();
        if (!user_disarmed && (now_ms - last_imu_retry_ms >= IMU_RETRY_INTERVAL_MS))
        {
          last_imu_retry_ms = now_ms;
          SelfBalance_TryRecoverImu();
          ran_calib = true;
        }
      }
      else
      {
        uint32_t t_imu_start = DWT->CYCCNT;
        bool imu_ok = ICM20602_UpdateAngle(&imu, dt);
        uint32_t t_imu_end = DWT->CYCCNT;
        last_imu_us = (float)(t_imu_end - t_imu_start) / ((float)SystemCoreClock / 1000000.0f);

        if (imu_ok)
        {
          if (!controller.armed && !user_disarmed)
          {
            (void)BalanceController_Arm(&controller);
          }
          if (controller.armed)
          {
            bool was_waiting = controller.fall_waiting;
            uint32_t t_ppo_start = DWT->CYCCNT;
            (void)BalanceController_Update(&controller, dt);
            uint32_t t_ppo_end = DWT->CYCCNT;
            if (controller.fall_waiting)
            {
              last_ppo_us = 0.0f;
              controller.last_rl_step_us = 0.0f;
            }
            else
            {
              if (was_waiting)
              {
                Reset_TimingStats();
              }
              last_ppo_us = (float)(t_ppo_end - t_ppo_start) / ((float)SystemCoreClock / 1000000.0f);
            }
          }
          else
          {
            last_ppo_us = 0.0f;
            controller.last_rl_step_us = 0.0f;
          }
        }
        else
        {
          /* ICM20602_UpdateAngle đọc I2C lỗi (kể cả sau retry/coasting): Ngắt khẩn cấp */
          if (controller.armed)
          {
            BalanceController_EmergencyStop(&controller, "I2C_ERR");
          }
        }

        if (cap_active && cap_count < CAP_SAMPLE_COUNT)
        {
          uint32_t cap_now = DWT->CYCCNT;
          CapSample_t *s = &cap_buf[cap_count];
          if (cap_count == 0U)
          {
            cap_start_cycles = cap_now;
          }
          s->dt_cycles = cap_now - cap_start_cycles;
          s->th_deg = imu.pitch_kalman - controller.nominal_balance_angle;
          s->g_raw_dps = (imu.tilt_axis == 0U) ? imu.gx : imu.gy;
          s->g_lpf_dps = imu.gyro_rate_pitch;
          s->x_m = controller.x;
          s->pwm_cmd = controller.output;
          s->pwm_drv_l = motor_sys.left;
          s->pwm_drv_r = motor_sys.right;
          s->imu_fresh = imu.last_read_fresh ? 1U : 0U;
          cap_count++;
          if (cap_count >= CAP_SAMPLE_COUNT)
          {
            cap_active = false;
            cap_ready = true;
            cap_done_notify = true;
          }
        }

        if (fast_log_mode >= 2U && cap_dump_state == 0U && imu_ok)
        {
          uint8_t div = (fast_log_mode == 3U) ? 2U : 4U;
          if (++fast_log_div >= div)
          {
            fast_log_div = 0U;
            Send_FastLogLine();
          }
        }
      }

      if (!ran_calib)
      {
        uint32_t t_loop_end = DWT->CYCCNT;
        last_exec_us = (float)(t_loop_end - t_loop_start) / ((float)SystemCoreClock / 1000000.0f);
        if (last_exec_us > max_exec_us) max_exec_us = last_exec_us;
        if (!manual_test_active && last_imu_us > max_imu_us) max_imu_us = last_imu_us;
        loop_total_count++;
        if (last_exec_us > 5000.0f)
        {
          loop_exec_over_5ms_count++;
        }
        if (loop_total_count > 1U && period_us > 5500.0f)
        {
          loop_period_over_5500_count++;
        }
      }
      else
      {
        last_exec_us = 0.0f;
        uint32_t clr_key = __get_PRIMASK();
        __disable_irq();
        tim6_pending = 0U;
        __set_PRIMASK(clr_key);
      }
    }

    /* Nút nhấn xanh B1 (PC13) giống Project_Motion:
     * Nhấn giữ > 60 ms -> ngắt motor, chờ nhả nút (có timeout chống treo) -> hiệu chuẩn IMU và tự ARM lại
     * (nếu đang giữ xe thẳng trong ±20° thì lấy luôn góc đó làm điểm 0 cân bằng). */
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
    {
      if (b1_low_ms == 0U)
      {
        b1_low_ms = HAL_GetTick();
      }
      else if (HAL_GetTick() - b1_low_ms > 60U)
      {
        bool prev_wd = watchdog_armed;
        watchdog_armed = false;
        if (manual_test_active)
        {
          Manual_StopTest("B1_CALIB");
        }
        Motor_Stop(&motor_sys);
        BalanceController_EmergencyStop(&controller, "B1_CALIB");
        uint32_t release_wait_start = HAL_GetTick();
        bool b1_stuck = false;
        while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
        {
          Iwdg_Refresh();
          if (HAL_GetTick() - release_wait_start >= B1_RELEASE_TIMEOUT_MS)
          {
            b1_stuck = true;
            break;
          }
          HAL_Delay(10);
        }
        b1_low_ms = 0U;
        if (b1_stuck)
        {
          user_disarmed = true;
          Uart_SendStr("[B1_WARN] Button stuck > 5s, calib aborted\r\n");
        }
        else
        {
          SelfBalance_CalibrateAndArm();
          if (imu.ready && isfinite(imu.pitch_kalman) && fabsf(imu.pitch_kalman) <= 20.0f)
          {
            controller.nominal_balance_angle = imu.pitch_kalman;
            (void)BalanceController_Arm(&controller);
            Reset_TimingStats();
          }
          Uart_SendStr(imu.ready ? "[B1] Calib & Arm OK\r\n" : "[B1] IMU calib FAIL\r\n");
        }
        last_control_ms = HAL_GetTick();
        tim6_pending = 0U;
        watchdog_armed = prev_wd;
      }
    }
    else
    {
      b1_low_ms = 0U;
    }

    /* Đèn xanh LD2 (PA5) giống Project_Motion:
     * - Sáng đứng: Xe đang đứng cân bằng (BALANCE)
     * - Nháy 200ms: Đã sẵn sàng, đang chờ dựng xe thẳng lên <= 18 độ (FALL_WAIT)
     * - Nháy nhanh 100ms: Đang chạy đo motor thủ công qua UART
     * - Tắt: Lỗi IMU hoặc DISARM */
    if (manual_test_active)
    {
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, ((HAL_GetTick() / 100U) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    else if (!imu.ready)
    {
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    }
    else if (controller.armed)
    {
      if (controller.fall_waiting)
      {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, ((HAL_GetTick() / 200U) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
      }
      else
      {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
      }
    }
    else
    {
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    }

    if (cap_done_notify)
    {
      char cmsg[128];
      int clen = snprintf(cmsg, sizeof(cmsg),
        "[CAP] Done %u samples (sample=%luB buf=%luB). Send DISARM then DUMP\r\n",
        (unsigned)CAP_SAMPLE_COUNT,
        (unsigned long)sizeof(CapSample_t),
        (unsigned long)sizeof(cap_buf));
      if (clen > 0)
      {
        uint16_t tx_len = (clen < (int)sizeof(cmsg)) ? (uint16_t)clen : (uint16_t)(sizeof(cmsg) - 1U);
        if (Uart_TrySendLine(cmsg, tx_len))
        {
          cap_done_notify = false;
        }
      }
    }

    Cap_ServiceDump();

    /* Telemetry định kỳ mỗi 1.0 giây (1000 ms) qua USART2 (non-blocking IT TX):
     * In trạng thái, thời gian cả vòng (Loop), Max exec, Min/Max chu kỳ thực (PerMin/PerMax),
     * IMU/MaxIMU, Ctrl, RL/MaxRL và 2 bộ đếm trễ (Exec>5ms, Per>5.5ms) trên tổng vòng (Tot) */
    if (cap_dump_state != 0U || fast_log_mode >= 2U)
    {
      last_telemetry_tick = HAL_GetTick();
    }
    else if (fast_log_mode == 1U)
    {
      if (!manual_test_active && (HAL_GetTick() - last_telemetry_tick >= 200U))
      {
        last_telemetry_tick = HAL_GetTick();
        Send_ModeLine();
      }
    }
    else if (!manual_test_active && (HAL_GetTick() - last_telemetry_tick >= 1000U))
    {
      last_telemetry_tick = HAL_GetTick();
      float th_deg = controller.imu ? (controller.imu->pitch_kalman - controller.nominal_balance_angle) : 0.0f;
      long th_cdeg = lroundf(th_deg * 100.0f);
      long x_mm = lroundf(controller.x * 1000.0f);
      const char *st = controller.reason ? controller.reason : "STOP";
      char tbuf[256];
      int len = snprintf(tbuf, sizeof(tbuf),
        "[STA] Arm:%d(%s) Mod:%d Th:%s%ld.%02ld X:%4ldmm PWM:%4d | Loop:%4ldus Max:%4ldus PerMin:%4ldus PerMax:%4ldus (IMU:%4ldus MaxIMU:%4ldus Ctrl:%4ldus RL:%4ldus MaxRL:%4ldus) Exec>5ms:%lu Per>5.5ms:%lu Tot:%lu\r\n",
        controller.armed ? 1 : 0,
        st,
        controller.ctrl_mode,
        (th_cdeg < 0L) ? "-" : "", labs(th_cdeg) / 100L, labs(th_cdeg) % 100L,
        x_mm,
        (int)lroundf(controller.output),
        lroundf(last_exec_us),
        lroundf(max_exec_us),
        lroundf(min_period_us),
        lroundf(max_period_us),
        lroundf(last_imu_us),
        lroundf(max_imu_us),
        lroundf(last_ppo_us),
        lroundf(controller.last_rl_step_us),
        lroundf(controller.max_rl_step_us),
        (unsigned long)loop_exec_over_5ms_count,
        (unsigned long)loop_period_over_5500_count,
        (unsigned long)loop_total_count);
      if (len > 0)
      {
        uint16_t tx_len = (len < (int)sizeof(tbuf)) ? (uint16_t)len : (uint16_t)(sizeof(tbuf) - 1U);
        Uart_SendBytes((const uint8_t *)tbuf, tx_len);
      }
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = IMU_I2C_TIMING;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, IMU_I2C_DNF) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */
  if (hi2c1.Init.Timing != IMU_I2C_TIMING)
  {
    hi2c1.Init.Timing = IMU_I2C_TIMING;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
      Error_Handler();
    }
    if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
    {
      Error_Handler();
    }
    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, IMU_I2C_DNF) != HAL_OK)
    {
      Error_Handler();
    }
  }
  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */
  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */
  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 7;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */
  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */
  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */
  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 7999;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 49;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */
  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|BIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, AIN1_Pin|AIN2_Pin|BIN1_Pin|RESERVED_LOW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : STBY_Pin */
  GPIO_InitStruct.Pin = STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STBY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin BIN2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin|BIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : AIN1_Pin AIN2_Pin BIN1_Pin RESERVED_LOW_Pin */
  GPIO_InitStruct.Pin = AIN1_Pin|AIN2_Pin|BIN1_Pin|RESERVED_LOW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Poll B1 (PC13) in main loop for debounce & stuck-button timeout; keep EXTI disabled */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void MX_LPUART1_UART_Init(void)
{
  LPUART1_MspInit_Custom();
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    if (tim6_pending < 255U)
    {
      tim6_pending++;
    }
    if (watchdog_armed && motor_sys.enabled &&
        (HAL_GetTick() - last_control_ms > CONTROL_WATCHDOG_MS))
    {
      Motor_EmergencyCut(&motor_sys);
      deadline_fault = true;
    }
  }
}

/**
  * @brief TIM2 Initialization Function (Encoder Left: PA0, PA1)
  */
static void MX_TIM2_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function (Encoder Right: PA6, PA7)
  */
static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
  __disable_irq();
  while (1) { }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
