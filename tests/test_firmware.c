#include "board_config.h"
#include "pid.h"
#include "motor.h"
#include "icm20602.h"
#include "balance_controller.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

TIM_TypeDef mock_tim1 = { .PSC = 7U, .ARR = 999U };
TIM_TypeDef mock_tim2 = { .PSC = 0U, .ARR = 65535U };
TIM_TypeDef mock_tim3 = { .PSC = 0U, .ARR = 65535U };
RCC_TypeDef mock_rcc;
GPIO_TypeDef mock_a, mock_b, mock_c;
uint32_t SystemCoreClock = 80000000U;

static uint32_t mock_tick = 0U;
static I2C_HandleTypeDef mock_i2c;
static TIM_HandleTypeDef mock_htim1 = { &mock_tim1 };
static TIM_HandleTypeDef mock_htim2 = { &mock_tim2 };
static TIM_HandleTypeDef mock_htim3 = { &mock_tim3 };

static bool mock_i2c_error = false;
static bool mock_imu_stale = false;
static bool mock_moving = false;
static bool mock_force_nan_imu = false;
static bool mock_second_pwm_fail = false;
static bool mock_enc_start_fail = false;
static float mock_tilt_deg = 0.0f;
static float mock_gyro_dps = 0.0f;
static uint32_t mock_read_cnt = 0U;
static uint32_t mock_standby_low_count = 0U;
static uint32_t mock_pwm_stop_count = 0U;

uint32_t HAL_GetTick(void) { return mock_tick; }
void HAL_Delay(uint32_t ms) { mock_tick += ms; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, uint32_t value)
{
    if (port == GPIOC && pin == GPIO_PIN_0 && value == GPIO_PIN_RESET)
    {
        mock_standby_low_count++;
    }
    if (value != 0U)
    {
        port->ODR |= pin;
    }
    else
    {
        port->ODR &= ~(uint32_t)pin;
    }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return ((port->ODR & pin) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin)
{
    port->ODR ^= pin;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    if (channel == TIM_CHANNEL_2 && mock_second_pwm_fail) return HAL_ERROR;
    htim->Instance->CR1 |= TIM_CR1_CEN;
    htim->Instance->BDTR |= TIM_BDTR_MOE;
    htim->Instance->CCER |= (channel == TIM_CHANNEL_1) ? TIM_CCER_CC1E : TIM_CCER_CC2E;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t channel)
{
    htim->Instance->CCER &= ~(uint32_t)((channel == TIM_CHANNEL_1) ? TIM_CCER_CC1E : TIM_CCER_CC2E);
    mock_pwm_stop_count++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    (void)htim;
    (void)channel;
    return mock_enc_start_fail ? HAL_ERROR : HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t dev_addr,
                                    uint16_t mem_addr, uint16_t mem_size,
                                    uint8_t *p_data, uint16_t size, uint32_t timeout)
{
    (void)hi2c; (void)dev_addr; (void)mem_addr; (void)mem_size;
    (void)p_data; (void)size; (void)timeout;
    return mock_i2c_error ? HAL_ERROR : HAL_OK;
}

static void pack_i16(uint8_t *b, int16_t v)
{
    b[0] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
    b[1] = (uint8_t)((uint16_t)v & 0xFFU);
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t dev_addr,
                                   uint16_t mem_addr, uint16_t mem_size,
                                   uint8_t *p_data, uint16_t size, uint32_t timeout)
{
    (void)hi2c; (void)dev_addr; (void)mem_size; (void)timeout;
    if (mock_i2c_error) return HAL_ERROR;
    memset(p_data, 0, size);

    if (mem_addr == 0x75U && size >= 1U)
    {
        p_data[0] = 0x12U; /* ICM-20602 WHO_AM_I */
    }
    else if (mem_addr == 0x3AU && size == 15U)
    {
        p_data[0] = mock_imu_stale ? 0U : 1U;
        float angle_rad = mock_tilt_deg * 0.01745329252f;
        int16_t ax = (int16_t)lroundf(-sinf(angle_rad) * 16384.0f);
        int16_t ay = (int16_t)lroundf(sinf(angle_rad) * 16384.0f);
        int16_t az = (int16_t)lroundf(cosf(angle_rad) * 16384.0f);
        if (mock_force_nan_imu)
        {
            ax = 0; ay = 0; az = 0;
        }
        pack_i16(p_data + 1, ax);
        pack_i16(p_data + 3, ay);
        pack_i16(p_data + 5, az);

        int16_t jitter = mock_moving ? (((mock_read_cnt++ & 1U) != 0U) ? 400 : -400) : 0;
        int16_t gx_lsb = (int16_t)lroundf(IMU_GYRO_X_OFFSET_LSB + mock_gyro_dps * 65.5f) + jitter;
        int16_t gy_lsb = (int16_t)lroundf(IMU_GYRO_Y_OFFSET_LSB + mock_gyro_dps * 65.5f) + jitter;
        int16_t gz_lsb = (int16_t)lroundf(IMU_GYRO_Z_OFFSET_LSB);
        pack_i16(p_data + 9, gx_lsb);
        pack_i16(p_data + 11, gy_lsb);
        pack_i16(p_data + 13, gz_lsb);
    }
    return HAL_OK;
}

static void reset_mocks(void)
{
    mock_tick = 100U;
    mock_i2c_error = false;
    mock_imu_stale = false;
    mock_moving = false;
    mock_force_nan_imu = false;
    mock_second_pwm_fail = false;
    mock_enc_start_fail = false;
    mock_tilt_deg = DEFAULT_ZERO_DEG;
    mock_gyro_dps = 0.0f;
    mock_read_cnt = 0U;
    mock_standby_low_count = 0U;
    mock_pwm_stop_count = 0U;
    mock_tim1 = (TIM_TypeDef){ .PSC = 7U, .ARR = 999U };
    mock_tim2 = (TIM_TypeDef){ .PSC = 0U, .ARR = 65535U };
    mock_tim3 = (TIM_TypeDef){ .PSC = 0U, .ARR = 65535U };
    memset(&mock_a, 0, sizeof(mock_a));
    memset(&mock_b, 0, sizeof(mock_b));
    memset(&mock_c, 0, sizeof(mock_c));
}

static void test_pid(void)
{
    PID_t pid;
    PID_Init(&pid, 10.0f, 5.0f, 2.0f, -100.0f, 100.0f, 50.0f);
    PID_SetTarget(&pid, 10.0f);

    float out = PID_ComputeWithDerivative(&pid, 8.0f, 1.0f, 0.01f);
    assert(fabsf(out - (10.0f * 2.0f + 5.0f * 0.02f + 2.0f * 1.0f)) < 1e-4f);

    PID_SetTarget(&pid, 50.0f);
    float prev_i = pid.integral;
    float sat = PID_ComputeWithDerivative(&pid, 0.0f, 0.0f, 0.1f);
    assert(sat == 100.0f);
    assert(pid.integral == prev_i);

    assert(PID_ComputeWithDerivative(&pid, NAN, 0.0f, 0.01f) == 0.0f);
    assert(pid.integral == 0.0f && pid.prev_error == 0.0f);
    assert(PID_Compute(&pid, 0.0f, 0.0f) == 0.0f);
}

static void test_motor(void)
{
    reset_mocks();
    Motor_System_t m;

    mock_second_pwm_fail = true;
    assert(!Motor_Init(&m, &mock_htim1, &mock_htim2, &mock_htim3));
    assert(mock_pwm_stop_count == 1U);

    reset_mocks();
    mock_enc_start_fail = true;
    assert(!Motor_Init(&m, &mock_htim1, &mock_htim2, &mock_htim3));
    assert(mock_pwm_stop_count == 2U);

    reset_mocks();
    assert(Motor_Init(&m, &mock_htim1, &mock_htim2, &mock_htim3));
    assert(m.ready && m.enc_ready);
    assert((mock_tim1.BDTR & TIM_BDTR_MOE) != 0U);

    assert(!Motor_SetSpeed(&m, 50, 50));
    assert(Motor_Enable(&m));
    assert(Motor_SetSpeed(&m, 200, -200));
    assert(m.left == -(200 + DEFAULT_DEADBAND));
    assert(m.right == (200 + DEFAULT_DEADBAND));

    assert(Motor_SetSpeed(&m, 5000, -5000));
    assert(m.left == -DEFAULT_PWM_LIMIT);
    assert(m.right == DEFAULT_PWM_LIMIT);

    Motor_EmergencyCut(&m);
    assert(m.cut && !m.enabled);
    assert(mock_tim1.CCR1 == 0U && mock_tim1.CCR2 == 0U);
    assert((GPIOC->ODR & GPIO_PIN_0) == 0U);
    assert(!Motor_SetSpeed(&m, 200, 200));

    mock_tim2.CNT = 65530U;
    mock_tim3.CNT = 5U;
    Motor_ResetEncoders(&m);
    mock_tim2.CNT = 10U;
    mock_tim3.CNT = 65530U;
    Motor_ReadEncoders(&m);
    assert(m.enc_left_delta == 16 * m.enc_left_sign);
    assert(m.enc_right_delta == -11 * m.enc_right_sign);
    assert(m.enc_left_total == m.enc_left_delta);
    assert(m.enc_right_total == m.enc_right_delta);
}

static void test_icm20602(void)
{
    reset_mocks();
    ICM20602_t imu;

    mock_i2c_error = true;
    assert(!ICM20602_Init(&imu, &mock_i2c));

    /* Moving during calibration must fail with IMU_MOVING */
    reset_mocks();
    mock_moving = true;
    assert(ICM20602_Init(&imu, &mock_i2c));
    assert(imu.whoami == 0x12U);
    assert(!ICM20602_Calibrate(&imu, 40U));
    assert(strcmp(imu.error, "IMU_MOVING") == 0);

    /* Hot recover works even without stationary calib using locked 12k-sample bias */
    mock_moving = false;
    assert(ICM20602_Recover(&imu, &mock_i2c));
    assert(imu.ready);
    assert(fabsf(imu.gyro_x_offset - IMU_GYRO_X_OFFSET_LSB) < 1e-4f);
    assert(fabsf(imu.gyro_y_offset - IMU_GYRO_Y_OFFSET_LSB) < 1e-4f);
    assert(fabsf(imu.gyro_z_offset - IMU_GYRO_Z_OFFSET_LSB) < 1e-4f);

    /* Verify PPO v3 hardware default constants */
    assert(DEFAULT_DEADBAND == 85);
    assert(MOTOR_DEADBAND_RAMP == 90);
    assert(fabsf(DEFAULT_PPO_BOOST - 1.00f) < 1e-5f);
    assert(fabsf(DEFAULT_PPO_LPF_ALPHA - 0.70f) < 1e-5f);
    assert(fabsf(DEFAULT_ZERO_DEG - 5.15f) < 1e-5f);

    /* Stationary calibration */
    assert(ICM20602_Calibrate(&imu, 40U));
    assert(imu.ready && imu.last_read_fresh);
    assert(fabsf(imu.pitch_kalman - DEFAULT_ZERO_DEG) < 0.25f);

    /* Verify gyro_rate_pitch subtracts Kalman bias */
    imu.kalman.bias = 2.0f;
    mock_gyro_dps = 2.0f;
    for (unsigned i = 0U; i < 12U; i++)
    {
        mock_tick += 5U;
        assert(ICM20602_UpdateAngle(&imu, 0.005f));
    }
    assert(fabsf(imu.gyro_rate_pitch) < 0.25f);
    imu.kalman.bias = 0.0f;
    mock_gyro_dps = 0.0f;

    /* Linear acceleration clamping & NaN guard */
    ICM20602_SetLinearAccel(&imu, 2.0f);
    assert(fabsf(imu.lin_acc_g - IMU_MAX_LIN_ACC_G) < 1e-5f);
    ICM20602_SetLinearAccel(&imu, NAN);
    assert(imu.lin_acc_g == 0.0f);

    /* Stale DATA_RDY coasts for up to IMU_MAX_CONSEC_MISS ticks, then fails with IMU_STALE */
    mock_imu_stale = true;
    for (unsigned i = 0U; i < IMU_MAX_CONSEC_MISS; i++)
    {
        mock_tick += 5U;
        assert(ICM20602_UpdateAngle(&imu, 0.005f));
        assert(!imu.last_read_fresh);
    }
    mock_tick += 5U;
    assert(!ICM20602_UpdateAngle(&imu, 0.005f));
    assert(!imu.ready);
    assert(strcmp(imu.error, "IMU_STALE") == 0);
}

static void test_balance_controller(void)
{
    reset_mocks();
    ICM20602_t imu;
    Motor_System_t motor;
    BalanceController_t ctrl;

    assert(ICM20602_Init(&imu, &mock_i2c));
    assert(ICM20602_Calibrate(&imu, 40U));
    assert(Motor_Init(&motor, &mock_htim1, &mock_htim2, &mock_htim3));
    BalanceController_Init(&ctrl, &imu, &motor);

    /* Arm upright -> balancing & STBY HIGH */
    assert(BalanceController_Arm(&ctrl));
    assert(ctrl.armed && !ctrl.fall_waiting);
    assert((GPIOC->ODR & GPIO_PIN_0) != 0U);

    /* Test all 4 control modes produce bounded finite PWM */
    uint8_t modes[] = {
        CTRL_MODE_PID,
        CTRL_MODE_ADRC,
        CTRL_MODE_HYBRID_ADRC_RL,
        CTRL_MODE_PPO_DIRECT
    };
    mock_tilt_deg = DEFAULT_ZERO_DEG + 3.0f;
    mock_gyro_dps = 5.0f;
    mock_tick += 5U;
    assert(ICM20602_UpdateAngle(&imu, 0.005f));
    for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); i++)
    {
        BalanceController_SetMode(&ctrl, modes[i]);
        assert(BalanceController_Arm(&ctrl));
        assert(BalanceController_Update(&ctrl, 0.005f));
        assert(isfinite(ctrl.output));
        assert(fabsf(ctrl.output) <= (float)motor.limit);
    }

    /* Fall (> 35 deg) enters FALL_WAIT and pulls STBY LOW; lift (<= 18 deg) re-enables STBY HIGH */
    mock_tilt_deg = DEFAULT_ZERO_DEG + 40.0f;
    mock_gyro_dps = 200.0f;
    for (int i = 0; i < 45; i++)
    {
        mock_tick += 5U;
        assert(ICM20602_UpdateAngle(&imu, 0.005f));
        if (fabsf(imu.pitch_kalman - ctrl.nominal_balance_angle) > FALL_ANGLE_DEG) break;
    }
    mock_gyro_dps = 0.0f;
    assert(BalanceController_Update(&ctrl, 0.005f));
    assert(ctrl.fall_waiting);
    assert(ctrl.output == 0.0f);
    assert((GPIOC->ODR & GPIO_PIN_0) == 0U);

    mock_tilt_deg = DEFAULT_ZERO_DEG;
    mock_gyro_dps = -200.0f;
    for (int i = 0; i < 45; i++)
    {
        mock_tick += 5U;
        assert(ICM20602_UpdateAngle(&imu, 0.005f));
        if (fabsf(imu.pitch_kalman - ctrl.nominal_balance_angle) <= FALL_RESUME_DEG) break;
    }
    mock_gyro_dps = 0.0f;
    mock_tick += 5U;
    assert(ICM20602_UpdateAngle(&imu, 0.005f));
    assert(BalanceController_Update(&ctrl, 0.005f));
    assert(!ctrl.fall_waiting);
    assert((GPIOC->ODR & GPIO_PIN_0) != 0U);

    /* enc_corr_left/right reset on EmergencyStop */
    ctrl.enc_corr_left = 150;
    ctrl.enc_corr_right = -150;
    BalanceController_EmergencyStop(&ctrl, "TEST_STOP");
    assert(!ctrl.armed);
    assert(ctrl.enc_corr_left == 0 && ctrl.enc_corr_right == 0);
}

int main(void)
{
    test_pid();
    test_motor();
    test_icm20602();
    test_balance_controller();
    printf("Project_self host unit tests: ALL PASSED\n");
    return 0;
}
