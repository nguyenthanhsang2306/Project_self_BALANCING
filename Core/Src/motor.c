#include "motor.h"
#include "board_config.h"
#include <string.h>

static void standby(bool on) {
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_0,on?GPIO_PIN_SET:GPIO_PIN_RESET);
}

static void direction(int16_t left,int16_t right) {
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,left>0?GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,left<0?GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_6,right>0?GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,right<0?GPIO_PIN_SET:GPIO_PIN_RESET);
}

void Motor_EmergencyCut(Motor_System_t *s) {
    s->cut=true; s->enabled=false;
    __DMB();
    standby(false);
    if(s->ready) {
        __HAL_TIM_SET_COMPARE(s->timer,TIM_CHANNEL_1,0);
        __HAL_TIM_SET_COMPARE(s->timer,TIM_CHANNEL_2,0);
        s->timer->Instance->EGR=TIM_EGR_UG;
    }
}

void Motor_Stop(Motor_System_t *s) {
    uint32_t key=__get_PRIMASK(); __disable_irq();
    Motor_EmergencyCut(s);
    direction(0,0); s->left=s->right=0;
    standby(false);
    __set_PRIMASK(key);
}

bool Motor_Init(Motor_System_t *s,TIM_HandleTypeDef *timer,TIM_HandleTypeDef *enc_l,TIM_HandleTypeDef *enc_r) {
    memset(s,0,sizeof(*s)); s->cut=true; standby(false);
    s->limit=DEFAULT_PWM_LIMIT; s->deadband=DEFAULT_DEADBAND;
    s->left_sign=DEFAULT_LEFT_SIGN; s->right_sign=DEFAULT_RIGHT_SIGN;
    s->enc_left_sign=DEFAULT_ENC_LEFT_SIGN; s->enc_right_sign=DEFAULT_ENC_RIGHT_SIGN;

    if(!timer || timer->Instance!=TIM1) return false;
    timer->Instance->CR1 &= ~(TIM_CR1_DIR | TIM_CR1_CMS);
    timer->Instance->PSC = 7U;
    timer->Instance->ARR = 999U;
    timer->Instance->EGR = TIM_EGR_UG;
    s->timer=timer;
    __HAL_TIM_SET_COMPARE(timer,TIM_CHANNEL_1,0);
    __HAL_TIM_SET_COMPARE(timer,TIM_CHANNEL_2,0);
    if(HAL_TIM_PWM_Start(timer,TIM_CHANNEL_1)!=HAL_OK) return false;
    if(HAL_TIM_PWM_Start(timer,TIM_CHANNEL_2)!=HAL_OK) {
        (void)HAL_TIM_PWM_Stop(timer,TIM_CHANNEL_1); return false;
    }

    /* Kích hoạt MOE (Main Output Enable) cho TIM1 để xuất xung ra chân PA8 & PA9 */
    __HAL_TIM_MOE_ENABLE(timer);

    /* Khởi tạo Encoder và kiểm tra chặt trạng thái từng kênh (KHÔNG bỏ qua mã lỗi HAL) */
    if(enc_l && enc_r) {
        s->enc_left = enc_l;
        s->enc_right = enc_r;
        s->enc_left_ready  = (HAL_TIM_Encoder_Start(enc_l, TIM_CHANNEL_ALL) == HAL_OK);
        s->enc_right_ready = (HAL_TIM_Encoder_Start(enc_r, TIM_CHANNEL_ALL) == HAL_OK);
        if(s->enc_left_ready) {
            s->prev_cnt_left = (uint16_t)__HAL_TIM_GET_COUNTER(enc_l);
        }
        if(s->enc_right_ready) {
            s->prev_cnt_right = (uint16_t)__HAL_TIM_GET_COUNTER(enc_r);
        }
        s->enc_ready = (s->enc_left_ready && s->enc_right_ready);
    }

    s->ready=true; Motor_Stop(s); return true;
}

void Motor_ReadEncoders(Motor_System_t *s) {
    if(!s->enc_ready) return;
    uint16_t curr_l = (uint16_t)__HAL_TIM_GET_COUNTER(s->enc_left);
    uint16_t curr_r = (uint16_t)__HAL_TIM_GET_COUNTER(s->enc_right);

    /* Phép trừ số nguyên 16-bit có dấu tự động xử lý tràn số Modulo 65536 */
    int16_t diff_l = (int16_t)(curr_l - s->prev_cnt_left);
    int16_t diff_r = (int16_t)(curr_r - s->prev_cnt_right);

    s->prev_cnt_left = curr_l;
    s->prev_cnt_right = curr_r;

    s->enc_left_delta = diff_l * s->enc_left_sign;
    s->enc_right_delta = diff_r * s->enc_right_sign;

    s->enc_left_total += s->enc_left_delta;
    s->enc_right_total += s->enc_right_delta;
}

void Motor_ResetEncoders(Motor_System_t *s) {
    s->enc_left_delta = 0;
    s->enc_right_delta = 0;
    s->enc_left_total = 0;
    s->enc_right_total = 0;
    if(s->enc_ready) {
        s->prev_cnt_left = (uint16_t)__HAL_TIM_GET_COUNTER(s->enc_left);
        s->prev_cnt_right = (uint16_t)__HAL_TIM_GET_COUNTER(s->enc_right);
    }
}

bool Motor_Enable(Motor_System_t *s) {
    uint32_t key=__get_PRIMASK(); __disable_irq();
    if(!s->ready) { __set_PRIMASK(key); return false; }
    s->cut=false; s->enabled=true;
    __DMB();
    standby(true);
    __set_PRIMASK(key);
    return true;
}

static int32_t deadband_signed(int32_t value,int16_t limit,int16_t deadband) {
    if(!value || (deadband>0 && value>=-2 && value<=2)) return 0;
    int32_t magnitude=value<0?-value:value;
    /* Bù vùng chết mềm tuyến tính quanh điểm 0 (|value| < MOTOR_DEADBAND_RAMP):
     * - Hạ độ dốc quanh 0 để nhiễu gyro không đập qua lại độ rơ hộp số GA12-N20.
     * - Không tạo vùng chết phẳng (luôn có mô-men tỷ lệ ngay từ |value| >= 1).
     * - Từ |value| >= MOTOR_DEADBAND_RAMP, cấp đủ 100% deadband để thắng ma sát tĩnh. */
    const int32_t ramp = (MOTOR_DEADBAND_RAMP > 0) ? MOTOR_DEADBAND_RAMP : 1;
    int32_t db = (magnitude < ramp) ? (((int32_t)deadband * magnitude) / ramp) : (int32_t)deadband;
    magnitude += db;
    if(magnitude>limit) magnitude=limit;
    return value<0?-magnitude:magnitude;
}

/* Cộng value + ff_pwm trước khi bù vùng chết để khi xe đang chạy (PID cắt ngang 0)
 * không bị bước nhảy ±deadband gây giật thân/gật gù. */
static int16_t output_with_ff(int16_t value,int16_t ff_pwm,int16_t limit,int16_t deadband,int8_t sign) {
    int32_t total = deadband_signed((int32_t)value + (int32_t)ff_pwm, limit, deadband);
    if(total > limit) total = limit;
    else if(total < -limit) total = -limit;
    return (int16_t)(total * sign);
}

static bool apply_with_ff(Motor_System_t *s,int16_t left,int16_t right,int16_t ff_pwm,int16_t limit,int16_t deadband) {
    uint32_t key=__get_PRIMASK(); __disable_irq();
    if(!s->ready || !s->enabled || s->cut) { __set_PRIMASK(key); return false; }
    left=output_with_ff(left,ff_pwm,limit,deadband,s->left_sign);
    right=output_with_ff(right,ff_pwm,limit,deadband,s->right_sign);

    bool changed=((left>0)-(left<0))!=((s->left>0)-(s->left<0)) ||
                 ((right>0)-(right<0))!=((s->right>0)-(s->right<0));
    if(changed) { direction(left,right); }
    /* Cập nhật trực tiếp CCR1/CCR2 trên nền PWM 10 kHz (chu kỳ 100 us);
     * TUYỆT ĐỐI KHÔNG ghi TIM_EGR_UG khi đảo chiều để tránh xóa TIM1->CNT giữa chu kỳ
     * gây giãn xung bất thường trên bánh còn lại và làm gằn hộp số N20 quanh điểm 0. */
    __HAL_TIM_SET_COMPARE(s->timer,TIM_CHANNEL_1,left<0?-left:left);
    __HAL_TIM_SET_COMPARE(s->timer,TIM_CHANNEL_2,right<0?-right:right);
    s->left=left; s->right=right;
    standby(true);
    __set_PRIMASK(key); return true;
}

bool Motor_SetSpeed(Motor_System_t *s,int16_t left,int16_t right) {
    return apply_with_ff(s,left,right,0,s->limit,s->deadband);
}

bool Motor_SetSpeedWithFeedforward(Motor_System_t *s,int16_t left,int16_t right,int16_t ff_pwm) {
    return apply_with_ff(s,left,right,ff_pwm,s->limit,s->deadband);
}

bool Motor_SetSpeedRaw(Motor_System_t *s,int16_t left,int16_t right) {
    return apply_with_ff(s,left,right,0,s->limit,0);
}

bool Motor_SetManual(Motor_System_t *s,int16_t left,int16_t right) {
    return apply_with_ff(s,left,right,0,MANUAL_MAX_PWM,0);
}
