/*
 * Motion_DK.c
 * HungDK
 *
 * Stepper motor control with trapezoidal motion profile
 */

#include "Motion_DK.h"

/*
 * Mapping chân:
 * DOF  | EN    | STEP  | DIR
 *  0   | PC13  | PC0   | PB2
 *  1   | PB12  | PC2   | PB9
 *  2   | PB8   | PC14  | PC15
 *  3   | PB5   | PB4   | PB3
 */
Axis_t axis[4] = {
    /* DOF 0 — tịnh tiến (0 -> 350mm = 70000 steps) */
    {
        .step_port = GPIOC, .step_pin = GPIO_PIN_0,
        .dir_port  = GPIOB, .dir_pin  = GPIO_PIN_2,
        .en_port   = GPIOC, .en_pin   = GPIO_PIN_13,
        .prescaler    = 0,
        .pos_current  = 0, .pos_max = 70000,
        .is_homed     = 0, .at_limit = 0,
        .steps_rem    = 0, .steps_to_run = 0,
        .profile_done = 0, .dir_current  = 0,
        .v_old = 0, .v_cur = 0, .v_min = 0, .v_max = 0, .accel = 0
    },

    /* DOF 1 — đế quay (0 -> 180° = 3600 steps) */
    {
        .step_port = GPIOC, .step_pin = GPIO_PIN_2,
        .dir_port  = GPIOB, .dir_pin  = GPIO_PIN_9,
        .en_port   = GPIOB, .en_pin   = GPIO_PIN_12,
        .prescaler    = 0,
        .pos_current  = 0, .pos_max = 3600,
        .is_homed     = 0, .at_limit = 0,
        .steps_rem    = 0, .steps_to_run = 0,
        .profile_done = 0, .dir_current  = 0,
        .v_old = 0, .v_cur = 0, .v_min = 0, .v_max = 0, .accel = 0
    },

    /* DOF 2 — khớp quay (0 -> 125° = 2700 steps) */
    {
        .step_port = GPIOC, .step_pin = GPIO_PIN_14,
        .dir_port  = GPIOC, .dir_pin  = GPIO_PIN_15,
        .en_port   = GPIOB, .en_pin   = GPIO_PIN_8,
        .prescaler    = 0,
        .pos_current  = 0, .pos_max = 2700,
        .is_homed     = 0, .at_limit = 0,
        .steps_rem    = 0, .steps_to_run = 0,
        .profile_done = 0, .dir_current  = 0,
        .v_old = 0, .v_cur = 0, .v_min = 0, .v_max = 0, .accel = 0
    },

    /* DOF 3 — khớp quay (0 -> 125° = 2700 steps) */
    {
        .step_port = GPIOB, .step_pin = GPIO_PIN_4,
        .dir_port  = GPIOB, .dir_pin  = GPIO_PIN_3,
        .en_port   = GPIOB, .en_pin   = GPIO_PIN_5,
        .prescaler    = 0,
        .pos_current  = 0, .pos_max = 2700,
        .is_homed     = 0, .at_limit = 0,
        .steps_rem    = 0, .steps_to_run = 0,
        .profile_done = 0, .dir_current  = 0,
        .v_old = 0, .v_cur = 0, .v_min = 0, .v_max = 0, .accel = 0
    }
};


/* =========================================================
 * Chuyển đổi đơn vị -> steps
 *
 * DOF 0: mm    (0 -> 350mm)     200   steps/mm
 * DOF 1: độ   (0 -> 180°)       20    steps/độ
 * DOF 2: độ   (-35° -> 90°)     21.6  steps/độ, home = -35°
 * DOF 3: độ   (-35° -> 90°)     21.6  steps/độ, home = -35°
 * ========================================================= */

#define DOF0_STEPS_PER_MM   200.0f
#define DOF1_STEPS_PER_DEG  20.0f
#define DOF2_STEPS_PER_DEG  21.6f
#define DOF3_STEPS_PER_DEG  21.6f
#define DOF2_HOME_OFFSET    35.0f   /* -35° là vị trí home (= 0 step) */
#define DOF3_HOME_OFFSET    35.0f

/* =========================================================
* API user.
* ========================================================= */
void stop_all_EMG()
{
    __disable_irq();
}

/* Tính toán soft timer cho từng động cơ hàm này được gọi trong tim 4 */
void Softimer_calc()
{
    for( i = 0; i <= 3; i++){
        if(axis[i].; 
        
    }

}


/* =========================================================
 * Di chuyển 1 động cơ đến vị trí target
 * ========================================================= */

/* Tính prescaler từ tốc độ (steps/s) */
static uint16_t calc_prescaler(uint32_t speed)
{
    if (speed == 0) speed = 1;
    uint16_t psc = (uint16_t)(TIM4_FREQ / (speed * 2));
    return (psc == 0) ? 1 : psc;
}

/* Di chuyển 1 axis đến vị trí target_steps */
void Axis_MoveTo(uint8_t dof, uint32_t target_steps, uint32_t speed)
{
    if (dof >= 4) return;
    Axis_t *a = &axis[dof];

    /* Giới hạn target */
    if (target_steps > a->pos_max) target_steps = a->pos_max;

    /* Tính số step cần di chuyển */
    int32_t delta = (int32_t)target_steps - (int32_t)a->pos_current;
    if (delta == 0) return;

    /* Set DIR -- chỉ thay đổi khi cần */
    uint8_t new_dir = (delta > 0) ? 0u : 1u;
    if (new_dir != a->dir_current) {
        GPIO_PinState state = (new_dir == 1) ? GPIO_PIN_SET : GPIO_PIN_RESET;
        HAL_GPIO_WritePin(a->dir_port, a->dir_pin, state);
        a->dir_current = new_dir;
    }

    uint32_t abs_delta = (delta > 0) ? (uint32_t)delta : (uint32_t)(-delta);

    a->prescaler    = calc_prescaler(speed);
    a->steps_rem    = (int32_t)abs_delta;
    a->steps_to_run = abs_delta;
    a->v_cur        = speed;
    a->v_old        = speed;
    a->v_min        = speed;
    a->v_max        = speed;
    a->profile_done = 0;
}

/* =========================================================
 * Di chuyển 4 động cơ cùng lúc, đến đích cùng thời điểm
 * v_max áp dụng cho axis có nhiều steps nhất.
 * Các axis khác tự giảm tốc theo tỉ lệ.
 * ========================================================= */
void Motion_MoveTo4(uint32_t pos0, uint32_t pos1,
                    uint32_t pos2, uint32_t pos3,
                    uint32_t v_max)
{
    uint32_t targets[4] = {pos0, pos1, pos2, pos3};
    int32_t  delta[4];
    uint32_t abs_delta[4];
    uint32_t max_delta = 0;

    /* Tính delta và tìm max */
    for (int i = 0; i < 4; i++) {
        if (targets[i] > axis[i].pos_max) targets[i] = axis[i].pos_max;
        delta[i]     = (int32_t)targets[i] - (int32_t)axis[i].pos_current;
        abs_delta[i] = (delta[i] < 0) ? (uint32_t)(-delta[i]) : (uint32_t)delta[i];
        if (abs_delta[i] > max_delta) max_delta = abs_delta[i];
    }

    if (max_delta == 0) return;

    __disable_irq();
    for (int i = 0; i < 4; i++) {
        Axis_t *a = &axis[i];

        if (abs_delta[i] == 0) {
            a->steps_rem = 0;
            continue;
        }

        /* Set DIR -- chỉ thay đổi khi cần */
        uint8_t new_dir = (delta[i] > 0) ? 0u : 1u;
        if (new_dir != a->dir_current) {
            GPIO_PinState state = (new_dir == 1) ? GPIO_PIN_SET : GPIO_PIN_RESET;
            HAL_GPIO_WritePin(a->dir_port, a->dir_pin, state);
            a->dir_current = new_dir;
        }

        /* Tốc độ theo tỉ lệ -> đến đích cùng lúc */
        uint32_t v = (uint32_t)((float)v_max * (float)abs_delta[i] / (float)max_delta);
        if (v == 0) v = 1;

        a->prescaler    = calc_prescaler(v);
        a->steps_rem    = (int32_t)abs_delta[i];
        a->steps_to_run = abs_delta[i];
        a->v_cur        = v;
        a->v_old        = v;
        a->v_min        = v;
        a->v_max        = v_max;
        a->profile_done = 0;
    }
    __enable_irq();
}

/* DOF 0: nhập mm, trả về số step (từ home = 0mm) */
uint32_t DOF0_mm_to_steps(float mm)
{
    if (mm < 0.0f)     mm = 0.0f;
    if (mm > 350.0f)   mm = 350.0f;
    return (uint32_t)(mm * DOF0_STEPS_PER_MM);
}

/* DOF 1: nhập độ (0 -> 180°), trả về số step */
uint32_t DOF1_deg_to_steps(float deg)
{
    if (deg < 0.0f)    deg = 0.0f;
    if (deg > 180.0f)  deg = 180.0f;
    return (uint32_t)(deg * DOF1_STEPS_PER_DEG);
}

/* DOF 2: nhập độ (-35° -> 90°), trả về số step (home = -35° = 0 step) */
uint32_t DOF2_deg_to_steps(float deg)
{
    if (deg < -35.0f)  deg = -35.0f;
    if (deg > 90.0f)   deg = 90.0f;
    return (uint32_t)((deg + DOF2_HOME_OFFSET) * DOF2_STEPS_PER_DEG);
}

/* DOF 3: nhập độ (-35° -> 90°), trả về số step (home = -35° = 0 step) */
uint32_t DOF3_deg_to_steps(float deg)
{
    if (deg < -35.0f)  deg = -35.0f;
    if (deg > 90.0f)   deg = 90.0f;
    return (uint32_t)((deg + DOF3_HOME_OFFSET) * DOF3_STEPS_PER_DEG);
}

/* =========================================================
 * TIM4 ISR -- Pulse engine @ 40kHz
 * Mỗi tick: --prescaler_cnt; khi ==0 -> toggle STEP pin
 * steps_rem dem so xung thuc su (moi xung = 1 HIGH + 1 LOW)
 * ========================================================= */
static uint16_t s_psc_cnt[4] = {0, 0, 0, 0};
static uint8_t  s_step_hi[4] = {0, 0, 0, 0};  /* 1 = pin dang HIGH */

static void motion_step(void)
{
    for (int i = 0; i < 4; i++) {
        Axis_t *a = &axis[i];
        if (a->steps_rem <= 0 || a->prescaler == 0) continue;

        if (s_psc_cnt[i] == 0) {
            if (!s_step_hi[i]) {
                /* Phat xung HIGH */
                STEPPER_STEP_HIGH(a);
                s_step_hi[i] = 1;
                s_psc_cnt[i] = a->prescaler;
            } else {
                /* Ha xuong LOW -- dem 1 step hoan thanh */
                STEPPER_STEP_LOW(a);
                s_step_hi[i] = 0;
                s_psc_cnt[i] = a->prescaler;
                a->steps_rem--;
                if (a->steps_rem <= 0) {
                    a->profile_done = 1;
                }
            }
        } else {
            s_psc_cnt[i]--;
        }
    }
}

/* =========================================================
 * TIM5 ISR -- Velocity profile @ 1kHz
 * Trapezoidal: accel / const / decel
 * Chi update prescaler khi v_cur thay doi
 * ========================================================= */
static void motion_execute(void)
{
    for (int i = 0; i < 4; i++) {
        Axis_t *a = &axis[i];
        if (a->steps_rem <= 0 || a->accel == 0) continue;

        uint32_t rem = (a->steps_rem > 0) ? (uint32_t)a->steps_rem : 0u;

        /* So step can de giam toc: v^2 / (2*accel) */
        uint32_t decel_steps = (a->v_cur * a->v_cur) / (2u * a->accel);

        if (rem <= decel_steps) {
            /* Giam toc */
            if (a->v_cur > a->accel + a->v_min) {
                a->v_cur -= a->accel;
            } else {
                a->v_cur = a->v_min;
            }
        } else if (a->v_cur < a->v_max) {
            /* Tang toc */
            a->v_cur += a->accel;
            if (a->v_cur > a->v_max) a->v_cur = a->v_max;
        }

        /* Chi cap nhat prescaler khi toc do thay doi */
        if (a->v_cur != a->v_old) {
            a->prescaler = calc_prescaler(a->v_cur);
            a->v_old = a->v_cur;
        }
    }
}

void Motion_TIM_Callback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4) {
        motion_step();
    } else if (htim->Instance == TIM5) {
        motion_execute();
    }
}

/* =========================================================
 * Kiem tra tat ca axis da dung chua
 * ========================================================= */
uint8_t Motion_IsDone(void)
{
    for (int i = 0; i < 4; i++) {
        if (axis[i].steps_rem > 0) return 0;
    }
    return 1;
}

/* =========================================================
 * Cap nhat pos_current sau khi move xong (goi 1 lan/move)
 * ========================================================= */
void Motion_UpdatePos(void)
{
    for (int i = 0; i < 4; i++) {
        Axis_t *a = &axis[i];
        if (!a->profile_done) continue;

        uint32_t moved = a->steps_to_run;
        if (a->dir_current == 0) {
            /* Huong duong */
            if (a->pos_current + moved <= a->pos_max) {
                a->pos_current += moved;
            } else {
                a->pos_current = a->pos_max;
            }
        } else {
            /* Huong am */
            if (moved <= a->pos_current) {
                a->pos_current -= moved;
            } else {
                a->pos_current = 0;
            }
        }
        a->profile_done = 0;
    }
}

/* =========================================================
 * Enable / Disable tat ca driver
 * ========================================================= */
void Motion_EnableAll(void)
{
    for (int i = 0; i < 4; i++) {
        STEPPER_ENABLE(&axis[i]);
    }
}

void Motion_DisableAll(void)
{
    for (int i = 0; i < 4; i++) {
        STEPPER_DISABLE(&axis[i]);
    }
}