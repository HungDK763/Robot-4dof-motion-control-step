#ifndef MOTION_H
#define MOTION_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* ============================================================
 * Cấu hình hệ thống
 * ============================================================ */
#define NUM_DOF             4
#define MOVE_QUEUE_SIZE     16      // Số lệnh move tối đa trong queue
#define SEG_BUFFER_SIZE     32      // Số segment pre-computed cho stepper ISR

#define TIM4_FREQ           40000u  // Hz — tần số tối đa của stepper ISR
#define TIM5_FREQ           1000u   // Hz — tần số profile generator
#define TIM4_CLK            1000000u   // Hz — timer tick sau prescaler (72MHz / 72 = 1MHz)

/* Minimum step period (= max speed): 40kHz → 25µs */
#define MIN_STEP_PERIOD_US  25u
#define MAX_STEP_PERIOD_US  50000u  // 20 Hz — rất chậm, dùng lúc start/stop

/* Steps per unit (đơn vị: steps/mm hoặc steps/degree) */
#define SPU_DOF0    200.0f   // steps/mm
#define SPU_DOF1     20.0f   // steps/degree
#define SPU_DOF2     21.6f   // steps/degree
#define SPU_DOF3     21.6f   // steps/degree

/* Acceleration (đơn vị/s²) — điều chỉnh theo cơ cấu */
#define ACCEL_DOF0  500.0f   // mm/s²
#define ACCEL_DOF1  200.0f   // deg/s²
#define ACCEL_DOF2  200.0f   // deg/s²
#define ACCEL_DOF3  200.0f   // deg/s²

/* Feed rate mặc định (đơn vị/s) */
#define DEFAULT_FEED_DOF0   30.0f   // mm/s
#define DEFAULT_FEED_DOF1   30.0f   // deg/s
#define DEFAULT_FEED_DOF2   30.0f   // deg/s
#define DEFAULT_FEED_DOF3   30.0f   // deg/s

/* Homing feed rate (chậm hơn khi tìm endstop) */
#define HOME_FEED_FAST      0.5f    // tỉ lệ so với default feed
#define HOME_FEED_SLOW      0.1f
#define HOME_BACKOFF_MM     2.0f    // mm/deg lùi sau khi chạm endstop

/* ============================================================
 * Endstop mapping (logic đảo — 1 = chạm, 0 = chưa chạm)
 *
 * DOF 0 ← EndStop1  (PA12)
 * DOF 1 ← EndStop2  (PA11)
 * DOF 2 ← EndStop3  (PC6)
 * DOF 3 ← EndStop4  (PA1)
 * ============================================================ */
#define LIMIT_DOF0  (!HAL_GPIO_ReadPin(EndStop1_GPIO_Port, EndStop1_Pin))
#define LIMIT_DOF1  (!HAL_GPIO_ReadPin(EndStop2_GPIO_Port, EndStop2_Pin))
#define LIMIT_DOF2  (!HAL_GPIO_ReadPin(EndStop3_GPIO_Port, EndStop3_Pin))
#define LIMIT_DOF3  (!HAL_GPIO_ReadPin(EndStop4_GPIO_Port, EndStop4_Pin))

/* ============================================================
 * Stepper control macro
 * ============================================================ */
#define STEPPER_ENABLE(m)       HAL_GPIO_WritePin((m)->en_port,   (m)->en_pin,   GPIO_PIN_RESET)
#define STEPPER_DISABLE(m)      HAL_GPIO_WritePin((m)->en_port,   (m)->en_pin,   GPIO_PIN_SET)
#define STEPPER_DIR(m, state)   HAL_GPIO_WritePin((m)->dir_port,  (m)->dir_pin,  (state))
#define STEPPER_STEP_HIGH(m)    HAL_GPIO_WritePin((m)->step_port, (m)->step_pin, GPIO_PIN_SET)
#define STEPPER_STEP_LOW(m)     HAL_GPIO_WritePin((m)->step_port, (m)->step_pin, GPIO_PIN_RESET)

typedef struct {
    GPIO_TypeDef *en_port;
    uint16_t      en_pin;
    GPIO_TypeDef *step_port;
    uint16_t      step_pin;
    GPIO_TypeDef *dir_port;
    uint16_t      dir_pin;
    uint8_t       invert_dir;   // 1 = đảo chiều DIR
} Stepper_t;

/* ============================================================
 * Move queue entry
 * Planner nhận lệnh này, tính profile rồi nạp vào seg_buffer
 * ============================================================ */
typedef struct {
    int32_t  target_steps[NUM_DOF];  // vị trí tuyệt đối (steps)
    float    feed_rate[NUM_DOF];     // tốc độ tối đa mỗi axis (steps/s)
    float    accel[NUM_DOF];         // gia tốc mỗi axis (steps/s²)
    bool     valid;
} MoveEntry_t;

/* ============================================================
 * Segment — unit nhỏ nhất đưa xuống stepper ISR
 * Mỗi segment = 1 tick của TIM5 (1ms)
 * ============================================================ */
typedef struct {
    uint8_t  step_flags;        // bit 0..3 = DOF 0..3, set = pulse axis này
    uint8_t  dir_bits;          // bit 0..3 = direction (1 = negative)
    uint16_t reload_value;      // TIM4 ARR = (TIM4_CLK / step_freq) - 1
    bool     valid;
} StepSegment_t;

/* ============================================================
 * Trạng thái hệ thống
 * ============================================================ */
typedef enum {
    SYS_IDLE    = 0,
    SYS_RUN     = 1,
    SYS_HOLD    = 2,    // feed hold
    SYS_HOMING  = 3,
    SYS_ALARM   = 4,
} SysState_t;

/* ============================================================
 * Homing FSM state
 * ============================================================ */
typedef enum {
    HOME_IDLE       = 0,
    HOME_SEEK       = 1,    // tiến nhanh đến endstop
    HOME_BACKOFF    = 2,    // lùi ra
    HOME_PROBE      = 3,    // tiến chậm lần 2
    HOME_DONE       = 4,
} HomeState_t;

/* ============================================================
 * Global state (extern, định nghĩa trong motion.c)
 * ============================================================ */
extern volatile SysState_t  g_sys_state;
extern volatile int32_t     g_position[NUM_DOF];    // vị trí hiện tại (steps)
extern Stepper_t             g_stepper[NUM_DOF];

/* ============================================================
 * API
 * ============================================================ */

/* Khởi tạo — gọi 1 lần trong main() sau HAL_Init */
void motion_init(void);

/* Nạp lệnh di chuyển. Trả về false nếu queue đầy */
bool motion_move_steps(int32_t target[NUM_DOF], float feed[NUM_DOF]);

/* Wrapper đơn vị vật lý → steps rồi gọi motion_move_steps */
bool motion_move_units(float target_units[NUM_DOF], float feed_units[NUM_DOF]);

/* Feed hold / resume */
void motion_hold(void);
void motion_resume(void);

/* Dừng khẩn cấp, xả queue */
void motion_abort(void);

/* Dùng riêng trong homing: flush queue nhưng giữ g_sys_state */
void motion_flush_for_homing(void);

/* Dừng 1 axis giữa chừng, axis còn lại vẫn chạy */
void motion_stop_axis(uint8_t axis);

/* Chờ motion dừng hẳn (dùng trong homing, không check SYS_IDLE) */
void motion_wait_done(void);

/* Homing: chạy tất cả 4 axis về endstop */
void motion_home_all(void);
void motion_home_axis(uint8_t axis);

/* Query */
bool     motion_is_idle(void);
bool     motion_is_queue_empty(void);   /* dùng trong homing poll loop */
uint8_t  motion_queue_count(void);
void     motion_get_position(float pos_units[NUM_DOF]);

/* Gọi từ TIM5 ISR (1 kHz) — profile generator */
void motion_planner_tick(void);

/* Gọi từ TIM4 ISR (variable) — stepper pulse */
void motion_stepper_isr(void);

#endif /* MOTION_H */
