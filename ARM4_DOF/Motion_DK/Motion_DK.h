/*
 * Motion_DK.h
 * HungDK
 *
 * Stepper motor control with trapezoidal motion profile
 */

#ifndef MOTION_DK_H
#define MOTION_DK_H

#include "main.h"
#include "tim.h"

/* Define cho điều khiển timer */
#define TIM4_FREQ  40000u   // Hz (TIM4 ISR frequency)
#define TIM5_FREQ  1000u    // 1 Khz profile. 
/* LIMIT_x = 1 khi cham, 0 khi chua cham, dao logic tang GPIO*/
#define LIMIT_1 (!HAL_GPIO_ReadPin(EndStop1_GPIO_Port, EndStop1_Pin))
#define LIMIT_2 (!HAL_GPIO_ReadPin(EndStop2_GPIO_Port, EndStop2_Pin))
#define LIMIT_3 (!HAL_GPIO_ReadPin(EndStop3_GPIO_Port, EndStop3_Pin))
#define LIMIT_4 (!HAL_GPIO_ReadPin(EndStop4_GPIO_Port, EndStop4_Pin))

/* Các tham số của một bậc tự do đủ các layer */
typedef struct {
    /* Hardware pins */
    GPIO_TypeDef *step_port;
    uint16_t      step_pin;
    GPIO_TypeDef *dir_port;
    uint16_t      dir_pin;
    GPIO_TypeDef *en_port;
    uint16_t      en_pin;

    /* Pulse engine (TIM4 ISR) */
    uint16_t prescaler;     // độ chia dựa vào profile. 

    /* Position tracking */
    uint32_t pos_current;  // vị trí hiện tại.  -> gặp home == 0.
                           // khi đã giảm về O mà vẫn chưa chạm công tắc hành trình -> reset. 

    /* Limits */
    uint32_t pos_max;     // giá trị lớn nhất của dof đó và được đặt trước. 
    uint8_t  is_homed;    // đang tại vị trí home. 
    uint8_t  at_limit;

    /* Motion state */
    int32_t  steps_rem;    // steps remaining -> số step còn lại trong chu trình hiện tại. 
    uint32_t steps_to_run; // Số bước cần chạy trong profile hiện tại. 
    uint8_t  profile_done; // hoàn thành một quy trình -> reset về 0 khi bắt đầu một chu trình mới. 
    uint8_t  dir_current ; // chiều quay hiện tại.

    /* Velocity profile (trapezoidal) */
    uint32_t v_old;        //  giá trị vận tốc trước đó. 
    uint32_t v_cur;        //  tốc độ hiện tại
    uint32_t v_min;        //  Tốc độ khởi động
    uint32_t v_max;        //  Tốc độ tối đa

    uint32_t accel;        //  Gia tốc(Tham số đặt trước)

} Axis_t;   

extern Axis_t axis[4];

/* Stepper control macro */
#define STEPPER_ENABLE(m)       HAL_GPIO_WritePin((m)->en_port,   (m)->en_pin,   GPIO_PIN_RESET)
#define STEPPER_DISABLE(m)      HAL_GPIO_WritePin((m)->en_port,   (m)->en_pin,   GPIO_PIN_SET)
#define STEPPER_DIR(m, state)   HAL_GPIO_WritePin((m)->dir_port,  (m)->dir_pin,  (state))
#define STEPPER_STEP_HIGH(m)    HAL_GPIO_WritePin((m)->step_port, (m)->step_pin, GPIO_PIN_SET)
#define STEPPER_STEP_LOW(m)     HAL_GPIO_WritePin((m)->step_port, (m)->step_pin, GPIO_PIN_RESET)

/* Chuyển đổi đơn vị -> steps */
uint32_t DOF0_mm_to_steps(float mm);
uint32_t DOF1_deg_to_steps(float deg);
uint32_t DOF2_deg_to_steps(float deg);
uint32_t DOF3_deg_to_steps(float deg);

/* Api user */
void stop_all_EMG(); 

/* Tính toán soft timer cho từng động cơ hàm này được gọi trong tim 4 */
void Softimer_calc(); 

/* Di chuyển 1 động cơ đến vị trí target (steps) với tốc độ cho trước */
void Axis_MoveTo(uint8_t dof, uint32_t target_steps, uint32_t speed);

/* Di chuyển 4 động cơ cùng lúc, đến đích cùng thời điểm.
 * Chỉ truyền v_max của axis chủ đạo (nhiều steps nhất).
 * Các axis khác tự tính tốc độ theo tỉ lệ. */
void Motion_MoveTo4(uint32_t pos0, uint32_t pos1,
                    uint32_t pos2, uint32_t pos3,
                    uint32_t v_max);

/* Kiểm tra tất cả axis đã dừng chưa */
uint8_t Motion_IsDone(void);

/* Cập nhật pos_current sau khi move xong (gọi 1 lần/move) */
void Motion_UpdatePos(void);

/* TIM4/TIM5 callback -- đặt trong HAL_TIM_PeriodElapsedCallback */
void Motion_TIM_Callback(TIM_HandleTypeDef *htim);

/* Enable/Disable toàn bộ driver */
void Motion_EnableAll(void);
void Motion_DisableAll(void);

#endif /* MOTION_DK_H */
