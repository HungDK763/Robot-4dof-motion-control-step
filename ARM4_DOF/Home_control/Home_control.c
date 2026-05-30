/*
 * Home_control.c
 * HungDK
 */

#include "Home_control.h"


/* Hàm delay theo micro giây */
void Home_DelayUS(uint32_t us) {    // hàm tr
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000000) * us;
    while ((DWT->CYCCNT - start) < cycles);
}

/* Hàm thực hiện một bước di chuyển cho trục homing -> một chu kỳ của một xung */
static void home_axis_step(uint8_t dof, uint32_t cycle ) 
{
    Axis_t *a = &axis[dof];
    HAL_GPIO_WritePin(a->step_port, a->step_pin, GPIO_PIN_SET);
    Home_DelayUS(cycle / 2);    
    HAL_GPIO_WritePin(a->step_port, a->step_pin, GPIO_PIN_RESET);
    Home_DelayUS(cycle / 2);
}

/* Tra ve 1 khi cham endstop, 0 khi chua cham */
static uint8_t home_axis_gpio(uint8_t dof) 
{
    switch (dof) {
        case 0: return LIMIT_1;
        case 1: return LIMIT_2;
        case 2: return LIMIT_3;
        case 3: return LIMIT_4;
        default: return 0;
    }
}

/* */
static uint16_t home_backup_steps(uint8_t dof) 
{
    uint16_t steps[] = {HOME_BACKUP_DOF0, HOME_BACKUP_DOF1, HOME_BACKUP_DOF2, HOME_BACKUP_DOF3};
    return (dof < 4) ? steps[dof] : 0;
}

/* về home đơn lẻ */
static void home_single_axis(uint8_t dof) 
{
    Axis_t *a = &axis[dof];

    /* Enable stepper */
    STEPPER_ENABLE(a);
    STEPPER_DIR(a, 1); // set DIR == 1 -> ve home
    Home_DelayUS(50);  // chờ xác thực Dir

    /* Chạy cho tới khi chạm nút*/
    uint32_t steps_count = 0; 
    /* về theo số step cố định */
    while (!home_axis_gpio(dof) && steps_count < (HOME_MAX_STEP_DELTA + a -> pos_max)) {    // so sánh giá trị.
        home_axis_step(dof, HOME_DWELL_US);
        steps_count++;
    }

    /* lùi lại */ 
    uint16_t backup = home_backup_steps(dof);
    STEPPER_DIR(a, 0); // set DIR == 0 -> lui lai
    Home_DelayUS(50);  // chơ ổn định

    for (uint16_t i = 0; i < backup; i++) {
        home_axis_step(dof, HOME_DWELL_US);
    }

    /* Set home position = 0 */
    a->pos_current = backup;
    a->is_homed = 0;
    a->at_limit = 0;
}

uint8_t Home_All(void) 
{
    
    for (int i = 3; i >= 0; i--) {
        home_single_axis(i);
    }
    return 1; 
}


