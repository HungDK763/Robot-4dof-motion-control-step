/*
 * Home_control.h
 * HungDK
 *
 * Homing using GPIO polling method (no EXTI interrupt)
 */

#ifndef HOME_CONTROL_H
#define HOME_CONTROL_H

#include "main.h"
#include "Motion_DK.h"      // thư viện di chuyển. 


/* Homing parameters */
#define HOME_DWELL_US           800u      //  chu kỳ một xung step trong quá trình homing (tốc độ chậm để tránh rung lắc)
#define HOME_MAX_STEP_DELTA     800u    // số xung bù tối đa. 

#define HOME_BACKUP_DOF0 1000u
#define HOME_BACKUP_DOF1 200u
#define HOME_BACKUP_DOF2 200u
#define HOME_BACKUP_DOF3 200u

typedef enum {
    HOME_STATE_IDLE    = 0,
    HOME_STATE_MOVING  = 1,
    HOME_STATE_DONE    = 2,
    HOME_STATE_ERROR   = 3
} HomeState_t;


uint8_t Home_All(void);
void Home_DelayUS(uint32_t us);

#endif /* HOME_CONTROL_H */
