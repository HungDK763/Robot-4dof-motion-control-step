#ifndef IK_MOVE_H
#define IK_MOVE_H

#include "motion.h"

/* ============================================================
 * Di chuyển EE theo đường thẳng trong không gian Cartesian
 *
 * Ràng buộc khớp (khớp với Python script):
 *   DOF2 (a1): [0°, 140°]   — 140° = home
 *   DOF3 (a2): [-90°, 20°]  —  20° = home
 *   Góc khuỷu (a1-a2): [30°, 150°]
 *
 * Tọa độ World frame (gốc tại tâm xoay DOF1):
 *   X: ngang, Y: dọc theo arm khi DOF1=0, Z: lên
 * ============================================================ */

/* Di chuyển thẳng từ vị trí hiện tại đến (x,y,z), n bước */
void ik_move_line(float x_end, float y_end, float z_end,
                  int   n_steps,
                  float feed_deg_s);

/* Di chuyển thẳng, tự tính n_steps từ step_mm */
void ik_move_line_auto(float x_end, float y_end, float z_end,
                       float step_mm,
                       float feed_deg_s);

/* FK: vị trí khớp hiện tại → tọa độ EE */
void ik_get_current_xyz(float *x, float *y, float *z);

/* Debug — xem trong Watch window */
extern volatile float g_ik_dbg_a1;
extern volatile float g_ik_dbg_a2;
extern volatile float g_ik_dbg_u2;
extern volatile float g_ik_dbg_u3;
extern volatile int   g_ik_dbg_skip;
extern volatile int   g_ik_dbg_reason;
/* reason: 0=OK 1=out_of_reach 2=a1_limit 3=a2_limit 4=elbow_min 5=elbow_max */

#endif
