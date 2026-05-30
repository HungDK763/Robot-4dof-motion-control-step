#ifndef VISUAL_SERVO_H
#define VISUAL_SERVO_H

#include "motion.h"
#include "ik_move.h"

/* ============================================================
 * Visual Servoing — điều khiển robot theo feedback camera
 *
 * UART Protocol (PC -> MCU):
 *   Frame có target (10 bytes):
 *     [0xFF][0xFF][cx_hi][cx_lo][cy_hi][cy_lo][type][size_hi][size_lo][0x7F]
 *   Frame không có target:
 *     [0xFF][0xFF][0x00][0x00][0x00][0x00][0x00][0x00][0x00][0x7F]
 *
 * Thuật toán:
 *   1. INIT    : quay DOF1 về góc scan, DOF0 về 0
 *   2. SCAN    : tịnh tiến DOF0 từ 0→350, chờ target xuất hiện
 *   3. ALIGN_X : căn giữa theo X (điều khiển DOF0)
 *   4. ALIGN_Z : căn giữa theo Z (điều khiển EE-z qua IK)
 *   5. APPROACH: tiến gần theo Y cho đến size đủ lớn
 *   6. GRIP    : gắp
 * ============================================================ */

/* ============================================================
 * Global config — chỉnh trong Watch window
 * ============================================================ */
extern volatile uint8_t  g_vs_enable;       /* set 1 → bắt đầu tìm cà chua   */
extern volatile float    g_vs_dof1_angle;   /* góc DOF1 cố định khi scan (°) */
extern volatile float    g_vs_kp_x;         /* hệ số P — DOF0 (mm/pixel)     */
extern volatile float    g_vs_kp_z;         /* hệ số P — EE-z (mm/pixel)     */
extern volatile float    g_vs_kp_y;         /* hệ số P — EE-y (mm/pixel)     */
extern volatile int      g_vs_threshold;    /* pixel — đã căn giữa           */
extern volatile int      g_vs_target_size;  /* size UART đủ gần              */
extern volatile float    g_vs_feed_dof0;    /* mm/s — tốc độ DOF0            */
extern volatile float    g_vs_feed_yz;      /* deg/s — tốc độ IK DOF2/3      */
extern volatile int      g_vs_img_width;    /* chiều rộng ảnh (pixel)        */
extern volatile int      g_vs_img_height;   /* chiều cao ảnh (pixel)         */

/* Trạng thái (read-only) */
extern volatile uint8_t  g_vs_state;        /* 0=IDLE 1=INIT 2=SCAN ...      */
extern volatile uint16_t g_vs_last_cx;      /* tọa độ tâm frame cuối nhận    */
extern volatile uint16_t g_vs_last_cy;
extern volatile uint16_t g_vs_last_size;
extern volatile uint8_t  g_vs_last_type;

/* ============================================================
 * API
 * ============================================================ */

/* Khởi tạo — gọi 1 lần trong main sau motion_init */
void visual_servo_init(void);

/* Process — gọi mỗi vòng main loop */
void visual_servo_process(void);

/* Parse UART frame 10 bytes — gọi từ HAL_UARTEx_RxEventCallback */
void visual_servo_parse_uart(uint8_t *buf, uint16_t len);

/* Dừng khẩn cấp */
void visual_servo_abort(void);

#endif
