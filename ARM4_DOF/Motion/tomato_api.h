#ifndef TOMATO_API_H
#define TOMATO_API_H

#include "motion.h"
#include "ik_move.h"

/* ============================================================
 * UART Protocol — nhận từ PC
 *
 * Frame 10 bytes:
 *   [0xFF][0xFF][cx_hi][cx_lo][cy_hi][cy_lo][type][size_hi][size_lo][0x7F]
 *
 * Không có target:
 *   [0xFF][0xFF][0x00][0x00][0x00][0x00][0x00][0x00][0x00][0x7F]
 * ============================================================ */

/* ============================================================
 * API 1 — Di chuyển tương đối DOF0 và DOF1
 *
 * Tự động check giới hạn, không vượt quá limit.
 * ============================================================ */

/* Di chuyển DOF0 (slide) tương đối
 * delta_mm: dương = sang phải (tăng), âm = sang trái (giảm)
 * feed_mm_s: tốc độ (0 = dùng default)
 * Trả về: 1=OK, 0=vượt giới hạn */
uint8_t tomato_move_dof0_rel(float delta_mm, float feed_mm_s);

/* Di chuyển DOF1 (waist) tương đối
 * delta_deg: dương = quay +, âm = quay -
 * feed_deg_s: tốc độ (0 = dùng default)
 * Trả về: 1=OK, 0=vượt giới hạn */
uint8_t tomato_move_dof1_rel(float delta_deg, float feed_deg_s);

/* ============================================================
 * API 2 — Di chuyển tương đối theo trục Y và Z (qua IK)
 *
 * DOF0 và DOF1 giữ nguyên, chỉ điều khiển DOF2/3 qua IK.
 * ============================================================ */

/* Di chuyển EE theo trục Y (tiến/lùi)
 * delta_mm: dương = tiến, âm = lùi
 * feed_deg_s: tốc độ (0 = dùng default)
 * Trả về: 1=OK, 0=IK lỗi */
uint8_t tomato_move_y_rel(float delta_mm, float feed_deg_s);

/* Di chuyển EE theo trục Z (lên/xuống)
 * delta_mm: dương = lên, âm = xuống
 * feed_deg_s: tốc độ (0 = dùng default)
 * Trả về: 1=OK, 0=IK lỗi */
uint8_t tomato_move_z_rel(float delta_mm, float feed_deg_s);

/* ============================================================
 * API 3 — Đọc thông tin từ UART frame
 * ============================================================ */

/* Trả về tọa độ X tâm cà chua trong ảnh (pixel)
 * 0 = không có target */
uint16_t tomato_get_cx(void);

/* Trả về tọa độ Y tâm cà chua trong ảnh (pixel)
 * 0 = không có target */
uint16_t tomato_get_cy(void);

/* Trả về size bbox (uint16 từ UART)
 * 0 = không có target */
uint16_t tomato_get_size(void);

/* Trả về 1 nếu phát hiện quả cà chua, 0 nếu không */
uint8_t tomato_has_target(void);

/* ============================================================
 * API bổ sung — Jog mode (di chuyển liên tục)
 *
 * Gọi liên tục → chạy liên tục theo hướng và tốc độ cho trước.
 * Dừng gọi → dừng chạy.
 * Tự động dừng khi chạm giới hạn.
 * ============================================================ */

/* Jog DOF0: speed dương = phải, âm = trái, 0 = dừng */
void tomato_jog_dof0(float speed_mm_s);

/* Jog DOF1: speed dương = quay +, âm = quay -, 0 = dừng */
void tomato_jog_dof1(float speed_deg_s);

/* Jog EE theo Y: speed dương = tiến, âm = lùi, 0 = dừng */
void tomato_jog_y(float speed_mm_s);

/* Jog EE theo Z: speed dương = lên, âm = xuống, 0 = dừng */
void tomato_jog_z(float speed_mm_s);

/* ============================================================
 * Utility
 * ============================================================ */

/* Parse UART frame — gọi từ HAL_UARTEx_RxEventCallback */
void tomato_parse_uart(uint8_t *buf, uint16_t len);

/* Khởi tạo — gọi 1 lần trong main */
void tomato_init(void);

/* Debug — xem trong Watch */
extern volatile float    g_tom_dbg_pos0;
extern volatile float    g_tom_dbg_target;
extern volatile uint8_t  g_tom_dbg_ret;
extern volatile uint8_t  g_tom_dbg_called;

#endif
