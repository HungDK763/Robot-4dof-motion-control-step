#include "visual_servo.h"
#include <string.h>

/* ============================================================
 * Config — chỉnh qua Watch window
 * ============================================================ */
volatile uint8_t  g_vs_enable       = 0u;
volatile float    g_vs_dof1_angle   = 90.0f;
volatile float    g_vs_kp_x         = 0.1f;
volatile float    g_vs_kp_z         = 0.05f;
volatile float    g_vs_kp_y         = 0.08f;
volatile int      g_vs_threshold    = 10;
volatile int      g_vs_target_size  = 150;
volatile float    g_vs_feed_dof0    = 30.0f;
volatile float    g_vs_feed_yz      = 15.0f;
volatile int      g_vs_img_width    = 640;
volatile int      g_vs_img_height   = 480;

/* ============================================================
 * State
 * ============================================================ */
typedef enum {
    VS_IDLE = 0,
    VS_INIT,
    VS_SCAN,
    VS_ALIGN_X,
    VS_ALIGN_Z,
    VS_APPROACH_Y,
    VS_GRIP,
    VS_DONE,
} VSState_t;

volatile uint8_t  g_vs_state      = VS_IDLE;
volatile uint16_t g_vs_last_cx    = 0u;
volatile uint16_t g_vs_last_cy    = 0u;
volatile uint16_t g_vs_last_size  = 0u;
volatile uint8_t  g_vs_last_type  = 0u;

static VSState_t  s_state         = VS_IDLE;
static uint32_t   s_tick          = 0u;
static uint8_t    s_frame_valid   = 0u;   /* 1 = có target */

/* ============================================================
 * visual_servo_init
 * ============================================================ */
void visual_servo_init(void)
{
    s_state = VS_IDLE;
    s_frame_valid = 0u;
}

/* ============================================================
 * visual_servo_parse_uart — gọi từ UART callback
 * ============================================================ */
void visual_servo_parse_uart(uint8_t *buf, uint16_t len)
{
    if (len < 10) return;
    if (buf[0] != 0xFF || buf[1] != 0xFF || buf[9] != 0x7F) return;

    uint16_t cx   = ((uint16_t)buf[2] << 8) | buf[3];
    uint16_t cy   = ((uint16_t)buf[4] << 8) | buf[5];
    uint8_t  type = buf[6];
    uint16_t size = ((uint16_t)buf[7] << 8) | buf[8];

    g_vs_last_cx   = cx;
    g_vs_last_cy   = cy;
    g_vs_last_type = type;
    g_vs_last_size = size;

    s_frame_valid = (cx != 0 || cy != 0) ? 1u : 0u;
}

/* ============================================================
 * visual_servo_process — gọi mỗi vòng main loop
 * ============================================================ */
void visual_servo_process(void)
{
    g_vs_state = (uint8_t)s_state;

    switch (s_state) {

        /* ── IDLE: chờ enable ────────────────────────────── */
        case VS_IDLE:
            if (!g_vs_enable) return;
            g_vs_enable = 0u;   /* tự reset, tránh trigger lặp */
            s_state = VS_INIT;
            break;

        /* ── INIT: quay DOF1 về góc scan, DOF0 về 0 ───────── */
        case VS_INIT:
        {
            float pos[NUM_DOF];
            motion_get_position(pos);
            pos[0] = 0.0f;                  /* DOF0 về đầu rail  */
            pos[1] = g_vs_dof1_angle;       /* DOF1 về góc scan  */
            float feed[NUM_DOF] = {
                g_vs_feed_dof0, g_vs_feed_yz,
                DEFAULT_FEED_DOF2, DEFAULT_FEED_DOF3
            };
            motion_move_units(pos, feed);
            s_state = VS_SCAN;
            s_tick  = HAL_GetTick();
        }
            break;

        /* ── SCAN: tịnh tiến DOF0, chờ frame có target ───── */
        case VS_SCAN:
        {
            if (!motion_is_idle()) return;

            /* Nếu đã có target → chuyển sang align */
            if (s_frame_valid) {
                s_state = VS_ALIGN_X;
                break;
            }

            /* Chưa có target → tiếp tục scan: DOF0 += 10mm */
            float pos[NUM_DOF];
            motion_get_position(pos);
            pos[0] += 10.0f;

            /* Nếu vượt quá 350mm → quay lại đầu */
            if (pos[0] > 350.0f) {
                pos[0] = 0.0f;
            }

            float feed[NUM_DOF] = {
                g_vs_feed_dof0, DEFAULT_FEED_DOF1,
                DEFAULT_FEED_DOF2, DEFAULT_FEED_DOF3
            };
            motion_move_units(pos, feed);
            HAL_Delay(200);   /* chờ 200ms cho frame mới */
        }
            break;

        /* ── ALIGN_X: căn giữa theo X (DOF0) ──────────────── */
        case VS_ALIGN_X:
        {
            if (!motion_is_idle()) return;
            if (!s_frame_valid) {
                /* Mất target → quay lại scan */
                s_state = VS_SCAN;
                break;
            }

            int center_x  = g_vs_img_width / 2;
            int offset_x  = (int)g_vs_last_cx - center_x;

            if (abs(offset_x) <= g_vs_threshold) {
                /* Đã căn giữa X → sang Z */
                s_state = VS_ALIGN_Z;
                break;
            }

            /* Điều chỉnh DOF0 */
            float pos[NUM_DOF];
            motion_get_position(pos);
            pos[0] += g_vs_kp_x * (float)offset_x;

            /* Clamp vào giới hạn rail */
            if (pos[0] < 0.0f)   pos[0] = 0.0f;
            if (pos[0] > 350.0f) pos[0] = 350.0f;

            float feed[NUM_DOF] = {
                g_vs_feed_dof0, DEFAULT_FEED_DOF1,
                DEFAULT_FEED_DOF2, DEFAULT_FEED_DOF3
            };
            motion_move_units(pos, feed);
            HAL_Delay(150);
        }
            break;

        /* ── ALIGN_Z: căn giữa theo Z (EE-z qua IK) ───────── */
        case VS_ALIGN_Z:
        {
            if (!motion_is_idle()) return;
            if (!s_frame_valid) {
                s_state = VS_SCAN;
                break;
            }

            int center_y  = g_vs_img_height / 2;
            int offset_y  = (int)g_vs_last_cy - center_y;

            if (abs(offset_y) <= g_vs_threshold) {
                /* Đã căn giữa Z → sang approach */
                s_state = VS_APPROACH_Y;
                break;
            }

            /* Điều chỉnh EE-z: offset_y dương = target ở dưới → z giảm */
            float dummy_x, cur_y, cur_z;
            ik_get_current_xyz(&dummy_x, &cur_y, &cur_z);

            float target_z = cur_z - g_vs_kp_z * (float)offset_y;

            /* Clamp z vào workspace hợp lệ */
            if (target_z < 0.0f)   target_z = 0.0f;
            if (target_z > 200.0f) target_z = 200.0f;

            ik_move_line(0.0f, cur_y, target_z, 10, g_vs_feed_yz);
            HAL_Delay(150);
        }
            break;

        /* ── APPROACH_Y: tiến gần theo Y ──────────────────── */
        case VS_APPROACH_Y:
        {
            if (!motion_is_idle()) return;
            if (!s_frame_valid) {
                s_state = VS_SCAN;
                break;
            }

            /* Kiểm tra size đủ lớn chưa */
            if (g_vs_last_size >= (uint16_t)g_vs_target_size) {
                /* Đủ gần → gắp */
                s_state = VS_GRIP;
                break;
            }

            /* Tiến thêm */
            float dummy_x, cur_y, cur_z;
            ik_get_current_xyz(&dummy_x, &cur_y, &cur_z);

            float step = 5.0f;   /* mm — bước tiến mỗi lần */
            float target_y = cur_y + step;

            /* Clamp y */
            if (target_y > 250.0f) target_y = 250.0f;

            ik_move_line(0.0f, target_y, cur_z, 5, g_vs_feed_yz);
            HAL_Delay(150);
        }
            break;

        /* ── GRIP: gắp ────────────────────────────────────── */
        case VS_GRIP:
        {
            if (!motion_is_idle()) return;

            /* Gắp gripper */
            extern TIM_HandleTypeDef htim2;
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 1920u);
            HAL_Delay(500);

            s_state = VS_DONE;
        }
            break;

        /* ── DONE ─────────────────────────────────────────── */
        case VS_DONE:
            /* Giữ trạng thái, chờ reset thủ công */
            break;

        default:
            s_state = VS_IDLE;
            break;
    }
}

/* ============================================================
 * visual_servo_abort
 * ============================================================ */
void visual_servo_abort(void)
{
    s_state = VS_IDLE;
    motion_abort();
}
