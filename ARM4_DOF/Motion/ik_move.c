#include "ik_move.h"
#include <math.h>

#define PI  3.14159265f

/* ============================================================
 * Thông số — khớp với Python script
 * ============================================================ */
#define SHANK_LEN       120.0f   /* mm */

#define A1_MIN            0.0f   /* DOF2 min tuyệt đối (°) */
#define A1_MAX          140.0f   /* DOF2 max = home        */
#define A2_MIN          -90.0f   /* DOF3 min               */
#define A2_MAX           20.0f   /* DOF3 max = home        */
#define ELBOW_MIN        30.0f   /* góc tối thiểu L1-L2    */
#define ELBOW_MAX       150.0f   /* = 180 - ELBOW_MIN      */

/* Home offset — góc tuyệt đối tại endstop */
#define DOF2_HOME_DEG   140.0f   /* a1 tại home */
#define DOF3_HOME_DEG    20.0f   /* a2 tại home */

/* ============================================================
 * Debug — xem trong Watch window
 * ============================================================ */
volatile float g_ik_dbg_a1   = 0.0f;
volatile float g_ik_dbg_a2   = 0.0f;
volatile float g_ik_dbg_u2   = 0.0f;
volatile float g_ik_dbg_u3   = 0.0f;
volatile int   g_ik_dbg_skip = 0;
volatile int   g_ik_dbg_reason = 0;
/* reason: 1=out_of_reach  2=a1_limit  3=a2_limit  4=elbow_min  5=elbow_max  6=neg_unit */

/* ============================================================
 * _ik_solve — IK với đầy đủ ràng buộc
 * Trả về 0=OK, âm=lỗi (lý do lưu vào g_ik_dbg_reason)
 * ============================================================ */
static int _ik_solve(float x, float y, float z,
                     float *a1_deg, float *a2_deg)
{
    (void)x;   /* không dùng x — DOF1 do người dùng điều khiển thủ công */

    float l   = fabsf(y);
    float h   = sqrtf(l*l + z*z);

    if (h < 0.001f) { g_ik_dbg_reason = 1; return -1; }

    float ratio = (h * 0.5f) / SHANK_LEN;
    if (ratio > 1.0f || ratio < -1.0f) {
        g_ik_dbg_reason = 1; return -1;
    }

    float phi   = atan2f(z, l) * (180.0f / PI);
    float theta = acosf(ratio) * (180.0f / PI);

    float a1 = phi + theta;
    float a2 = phi - theta;

    if (a1 < A1_MIN || a1 > A1_MAX) { g_ik_dbg_reason = 2; return -1; }
    if (a2 < A2_MIN || a2 > A2_MAX) { g_ik_dbg_reason = 3; return -1; }

    float elbow = a1 - a2;
    if (elbow < ELBOW_MIN) { g_ik_dbg_reason = 4; return -1; }
    if (elbow > ELBOW_MAX) { g_ik_dbg_reason = 5; return -1; }

    *a1_deg = a1;
    *a2_deg = a2;
    g_ik_dbg_reason = 0;
    return 0;
}

/* ============================================================
 * _ik_to_units — góc tuyệt đối → đơn vị motion (tương đối từ home)
 * ============================================================ */
static void _ik_to_units(float a1_deg, float a2_deg, float units[4])
{
    float pos[NUM_DOF];
    motion_get_position(pos);

    units[0] = pos[0];   /* DOF0 giữ nguyên */
    units[1] = pos[1];   /* DOF1 giữ nguyên */
    units[2] = DOF2_HOME_DEG - a1_deg;   /* dương = ra xa endstop */
    units[3] = DOF3_HOME_DEG - a2_deg;
}

/* ============================================================
 * ik_get_current_xyz — FK: vị trí khớp hiện tại → tọa độ EE
 * ============================================================ */
void ik_get_current_xyz(float *x, float *y, float *z)
{
    float pos[4];
    motion_get_position(pos);

    float a1_deg = DOF2_HOME_DEG - pos[2];
    float a2_deg = DOF3_HOME_DEG - pos[3];

    float phi_rad   = (a1_deg + a2_deg) * 0.5f * (PI / 180.0f);
    float theta_rad = (a1_deg - a2_deg) * 0.5f * (PI / 180.0f);

    float h = 2.0f * SHANK_LEN * cosf(theta_rad);
    float l = h * cosf(phi_rad);

    *x = 0.0f;   /* DOF1 do người dùng điều khiển */
    *y = l;
    *z = h * sinf(phi_rad);
}

/* ============================================================
 * ik_move_line — đường thẳng từ vị trí hiện tại đến đích
 * ============================================================ */
void ik_move_line(float x_end, float y_end, float z_end,
                  int   n_steps,
                  float feed_deg_s)
{
    if (n_steps < 1) n_steps = 1;

    float x0, y0, z0;
    ik_get_current_xyz(&x0, &y0, &z0);

    float feed[4] = { 0.0f, feed_deg_s, feed_deg_s, feed_deg_s };
    g_ik_dbg_skip = 0;

    for (int i = 1; i <= n_steps; i++) {
        float t  = (float)i / (float)n_steps;
        float xi = x0 + t * (x_end - x0);
        float yi = y0 + t * (y_end - y0);
        float zi = z0 + t * (z_end - z0);

        float a1, a2;
        if (_ik_solve(xi, yi, zi, &a1, &a2) != 0) {
            g_ik_dbg_skip++;
            continue;
        }

        g_ik_dbg_a1 = a1;
        g_ik_dbg_a2 = a2;
        g_ik_dbg_u2 = DOF2_HOME_DEG - a1;
        g_ik_dbg_u3 = DOF3_HOME_DEG - a2;

        float units[4];
        _ik_to_units(a1, a2, units);
        motion_move_units(units, feed);

        while (motion_queue_count() >= MOVE_QUEUE_SIZE - 2) {
            HAL_Delay(1);
        }
    }
}

/* ============================================================
 * ik_move_line_auto — tự tính n_steps từ step_mm
 * ============================================================ */
void ik_move_line_auto(float x_end, float y_end, float z_end,
                       float step_mm,
                       float feed_deg_s)
{
    float x0, y0, z0;
    ik_get_current_xyz(&x0, &y0, &z0);

    float dx   = x_end - x0;
    float dy   = y_end - y0;
    float dz   = z_end - z0;
    float dist = sqrtf(dx*dx + dy*dy + dz*dz);

    if (step_mm <= 0.0f) step_mm = 1.0f;
    int n = (int)(dist / step_mm);
    if (n < 1) n = 1;

    ik_move_line(x_end, y_end, z_end, n, feed_deg_s);
}
