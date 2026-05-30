#include "tomato_api.h"

/* ============================================================
 * UART data — cập nhật từ tomato_parse_uart
 * ============================================================ */
static volatile uint16_t s_cx   = 0u;
static volatile uint16_t s_cy   = 0u;
static volatile uint16_t s_size = 0u;
static volatile uint8_t  s_type = 0u;
static volatile uint8_t  s_valid = 0u;   /* 1 = có target */

/* Giới hạn DOF0 và DOF1 */
#define DOF0_MIN  0.0f
#define DOF0_MAX  350.0f
#define DOF1_MIN  -90.0f
#define DOF1_MAX   90.0f

/* ============================================================
 * tomato_init
 * ============================================================ */
void tomato_init(void)
{
    s_cx = s_cy = s_size = s_type = 0u;
    s_valid = 0u;
}

/* ============================================================
 * tomato_parse_uart
 * ============================================================ */
void tomato_parse_uart(uint8_t *buf, uint16_t len)
{
    if (len < 10) return;
    if (buf[0] != 0xFF || buf[1] != 0xFF || buf[9] != 0x7F) return;

    uint16_t cx   = ((uint16_t)buf[2] << 8) | buf[3];
    uint16_t cy   = ((uint16_t)buf[4] << 8) | buf[5];
    uint8_t  type = buf[6];
    uint16_t size = ((uint16_t)buf[7] << 8) | buf[8];

    s_cx   = cx;
    s_cy   = cy;
    s_type = type;
    s_size = size;
    s_valid = (cx != 0 || cy != 0) ? 1u : 0u;
}

/* ============================================================
 * API đọc UART
 * ============================================================ */
uint16_t tomato_get_cx(void)     { return s_cx; }
uint16_t tomato_get_cy(void)     { return s_cy; }
uint16_t tomato_get_size(void)   { return s_size; }
uint8_t  tomato_has_target(void) { return s_valid; }

/* ============================================================
 * API 1 — Di chuyển tương đối DOF0 và DOF1
 * ============================================================ */
/* Debug */
volatile float    g_tom_dbg_pos0   = 0.0f;
volatile float    g_tom_dbg_target = 0.0f;
volatile uint8_t  g_tom_dbg_ret    = 0u;
volatile uint8_t  g_tom_dbg_called = 0u;

uint8_t tomato_move_dof0_rel(float delta_mm, float feed_mm_s)
{
    g_tom_dbg_called++;  /* đếm số lần gọi */

    float pos[NUM_DOF];
    motion_get_position(pos);

    g_tom_dbg_pos0 = pos[0];

    float target = pos[0] + delta_mm;
    g_tom_dbg_target = target;

    /* Check giới hạn */
    if (target < DOF0_MIN || target > DOF0_MAX) {
        g_tom_dbg_ret = 0u;
        return 0u;   /* vượt giới hạn */
    }

    pos[0] = target;
    float feed[NUM_DOF] = {
        feed_mm_s > 0.0f ? feed_mm_s : DEFAULT_FEED_DOF0,
        DEFAULT_FEED_DOF1,
        DEFAULT_FEED_DOF2,
        DEFAULT_FEED_DOF3,
    };
    g_tom_dbg_ret = motion_move_units(pos, feed) ? 1u : 0u;
    return g_tom_dbg_ret;
}

uint8_t tomato_move_dof1_rel(float delta_deg, float feed_deg_s)
{
    float pos[NUM_DOF];
    motion_get_position(pos);

    float target = pos[1] + delta_deg;

    /* Check giới hạn */
    if (target < DOF1_MIN || target > DOF1_MAX) {
        return 0u;
    }

    pos[1] = target;
    float feed[NUM_DOF] = {
        DEFAULT_FEED_DOF0,
        feed_deg_s > 0.0f ? feed_deg_s : DEFAULT_FEED_DOF1,
        DEFAULT_FEED_DOF2,
        DEFAULT_FEED_DOF3,
    };
    motion_move_units(pos, feed);
    return 1u;
}

/* ============================================================
 * API 2 — Di chuyển tương đối theo Y và Z (qua IK)
 * ============================================================ */
uint8_t tomato_move_y_rel(float delta_mm, float feed_deg_s)
{
    float dummy, cur_y, cur_z;
    ik_get_current_xyz(&dummy, &cur_y, &cur_z);

    float target_y = cur_y + delta_mm;

    /* Simple limit check */
    if (target_y < 0.0f)   target_y = 0.0f;
    if (target_y > 250.0f) target_y = 250.0f;

    float f = (feed_deg_s > 0.0f) ? feed_deg_s : 20.0f;

    /* IK move với 5 bước */
    ik_move_line(0.0f, target_y, cur_z, 5, f);
    return 1u;
}

uint8_t tomato_move_z_rel(float delta_mm, float feed_deg_s)
{
    float dummy, cur_y, cur_z;
    ik_get_current_xyz(&dummy, &cur_y, &cur_z);

    float target_z = cur_z + delta_mm;

    if (target_z < 0.0f)   target_z = 0.0f;
    if (target_z > 200.0f) target_z = 200.0f;

    float f = (feed_deg_s > 0.0f) ? feed_deg_s : 20.0f;

    ik_move_line(0.0f, cur_y, target_z, 5, f);
    return 1u;
}

/* ============================================================
 * Jog mode — di chuyển liên tục
 *
 * Cơ chế: khi speed ≠ 0, nạp target rất xa theo hướng đó.
 *         Motion sẽ chạy liên tục, gọi lại để refresh target.
 *         Khi speed = 0 hoặc dừng gọi, motion tự dừng.
 * ============================================================ */

static uint32_t s_jog_dof0_last = 0u;
static uint32_t s_jog_dof1_last = 0u;
static uint32_t s_jog_y_last    = 0u;
static uint32_t s_jog_z_last    = 0u;

#define JOG_TIMEOUT_MS  100u   /* nếu không gọi trong 100ms → coi như dừng */

void tomato_jog_dof0(float speed_mm_s)
{
    s_jog_dof0_last = HAL_GetTick();

    if (speed_mm_s == 0.0f) {
        /* Dừng ngay nếu đang chạy */
        if (!motion_is_idle()) motion_abort();
        return;
    }

    /* Nếu motion đang chạy move cũ → skip, chờ gọi lại */
    if (!motion_is_idle()) return;

    float pos[NUM_DOF];
    motion_get_position(pos);

    /* Target rất xa theo hướng speed */
    float target = (speed_mm_s > 0.0f) ? DOF0_MAX : DOF0_MIN;

    pos[0] = target;
    float feed[NUM_DOF] = {
        (speed_mm_s > 0.0f ? speed_mm_s : -speed_mm_s),
        DEFAULT_FEED_DOF1,
        DEFAULT_FEED_DOF2,
        DEFAULT_FEED_DOF3,
    };
    motion_move_units(pos, feed);
}

void tomato_jog_dof1(float speed_deg_s)
{
    s_jog_dof1_last = HAL_GetTick();

    if (speed_deg_s == 0.0f) {
        if (!motion_is_idle()) motion_abort();
        return;
    }

    if (!motion_is_idle()) return;

    float pos[NUM_DOF];
    motion_get_position(pos);

    float target = (speed_deg_s > 0.0f) ? DOF1_MAX : DOF1_MIN;
    pos[1] = target;
    float feed[NUM_DOF] = {
        DEFAULT_FEED_DOF0,
        (speed_deg_s > 0.0f ? speed_deg_s : -speed_deg_s),
        DEFAULT_FEED_DOF2,
        DEFAULT_FEED_DOF3,
    };
    motion_move_units(pos, feed);
}

void tomato_jog_y(float speed_mm_s)
{
    s_jog_y_last = HAL_GetTick();

    if (speed_mm_s == 0.0f) {
        if (!motion_is_idle()) motion_abort();
        return;
    }

    if (!motion_is_idle()) return;

    float dummy, cur_y, cur_z;
    ik_get_current_xyz(&dummy, &cur_y, &cur_z);

    /* Target xa theo hướng */
    float target_y = (speed_mm_s > 0.0f) ? 250.0f : 0.0f;
    float f = (speed_mm_s > 0.0f ? speed_mm_s : -speed_mm_s);

    ik_move_line(0.0f, target_y, cur_z, 20, f);
}

void tomato_jog_z(float speed_mm_s)
{
    s_jog_z_last = HAL_GetTick();

    if (speed_mm_s == 0.0f) {
        if (!motion_is_idle()) motion_abort();
        return;
    }

    if (!motion_is_idle()) return;

    float dummy, cur_y, cur_z;
    ik_get_current_xyz(&dummy, &cur_y, &cur_z);

    float target_z = (speed_mm_s > 0.0f) ? 200.0f : 0.0f;
    float f = (speed_mm_s > 0.0f ? speed_mm_s : -speed_mm_s);

    ik_move_line(0.0f, cur_y, target_z, 20, f);
}
