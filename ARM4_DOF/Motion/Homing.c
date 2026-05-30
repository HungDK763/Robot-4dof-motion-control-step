#include "motion.h"

/*
 * Homing sequence mỗi axis:
 *   1. SEEK:    tiến nhanh đến khi chạm endstop → flush ngay
 *   2. BACKOFF: lùi ra HOME_BACKOFF_MM, chờ xong
 *   3. PROBE:   tiến chậm đến khi chạm endstop lần 2 → flush ngay
 *   4. DONE:    set g_position[axis] = 0
 */

static inline bool read_endstop(uint8_t axis)
{
    switch (axis) {
        case 0: return LIMIT_DOF0;
        case 1: return LIMIT_DOF1;
        case 2: return LIMIT_DOF2;
        case 3: return LIMIT_DOF3;
        default: return false;
    }
}

/* Homing direction: 1 = đi âm để tìm endstop */
static const uint8_t k_home_dir_neg[NUM_DOF] = { 1, 1, 1, 1 };

static const float k_home_feed_fast[NUM_DOF] = {
    DEFAULT_FEED_DOF0 * HOME_FEED_FAST,
    DEFAULT_FEED_DOF1 * HOME_FEED_FAST,
    DEFAULT_FEED_DOF2 * HOME_FEED_FAST,
    DEFAULT_FEED_DOF3 * HOME_FEED_FAST,
};
static const float k_home_feed_slow[NUM_DOF] = {
    DEFAULT_FEED_DOF0 * HOME_FEED_SLOW,
    DEFAULT_FEED_DOF1 * HOME_FEED_SLOW,
    DEFAULT_FEED_DOF2 * HOME_FEED_SLOW,
    DEFAULT_FEED_DOF3 * HOME_FEED_SLOW,
};

static const float k_spu_h[NUM_DOF] = { SPU_DOF0, SPU_DOF1, SPU_DOF2, SPU_DOF3 };

/* ============================================================
 * Helper: nạp move chỉ trên 1 axis, các axis còn lại giữ nguyên
 * ============================================================ */
static void homing_move(uint8_t axis, int32_t target_steps, float feed)
{
    int32_t t[NUM_DOF];
    float   f[NUM_DOF];
    for (uint8_t i = 0; i < NUM_DOF; i++) {
        t[i] = (int32_t)g_position[i];
        f[i] = feed;
    }
    t[axis] = target_steps;
    motion_move_steps(t, f);
}

/* ============================================================
 * Helper: poll endstop trong khi motion đang chạy.
 * Trả về true nếu chạm endstop, false nếu timeout hoặc move hết.
 * ============================================================ */
static bool homing_poll_endstop(uint8_t axis, uint32_t timeout_ms)
{
    uint32_t deadline = HAL_GetTick() + timeout_ms;

    while (HAL_GetTick() < deadline) {
        if (read_endstop(axis)) {
            motion_flush_for_homing();  /* dừng ngay, giữ SYS_HOMING */
            return true;
        }
        /* Move tự hết trước khi chạm endstop */
        if (motion_is_queue_empty()) break;
        HAL_Delay(1);
    }

    motion_flush_for_homing();
    return false;
}

/* ============================================================
 * motion_home_axis
 * ============================================================ */
void motion_home_axis(uint8_t axis)
{
    if (axis >= NUM_DOF) return;

    g_sys_state = SYS_HOMING;

    /* ── Pre-check: nếu đang đè endstop ngay từ đầu → lùi ra trước ── */
    if (read_endstop(axis)) {
        int32_t pre_steps = (int32_t)(10.0f * k_spu_h[axis]);
        int32_t t = k_home_dir_neg[axis]
                    ? (int32_t)g_position[axis] + pre_steps
                    : (int32_t)g_position[axis] - pre_steps;
        homing_move(axis, t, k_home_feed_fast[axis]);
        motion_wait_done();
    }

    /* ── Phase 1: SEEK ─── tiến nhanh đến endstop ── */
    {
        int32_t seek_steps = (int32_t)(5000.0f * k_spu_h[axis]);
        int32_t t = k_home_dir_neg[axis]
                    ? (int32_t)g_position[axis] - seek_steps
                    : (int32_t)g_position[axis] + seek_steps;

        homing_move(axis, t, k_home_feed_fast[axis]);
        bool found = homing_poll_endstop(axis, 30000u);

        if (!found) {
            g_sys_state = SYS_ALARM;
            return;
        }
    }

    /* ── Phase 2: BACKOFF ─── lùi ra HOME_BACKOFF_MM ── */
    {
        int32_t backoff_steps = (int32_t)(HOME_BACKOFF_MM * k_spu_h[axis]);
        int32_t t = k_home_dir_neg[axis]
                    ? (int32_t)g_position[axis] + backoff_steps
                    : (int32_t)g_position[axis] - backoff_steps;

        homing_move(axis, t, k_home_feed_fast[axis]);
        motion_wait_done();     /* chờ hết hẳn, không poll endstop */
    }

    /* ── Phase 3: PROBE ─── tiến chậm đến endstop lần 2 ── */
    {
        int32_t probe_steps = (int32_t)((HOME_BACKOFF_MM * 2.0f) * k_spu_h[axis]);
        int32_t t = k_home_dir_neg[axis]
                    ? (int32_t)g_position[axis] - probe_steps
                    : (int32_t)g_position[axis] + probe_steps;

        homing_move(axis, t, k_home_feed_slow[axis]);
        homing_poll_endstop(axis, 10000u);
        /* Nếu không chạm lần 2 → vẫn chấp nhận vị trí hiện tại làm zero */
    }

    /* ── Phase 4: DONE ── */
    g_position[axis] = 0;
    g_sys_state = SYS_IDLE;
}

void motion_home_all(void)
{
    /* DOF 0 trước */
    motion_home_axis(0);
    if (g_sys_state == SYS_ALARM) return;

    /* DOF 1 */
    motion_home_axis(1);
    if (g_sys_state == SYS_ALARM) return;

    /* DOF 2 + DOF 3 cùng lúc — chạy song song bằng cách
     * nạp move cho cả 2 axis trong 1 lệnh duy nhất */
    g_sys_state = SYS_HOMING;

    /* Pre-check: nếu đang đè endstop thì lùi ra trước */
    {
        int32_t t[NUM_DOF];
        float   f[NUM_DOF];
        bool need_backoff = false;

        for (uint8_t i = 0; i < NUM_DOF; i++) {
            t[i] = (int32_t)g_position[i];
            f[i] = k_home_feed_fast[i];
        }
        if (read_endstop(2)) {
            int32_t s = (int32_t)(10.0f * k_spu_h[2]);
            t[2] = k_home_dir_neg[2] ? t[2] + s : t[2] - s;
            need_backoff = true;
        }
        if (read_endstop(3)) {
            int32_t s = (int32_t)(10.0f * k_spu_h[3]);
            t[3] = k_home_dir_neg[3] ? t[3] + s : t[3] - s;
            need_backoff = true;
        }
        if (need_backoff) {
            motion_move_steps(t, f);
            motion_wait_done();
        }
    }

    /* SEEK: tiến cả 2 axis cùng lúc */
    {
        int32_t t[NUM_DOF];
        float   f[NUM_DOF];
        for (uint8_t i = 0; i < NUM_DOF; i++) {
            t[i] = (int32_t)g_position[i];
            f[i] = k_home_feed_fast[i];
        }
        t[2] = k_home_dir_neg[2] ? t[2] - (int32_t)(5000.0f * k_spu_h[2])
                                  : t[2] + (int32_t)(5000.0f * k_spu_h[2]);
        t[3] = k_home_dir_neg[3] ? t[3] - (int32_t)(5000.0f * k_spu_h[3])
                                  : t[3] + (int32_t)(5000.0f * k_spu_h[3]);

        motion_move_steps(t, f);

        bool stopped2 = false, stopped3 = false;
        uint32_t deadline = HAL_GetTick() + 30000u;

        while (HAL_GetTick() < deadline) {
            if (!stopped2 && read_endstop(2)) {
                motion_stop_axis(2);
                stopped2 = true;
            }
            if (!stopped3 && read_endstop(3)) {
                motion_stop_axis(3);
                stopped3 = true;
            }
            if (stopped2 && stopped3) {
                motion_flush_for_homing();
                break;
            }
            if (motion_is_queue_empty()) break;
            HAL_Delay(1);
        }

        if (!stopped2 || !stopped3) {
            g_sys_state = SYS_ALARM;
            return;
        }
    }

    /* BACKOFF cả 2 */
    {
        int32_t t[NUM_DOF];
        float   f[NUM_DOF];
        for (uint8_t i = 0; i < NUM_DOF; i++) {
            t[i] = (int32_t)g_position[i];
            f[i] = k_home_feed_fast[i];
        }
        t[2] = k_home_dir_neg[2] ? t[2] + (int32_t)(HOME_BACKOFF_MM * k_spu_h[2])
                                  : t[2] - (int32_t)(HOME_BACKOFF_MM * k_spu_h[2]);
        t[3] = k_home_dir_neg[3] ? t[3] + (int32_t)(HOME_BACKOFF_MM * k_spu_h[3])
                                  : t[3] - (int32_t)(HOME_BACKOFF_MM * k_spu_h[3]);
        motion_move_steps(t, f);
        motion_wait_done();
    }

    /* PROBE cả 2 */
    {
        int32_t t[NUM_DOF];
        float   f[NUM_DOF];
        for (uint8_t i = 0; i < NUM_DOF; i++) {
            t[i] = (int32_t)g_position[i];
            f[i] = k_home_feed_slow[i];
        }
        t[2] = k_home_dir_neg[2] ? t[2] - (int32_t)(HOME_BACKOFF_MM * 2.0f * k_spu_h[2])
                                  : t[2] + (int32_t)(HOME_BACKOFF_MM * 2.0f * k_spu_h[2]);
        t[3] = k_home_dir_neg[3] ? t[3] - (int32_t)(HOME_BACKOFF_MM * 2.0f * k_spu_h[3])
                                  : t[3] + (int32_t)(HOME_BACKOFF_MM * 2.0f * k_spu_h[3]);
        motion_move_steps(t, f);

        bool stopped2 = false, stopped3 = false;
        uint32_t deadline = HAL_GetTick() + 10000u;
        while (HAL_GetTick() < deadline) {
            if (!stopped2 && read_endstop(2)) {
                motion_stop_axis(2);
                stopped2 = true;
            }
            if (!stopped3 && read_endstop(3)) {
                motion_stop_axis(3);
                stopped3 = true;
            }
            if (stopped2 && stopped3) {
                motion_flush_for_homing();
                break;
            }
            if (motion_is_queue_empty()) break;
            HAL_Delay(1);
        }
    }

    g_position[2] = 0;
    g_position[3] = 0;
    g_sys_state = SYS_IDLE;
}
