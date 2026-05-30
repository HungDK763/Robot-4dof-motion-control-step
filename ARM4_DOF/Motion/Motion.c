#include "motion.h"
#include <math.h>

/* ============================================================
 * Internal helpers
 * ============================================================ */
static inline int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }
static inline float   fmax2(float a, float b) { return a > b ? a : b; }
static inline float   fmin2(float a, float b) { return a < b ? a : b; }
static inline int32_t imax2(int32_t a, int32_t b) { return a > b ? a : b; }

/* ============================================================
 * Global state
 * ============================================================ */
volatile SysState_t  g_sys_state  = SYS_IDLE;
volatile int32_t     g_position[NUM_DOF] = {0};

Stepper_t g_stepper[NUM_DOF] = {
    /* DOF 0 */ { STEP_EN_1_GPIO_Port, STEP_EN_1_Pin, STEP_PULSE_1_GPIO_Port, STEP_PULSE_1_Pin, STEP_DIR_1_GPIO_Port, STEP_DIR_1_Pin, 0 },
    /* DOF 1 */ { STEP_EN_2_GPIO_Port, STEP_EN_2_Pin, STEP_PULSE_2_GPIO_Port, STEP_PULSE_2_Pin, STEP_DIR_2_GPIO_Port, STEP_DIR_2_Pin, 0 },
    /* DOF 2 */ { STEP_EN_3_GPIO_Port, STEP_EN_3_Pin, STEP_PULSE_3_GPIO_Port, STEP_PULSE_3_Pin, STEP_DIR_3_GPIO_Port, STEP_DIR_3_Pin, 0 },
    /* DOF 3 */ { STEP_EN_4_GPIO_Port, STEP_EN_4_Pin, STEP_PULSE_4_GPIO_Port, STEP_PULSE_4_Pin, STEP_DIR_4_GPIO_Port, STEP_DIR_4_Pin, 0 },
};

static const float k_spu[NUM_DOF]   = { SPU_DOF0, SPU_DOF1, SPU_DOF2, SPU_DOF3 };
static const float k_accel[NUM_DOF] = { ACCEL_DOF0, ACCEL_DOF1, ACCEL_DOF2, ACCEL_DOF3 };

/* ============================================================
 * Move queue  (ring buffer)
 * ============================================================ */
static MoveEntry_t  move_queue[MOVE_QUEUE_SIZE];
static volatile uint8_t mq_head = 0;   // planner đọc từ đây
static volatile uint8_t mq_tail = 0;   // caller ghi vào đây
static volatile uint8_t mq_count = 0;

static inline bool mq_full(void)  { return mq_count == MOVE_QUEUE_SIZE; }
static inline bool mq_empty(void) { return mq_count == 0; }

/* ============================================================
 * Segment buffer  (ring buffer)
 * Planner tick nạp vào, stepper ISR tiêu thụ
 * ============================================================ */
static StepSegment_t seg_buf[SEG_BUFFER_SIZE];
static volatile uint8_t sb_head  = 0;  // stepper ISR đọc
static volatile uint8_t sb_tail  = 0;  // planner ghi
static volatile uint8_t sb_count = 0;

static inline bool sb_full(void)  { return sb_count == SEG_BUFFER_SIZE; }
static inline bool sb_empty(void) { return sb_count == 0; }

/* ============================================================
 * Planner state — trapezoid profile cho move đang active
 * ============================================================ */
typedef struct {
    /* Bresenham */
    int32_t  delta[NUM_DOF];        // |target - start| (steps)
    int32_t  error[NUM_DOF];        // Bresenham error accumulator
    int32_t  master_steps;          // axis có nhiều steps nhất
    int32_t  steps_done;            // số master steps đã phát

    /* Direction */
    uint8_t  dir_bits;              // bit n = 1 nghĩa là axis n đi âm

    /* Axis mask — bit n = 0: axis n bị dừng giữa chừng, không phát pulse */
    uint8_t  axis_mask;

    /* Trapezoid */
    float    v_current;
    float    v_target;
    float    accel;
    int32_t  accel_steps;
    int32_t  decel_steps;
    int32_t  cruise_steps;

    /* TIM4 */
    uint16_t step_period;

    bool     active;
} PlannerState_t;

static PlannerState_t pl;

/* ============================================================
 * Timer references (set trong motion_init)
 * ============================================================ */
static TIM_HandleTypeDef *htim4_ref = NULL;
static TIM_HandleTypeDef *htim5_ref = NULL;

/* ============================================================
 * Internal: chuyển tốc độ (steps/s) → TIM4 ARR reload value
 * ARR = (TIM4_CLK / step_freq) - 1
 * ============================================================ */
static inline uint16_t speed_to_reload(float steps_per_sec)
{
    if (steps_per_sec < 1.0f) steps_per_sec = 1.0f;
    uint32_t arr = (TIM4_CLK / (uint32_t)steps_per_sec) - 1u;
    if (arr > 65535u) arr = 65535u;
    if (arr < 1u)     arr = 1u;
    return (uint16_t)arr;
}

/* ============================================================
 * Internal: bắt đầu xử lý move entry tiếp theo từ queue
 * Tính toán trapezoid profile và Bresenham parameters
 * ============================================================ */
static void planner_load_next_move(void)
{
    if (mq_empty()) {
        pl.active = false;
        return;
    }

    MoveEntry_t *m = &move_queue[mq_head];

    /* --- Bresenham setup --- */
    int32_t master = 0;
    pl.dir_bits = 0;

    for (uint8_t i = 0; i < NUM_DOF; i++) {
        int32_t d = m->target_steps[i] - (int32_t)g_position[i];
        if (d < 0) {
            pl.dir_bits |= (1u << i);
            d = -d;
        }
        pl.delta[i]  = d;
        pl.error[i]  = 0;
        if (d > master) master = d;
    }

    pl.master_steps = master;
    pl.steps_done   = 0;
    pl.axis_mask    = 0x0F;  /* tất cả 4 axis enabled */

    if (master == 0) {
        /* zero-length move, discard */
        mq_head = (mq_head + 1) % MOVE_QUEUE_SIZE;
        mq_count--;
        planner_load_next_move();
        return;
    }

    /* --- Trapezoid setup ---
     * Sử dụng feed_rate[axis] của master axis để tính v_target.
     * Tìm axis nào là master (axis có delta lớn nhất) để lấy đúng feed.
     */
    uint8_t master_axis = 0;
    for (uint8_t i = 1; i < NUM_DOF; i++) {
        if (pl.delta[i] > pl.delta[master_axis]) master_axis = i;
    }

    /* v_target và accel theo master axis (steps/s, steps/s²) */
    pl.v_target  = m->feed_rate[master_axis] * k_spu[master_axis];
    pl.accel     = m->accel[master_axis]     * k_spu[master_axis];
    pl.v_current = 0.0f;

    /*
     * Số steps accel/decel:  v² = 2*a*s  →  s = v²/(2*a)
     * Nếu accel_steps + decel_steps > master_steps, truncate (triangle profile)
     */
    float s_accel = (pl.v_target * pl.v_target) / (2.0f * pl.accel);
    float s_decel = s_accel;   // symmetric

    if ((int32_t)(s_accel + s_decel) >= master) {
        /* Triangle: không đủ khoảng để đạt v_target */
        s_accel = master * 0.5f;
        s_decel = master - s_accel;
        /* v_peak = sqrt(2*a*s_accel) */
        pl.v_target = sqrtf(2.0f * pl.accel * s_accel);
    }

    pl.accel_steps  = (int32_t)s_accel;
    pl.decel_steps  = (int32_t)s_decel;
    pl.cruise_steps = master - pl.accel_steps - pl.decel_steps;

    /* Bắt đầu từ tốc độ rất nhỏ (tránh ARR overflow) */
    pl.v_current   = 50.0f;  // 50 steps/s starting speed
    pl.step_period = speed_to_reload(pl.v_current);
    pl.active      = true;

    /* Set direction tất cả axis */
    for (uint8_t i = 0; i < NUM_DOF; i++) {
        uint8_t dir_state = (pl.dir_bits & (1u << i)) ? GPIO_PIN_SET : GPIO_PIN_RESET;
        if (g_stepper[i].invert_dir) dir_state ^= 1u;
        STEPPER_DIR(&g_stepper[i], dir_state);
    }
}

/* ============================================================
 * Internal: tính step_flags cho 1 master step (Bresenham)
 * Trả về bitmask axis nào cần pulse trong step này
 * ============================================================ */
static uint8_t bresenham_next_flags(void)
{
    uint8_t flags = 0;

    for (uint8_t i = 0; i < NUM_DOF; i++) {
        if (pl.delta[i] == 0) continue;
        if (!(pl.axis_mask & (1u << i))) continue;  /* axis bị mask — bỏ qua */
        pl.error[i] += pl.delta[i];
        if (pl.error[i] >= pl.master_steps) {
            pl.error[i] -= pl.master_steps;
            flags |= (1u << i);
        }
    }
    return flags;
}

/* ============================================================
 * Internal: cập nhật v_current theo trapezoid, trả về step_period mới
 * Gọi mỗi lần chuẩn bị 1 segment (1 master step)
 * ============================================================ */
static uint16_t trapezoid_update(void)
{
    int32_t remaining = pl.master_steps - pl.steps_done;

    if (pl.steps_done < pl.accel_steps) {
        /* Accelerating: v² = v₀² + 2*a*Δs  (Δs = 1 step) */
        float v2 = pl.v_current * pl.v_current + 2.0f * pl.accel;
        pl.v_current = sqrtf(v2);
        if (pl.v_current > pl.v_target) pl.v_current = pl.v_target;

    } else if (remaining <= pl.decel_steps) {
        /* Decelerating */
        float v2 = pl.v_current * pl.v_current - 2.0f * pl.accel;
        if (v2 < 50.0f * 50.0f) v2 = 50.0f * 50.0f;  // không để về 0
        pl.v_current = sqrtf(v2);

    } else {
        /* Cruise */
        pl.v_current = pl.v_target;
    }

    return speed_to_reload(pl.v_current);
}

/* ============================================================
 * motion_planner_tick — gọi từ TIM5 ISR @ 1kHz
 *
 * Mỗi tick: nếu seg_buffer còn chỗ, tạo thêm segments từ
 * move hiện tại và nạp vào seg_buffer.
 * ============================================================ */
void motion_planner_tick(void)
{
    if (g_sys_state != SYS_RUN && g_sys_state != SYS_HOMING) return;

    if (!pl.active) {
        planner_load_next_move();
        if (!pl.active) {
            /* Không có gì trong queue — chỉ set IDLE nếu đang RUN bình thường,
             * KHÔNG đụng vào SYS_HOMING để homing FSM tự quản lý state */
            if (g_sys_state == SYS_RUN) {
                g_sys_state = SYS_IDLE;
            }
            return;
        }
    }

    /*
     * Mỗi tick (1ms) nạp tối đa 8 segments để không block quá lâu.
     * Stepper ISR sẽ consume từ phía kia.
     */
    uint8_t pushed = 0;
    while (!sb_full() && pl.active && pushed < 8) {

        if (pl.steps_done >= pl.master_steps) {
            /*
             * Move hoàn thành. g_position đã được ISR cập nhật
             * từng step — chỉ cần discard entry khỏi queue.
             * KHÔNG ghi đè g_position bằng target ở đây để tránh
             * race condition với ISR đang chạy song song.
             */
            move_queue[mq_head].valid = false;
            mq_head = (mq_head + 1) % MOVE_QUEUE_SIZE;
            __disable_irq();
            mq_count--;
            __enable_irq();
            pl.active = false;
            break;
        }

        /* Tạo 1 segment */
        uint8_t  flags  = bresenham_next_flags();
        uint16_t period = trapezoid_update();
        pl.steps_done++;

        StepSegment_t seg = {
            .step_flags   = flags,
            .dir_bits     = pl.dir_bits,
            .reload_value = period,
            .valid        = true,
        };

        seg_buf[sb_tail] = seg;
        sb_tail = (sb_tail + 1) % SEG_BUFFER_SIZE;
        __disable_irq();
        sb_count++;
        __enable_irq();
        pushed++;
    }
}

/* ============================================================
 * motion_stepper_isr — gọi từ TIM4 IRQHandler
 *
 * Pop 1 segment, phát step pulse cho các axis tương ứng,
 * rồi set lại ARR để timer biết khi nào gọi tiếp.
 * ============================================================ */
void motion_stepper_isr(void)
{
    /* Kéo step pin xuống LOW cho tất cả axis (cuối pulse trước) */
    for (uint8_t i = 0; i < NUM_DOF; i++) {
        STEPPER_STEP_LOW(&g_stepper[i]);
    }

    if (sb_empty() || g_sys_state == SYS_HOLD) {
        __HAL_TIM_SET_AUTORELOAD(htim4_ref, speed_to_reload(100.0f));
        return;
    }

    StepSegment_t *seg = &seg_buf[sb_head];

    /* Phát step pulse và tracking g_position real-time */
    for (uint8_t i = 0; i < NUM_DOF; i++) {
        if (seg->step_flags & (1u << i)) {
            STEPPER_STEP_HIGH(&g_stepper[i]);
            /* Cập nhật vị trí ngay tại đây — dir_bits bit i = 1 là đi âm */
            if (seg->dir_bits & (1u << i)) {
                g_position[i]--;
            } else {
                g_position[i]++;
            }
        }
    }

    /* Set ARR cho interrupt tiếp theo */
    __HAL_TIM_SET_AUTORELOAD(htim4_ref, seg->reload_value);

    /* Consume segment */
    sb_head = (sb_head + 1) % SEG_BUFFER_SIZE;
    sb_count--;   /* ISR context, không cần disable_irq */
}

/* ============================================================
 * Public API
 * ============================================================ */

void motion_init(void)
{
    /* Lấy handle timer — bạn cần extern hoặc truyền vào */
    extern TIM_HandleTypeDef htim4;
    extern TIM_HandleTypeDef htim5;
    htim4_ref = &htim4;
    htim5_ref = &htim5;

    memset(&pl, 0, sizeof(pl));
    memset(move_queue, 0, sizeof(move_queue));
    memset(seg_buf, 0, sizeof(seg_buf));

    mq_head = mq_tail = mq_count = 0;
    sb_head = sb_tail = sb_count = 0;
    g_sys_state = SYS_IDLE;

    /* Enable tất cả stepper */
    for (uint8_t i = 0; i < NUM_DOF; i++) {
        STEPPER_ENABLE(&g_stepper[i]);
    }

    /* TIM4 + TIM5 đã được Start trong main.c trước motion_init()
     * Không Start lại ở đây để tránh reset counter giữa chừng */
}

bool motion_move_steps(int32_t target[NUM_DOF], float feed[NUM_DOF])
{
    if (mq_full()) return false;
    if (g_sys_state == SYS_ALARM) return false;

    MoveEntry_t *m = &move_queue[mq_tail];
    for (uint8_t i = 0; i < NUM_DOF; i++) {
        m->target_steps[i] = target[i];
        m->feed_rate[i]    = feed[i];
        m->accel[i]        = k_accel[i];
    }
    m->valid = true;

    mq_tail = (mq_tail + 1) % MOVE_QUEUE_SIZE;
    __disable_irq();
    mq_count++;
    __enable_irq();

    /* Đánh thức planner ngay — không chờ TIM5 tick đầu tiên */
    if (g_sys_state == SYS_IDLE) {
        g_sys_state = SYS_RUN;
    }

    return true;
}

bool motion_move_units(float target_units[NUM_DOF], float feed_units[NUM_DOF])
{
    int32_t steps[NUM_DOF];
    float   feed_steps[NUM_DOF];
    for (uint8_t i = 0; i < NUM_DOF; i++) {
        steps[i]      = (int32_t)(target_units[i] * k_spu[i]);
        feed_steps[i] = feed_units[i];  /* feed_rate dùng đơn vị vật lý, nhân spu trong planner */
    }
    return motion_move_steps(steps, feed_steps);
}

void motion_hold(void)
{
    g_sys_state = SYS_HOLD;
}

void motion_resume(void)
{
    if (g_sys_state == SYS_HOLD) {
        g_sys_state = mq_empty() ? SYS_IDLE : SYS_RUN;
    }
}

void motion_abort(void)
{
    __disable_irq();
    pl.active = false;
    mq_head = mq_tail = mq_count = 0;
    sb_head = sb_tail = sb_count = 0;
    __enable_irq();

    g_sys_state = SYS_IDLE;
}

/*
 * Dùng riêng cho homing: flush queue như abort nhưng KHÔNG thay đổi
 * g_sys_state — giữ nguyên SYS_HOMING để các phase tiếp theo hoạt động.
 */
void motion_flush_for_homing(void)
{
    __disable_irq();
    pl.active = false;
    mq_head = mq_tail = mq_count = 0;
    sb_head = sb_tail = sb_count = 0;
    __enable_irq();
    HAL_Delay(2);   /* cho ISR kịp nhận biết buffer rỗng */
}

/* Dừng 1 axis giữa chừng — axis còn lại vẫn tiếp tục */
void motion_stop_axis(uint8_t axis)
{
    if (axis >= NUM_DOF) return;
    __disable_irq();
    pl.axis_mask &= ~(uint8_t)(1u << axis);
    __enable_irq();
}

/*
 * Chờ planner và seg_buffer drain hết — dùng trong homing.
 * Không check g_sys_state vì khi homing state = SYS_HOMING, không phải SYS_IDLE.
 */
void motion_wait_done(void)
{
    HAL_Delay(2);   /* đợi planner kịp load segment đầu tiên */
    uint32_t timeout = HAL_GetTick() + 10000u;
    while (HAL_GetTick() < timeout) {
        __disable_irq();
        uint8_t sc = sb_count;
        uint8_t mc = mq_count;
        __enable_irq();
        if (sc == 0 && mc == 0) break;
        HAL_Delay(1);
    }
    HAL_Delay(1);
}

bool motion_is_idle(void)
{
    return (g_sys_state == SYS_IDLE) && sb_empty() && mq_empty();
}

bool motion_is_queue_empty(void)
{
    __disable_irq();
    uint8_t sc = sb_count;
    uint8_t mc = mq_count;
    __enable_irq();
    return (sc == 0 && mc == 0);
}

uint8_t motion_queue_count(void)
{
    return mq_count;
}

void motion_get_position(float pos_units[NUM_DOF])
{
    for (uint8_t i = 0; i < NUM_DOF; i++) {
        pos_units[i] = (float)g_position[i] / k_spu[i];
    }
}
