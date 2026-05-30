#include "trajectory.h"
#include <math.h>

/* ============================================================
 * traj_start
 * ============================================================ */
void traj_start(Trajectory_t*     traj,
                const IK_Point_t* p_start,
                const IK_Point_t* p_end,
                IK_ElbowCfg_t     elbow,
                float             feed_mm_s,
                float             step_mm)
{
    traj->p_start = *p_start;
    traj->p_end   = *p_end;
    traj->elbow   = elbow;
    traj->feed_mm_s  = (feed_mm_s  > 0.0f) ? feed_mm_s  : TRAJ_FEED_MM_S;
    traj->feed_deg_s = TRAJ_FEED_DEG_S;
    traj->step_mm    = (step_mm    > 0.0f) ? step_mm    : TRAJ_STEP_MM;

    /* Tính chiều dài đường thẳng */
    float dx = p_end->x - p_start->x;
    float dy = p_end->y - p_start->y;
    float dz = p_end->z - p_start->z;
    traj->total_dist = sqrtf(dx*dx + dy*dy + dz*dz);

    if (traj->total_dist < 0.1f) {
        /* Khoảng cách quá nhỏ — không cần di chuyển */
        traj->state        = TRAJ_DONE;
        traj->total_steps  = 0;
        traj->current_step = 0;
        return;
    }

    /* Số bước = ceil(total_dist / step_mm), +1 để đảm bảo đến đích */
    traj->total_steps  = (int)(traj->total_dist / traj->step_mm) + 1;
    traj->current_step = 0;
    traj->state        = TRAJ_RUNNING;
    traj->last_ik_err  = IK_OK;
}

/* ============================================================
 * traj_process — Gọi mỗi vòng main loop
 *
 * Logic:
 *   1. Nếu queue đầy → return RUNNING, chờ vòng sau
 *   2. Tính điểm nội suy tiếp theo
 *   3. Giải IK
 *   4. Nạp vào motion queue
 *   5. Tăng index
 * ============================================================ */
TrajState_t traj_process(Trajectory_t* traj)
{
    if (traj->state != TRAJ_RUNNING) return traj->state;

    /* Chờ nếu queue gần đầy — giữ ít nhất 2 slot trống */
    if (motion_queue_count() >= MOVE_QUEUE_SIZE - 2) {
        return TRAJ_RUNNING;
    }

    /* Điểm cuối: nạp p_end chính xác */
    if (traj->current_step >= traj->total_steps) {
        float feed[4] = {
            traj->feed_mm_s,
            traj->feed_deg_s,
            traj->feed_deg_s,
            traj->feed_deg_s,
        };
        IK_Joints_t joints;
        IK_Result_t res = ik_solve(&traj->p_end, &joints,
                                   traj->elbow, -1.0f);
        if (res == IK_OK) {
            float units[4];
            ik_joints_to_units(&joints, units);
            motion_move_units(units, feed);
        } else {
            traj->last_ik_err = res;
            traj->state = TRAJ_ERROR;
            return TRAJ_ERROR;
        }
        traj->state = TRAJ_DONE;
        return TRAJ_DONE;
    }

    /* Nội suy tuyến tính: t ∈ [0, 1] */
    float t = (traj->current_step * traj->step_mm) / traj->total_dist;
    if (t > 1.0f) t = 1.0f;

    IK_Point_t p = {
        .x = traj->p_start.x + t * (traj->p_end.x - traj->p_start.x),
        .y = traj->p_start.y + t * (traj->p_end.y - traj->p_start.y),
        .z = traj->p_start.z + t * (traj->p_end.z - traj->p_start.z),
    };

    /* Giải IK */
    IK_Joints_t joints;
    IK_Result_t res = ik_solve(&p, &joints, traj->elbow, -1.0f);

    if (res != IK_OK) {
        traj->last_ik_err = res;
        traj->current_step++;
        return TRAJ_RUNNING;
    }

    float units[4];
    ik_joints_to_units(&joints, units);

    /* Soft limit — bỏ qua điểm nếu DOF2/3 âm */
    if (units[2] < 0.0f || units[3] < 0.0f) {
        traj->last_ik_err = IK_JOINT_LIMIT;
        traj->current_step++;
        return TRAJ_RUNNING;
    }
    float feed[4] = {
        traj->feed_mm_s,
        traj->feed_deg_s,
        traj->feed_deg_s,
        traj->feed_deg_s,
    };
    motion_move_units(units, feed);
    traj->current_step++;

    return TRAJ_RUNNING;
}

/* ============================================================
 * traj_abort
 * ============================================================ */
void traj_abort(Trajectory_t* traj)
{
    traj->state = TRAJ_IDLE;
    motion_abort();
}

/* ============================================================
 * traj_get_current_ee — FK từ vị trí khớp hiện tại → tọa độ EE
 * ============================================================ */
void traj_get_current_ee(IK_Point_t* p_out)
{
    const float DEG2RAD = 0.017453f;
    float pos[NUM_DOF];
    motion_get_position(pos);

    /* pos[] là góc tương đối từ home (endstop=0).
     * FK cần góc tuyệt đối từ nằm ngang → cộng home offset */
    IK_Joints_t joints = {
        .slide_mm     = pos[0],
        .waist_rad    = pos[1] * DEG2RAD,
        .shoulder_rad = pos[2] * DEG2RAD,   /* home offset xử lý trong ik_forward */
        .elbow_rad    = pos[3] * DEG2RAD,
    };
    ik_forward(&joints, p_out);
}
