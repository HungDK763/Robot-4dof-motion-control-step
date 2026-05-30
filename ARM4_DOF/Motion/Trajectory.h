#ifndef TRAJECTORY_H
#define TRAJECTORY_H

#include "RobotIK.h"
#include "motion.h"

/* ============================================================
 * Cấu hình
 * ============================================================ */
#define TRAJ_STEP_MM      1.0f    /* mm/điểm — độ mịn đường đi  */
#define TRAJ_FEED_MM_S   30.0f   /* tốc độ EE mặc định (mm/s)  */
#define TRAJ_FEED_DEG_S  20.0f   /* feed khớp góc (deg/s)       */

/* ============================================================
 * Trạng thái trajectory
 * ============================================================ */
typedef enum {
    TRAJ_IDLE    = 0,
    TRAJ_RUNNING = 1,
    TRAJ_DONE    = 2,
    TRAJ_ERROR   = 3,
} TrajState_t;

typedef struct {
    IK_Point_t   p_start;      /* điểm bắt đầu                  */
    IK_Point_t   p_end;        /* điểm kết thúc                  */
    float        total_dist;   /* tổng chiều dài đường (mm)      */
    float        step_mm;      /* bước nội suy (mm)              */
    float        feed_mm_s;    /* tốc độ EE (mm/s)               */
    float        feed_deg_s;   /* tốc độ khớp góc (deg/s)        */
    IK_ElbowCfg_t elbow;       /* cấu hình khuỷu                 */

    int          total_steps;  /* tổng số bước                   */
    int          current_step; /* bước hiện tại                  */
    TrajState_t  state;
    IK_Result_t  last_ik_err;  /* lỗi IK cuối nếu state = ERROR  */
} Trajectory_t;

/* ============================================================
 * API
 * ============================================================ */

/*
 * traj_start — Khởi tạo trajectory đường thẳng từ p_start đến p_end.
 * Gọi 1 lần, sau đó gọi traj_process() mỗi vòng loop.
 */
void traj_start(Trajectory_t*     traj,
                const IK_Point_t* p_start,
                const IK_Point_t* p_end,
                IK_ElbowCfg_t     elbow,
                float             feed_mm_s,
                float             step_mm);

/*
 * traj_process — Gọi mỗi vòng main loop.
 * Nếu queue còn chỗ, tính và nạp 1 điểm tiếp theo.
 * Trả về trạng thái hiện tại.
 */
TrajState_t traj_process(Trajectory_t* traj);

/* Hủy trajectory đang chạy */
void traj_abort(Trajectory_t* traj);

/* Lấy vị trí EE hiện tại từ g_position (FK từ joint steps) */
void traj_get_current_ee(IK_Point_t* p_out);

#endif /* TRAJECTORY_H */
