#ifndef ROBOT_IK_H
#define ROBOT_IK_H

/*
 * ============================================================
 * RobotIK.h — Động học thuận/ngược cho robot 4 DOF
 *
 * Cấu hình:
 *   DOF0 : Linear rail nằm ngang, hành trình 0..350 mm
 *   DOF1 : Waist (xoay đế), home = 0°
 *   DOF2 : Shoulder (khớp vai), home = 0°
 *   DOF3 : Elbow (khớp khuỷu), home = 0°
 *          Cơ cấu parallelogram → EE luôn song song mặt đất
 *
 * Thông số cơ học:
 *   L1          = 150 mm  (shoulder → elbow)
 *   L2          =  80 mm  (elbow → EE / điểm gắp)
 *   h_shoulder  = 135 mm  (chiều cao khớp vai từ đế DOF1)
 *   slide_max   = 350 mm
 *
 * Quy ước góc: radian, dương = ngược chiều kim đồng hồ nhìn từ trên
 *
 * Tọa độ World frame:
 *   Gốc tại tâm xoay DOF1 khi DOF0 = 0
 *   X : dọc theo rail (hướng di chuyển DOF0)
 *   Y : ngang
 *   Z : thẳng đứng lên
 * ============================================================
 */

#include "motion.h"
#include <math.h>

/* ============================================================
 * Thông số cơ học — theo RobotGeometry gốc
 * ============================================================ */
#define IK_SHANK        120.0f   /* mm — SHANK_LENGTH            */
#define IK_EE_OFFSET     55.0f   /* mm — END_EFFECTOR_OFFSET     */
#define IK_SLIDE_MIN      0.0f
#define IK_SLIDE_MAX    350.0f

/* Giới hạn góc khớp (rad) — tuyệt đối từ nằm ngang */
#define IK_DOF1_MIN     (-1.5708f)   /* -90° */
#define IK_DOF1_MAX     ( 1.5708f)   /* +90° */
#define IK_DOF2_MIN     (-1.5708f)   /* -90° */
#define IK_DOF2_MAX     ( 1.5708f)   /* +90° */
#define IK_DOF3_MIN     (-3.14159f)
#define IK_DOF3_MAX     ( 3.14159f)

#define IK_EPS          1e-6f

/* ============================================================
 * Kiểu dữ liệu
 * ============================================================ */

/* Tọa độ Cartesian World frame */
typedef struct {
    float x;   /* mm — dọc rail */
    float y;   /* mm — ngang    */
    float z;   /* mm — cao      */
} IK_Point_t;

/* Kết quả không gian khớp — đơn vị vật lý */
typedef struct {
    float slide_mm;    /* DOF0 mm         */
    float waist_rad;   /* DOF1 rad        */
    float shoulder_rad;/* DOF2 rad        */
    float elbow_rad;   /* DOF3 rad        */
} IK_Joints_t;

typedef enum {
    IK_OK            = 0,
    IK_OUT_OF_REACH  = 1,   /* ngoài tầm với                  */
    IK_TOO_CLOSE     = 2,   /* quá gần, arm không duỗi được   */
    IK_JOINT_LIMIT   = 3,   /* nghiệm vượt giới hạn khớp      */
    IK_SLIDE_LIMIT   = 4,   /* DOF0 vượt giới hạn rail        */
    IK_NO_SOLUTION   = 5,
} IK_Result_t;

typedef enum {
    IK_ELBOW_UP   = 0,  /* θ₃ > 0 */
    IK_ELBOW_DOWN = 1,  /* θ₃ < 0 */
    IK_ELBOW_AUTO = 2,  /* chọn nghiệm xa singularity       */
} IK_ElbowCfg_t;

/* ============================================================
 * API
 * ============================================================ */

/*
 * ik_solve — Giải IK từ tọa độ World frame → Joint space
 *
 * slide_hint: nếu >= 0, dùng giá trị này cho DOF0 thay vì tự tính
 *             nếu < 0,  tự tính DOF0 (chiến lược PREFER_MID)
 */
IK_Result_t ik_solve(const IK_Point_t* target,
                     IK_Joints_t*      result,
                     IK_ElbowCfg_t     elbow,
                     float             slide_hint);

/*
 * ik_forward — Thuận động học: Joint space → World frame
 */
void ik_forward(const IK_Joints_t* joints, IK_Point_t* p_world);

/*
 * ik_joints_to_units — Chuyển IK_Joints_t (rad/mm) → đơn vị vật lý
 * cho motion_move_units():
 *   DOF0: mm
 *   DOF1/2/3: độ (degrees)
 */
void ik_joints_to_units(const IK_Joints_t* joints, float units[4]);

/*
 * ik_move_to — Wrapper tiện lợi: giải IK rồi gọi motion_move_units
 * Trả về IK_Result_t, nếu OK thì move được nạp vào queue.
 */
IK_Result_t ik_move_to(const IK_Point_t* target,
                       IK_ElbowCfg_t     elbow,
                       float             slide_hint,
                       float             feed_mm_s,
                       float             feed_deg_s);

/* Mô tả lỗi dạng chuỗi */
/* Debug — xem units trước khi gửi motion, theo dõi trong Watch window */
extern volatile float g_dbg_ik_units[4];

const char* ik_result_str(IK_Result_t r);

#endif /* ROBOT_IK_H */
