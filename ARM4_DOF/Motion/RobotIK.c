#include "RobotIK.h"
#include <math.h>

volatile float g_dbg_ik_units[4] = {0, 0, 0, 0};

/*
 * Port từ RobotGeometry::calculateGrad() sang C thuần
 * Thêm DOF0 (linear slide) trước DOF1
 *
 * Công thức gốc:
 *   rrot     = sqrt(x² + y²) - ee_offset        // bán kính top view, trừ offset
 *   rrot_ee  = rrot + ee_offset                  // bán kính đến tâm EE
 *   rside    = sqrt(rrot² + z²)                  // bán kính side view
 *
 *   rot (DOF1) = asin(x / rrot_ee)               // góc waist
 *
 *   high (DOF3)= acos((rside/2) / shank) * 2     // góc khuỷu tuyệt đối
 *
 *   if z > 0:
 *     low (DOF2) = asin(rrot/rside) + (PI-high)/2 - PI/2
 *   else:
 *     low (DOF2) = PI - asin(rrot/rside) + (PI-high)/2 - PI/2
 *
 *   high = high + low   // DOF3 tuyệt đối (cộng với DOF2)
 *
 * DOF0: x_arm = x_world - slide
 *       y_arm = y_world  (không đổi)
 *       z_arm = z_world  (không đổi)
 *       Góc DOF1 = 0 trùng phương DOF0 (trục X)
 */

/* ============================================================
 * Helpers
 * ============================================================ */
static inline float _sq(float x) { return x * x; }
static inline float _clamp(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ============================================================
 * _compute_slide — PREFER_MID
 * ============================================================ */
static float _compute_slide(const IK_Point_t* target)
{
    const float smid  = (IK_SLIDE_MIN + IK_SLIDE_MAX) * 0.5f;
    const float reach = IK_SHANK * 2.0f + IK_EE_OFFSET;

    /* DOF0 dịch theo Y — tìm slide sao cho arm với tới target.y */
    float headroom = _sq(reach) - _sq(target->x);
    if (headroom < 0.0f) headroom = 0.0f;
    float dy_max = sqrtf(headroom);

    float s_lo = target->y - dy_max;
    float s_hi = target->y + dy_max;
    if (s_lo < IK_SLIDE_MIN) s_lo = IK_SLIDE_MIN;
    if (s_hi > IK_SLIDE_MAX) s_hi = IK_SLIDE_MAX;
    if (s_lo > s_hi) s_lo = s_hi = smid;

    return _clamp(smid, s_lo, s_hi);
}

/* ============================================================
 * ik_solve
 * Port trực tiếp từ calculateGrad(), thêm DOF0
 * ============================================================ */
IK_Result_t ik_solve(const IK_Point_t* target,
                     IK_Joints_t*      result,
                     IK_ElbowCfg_t     elbow,
                     float             slide_hint)
{
    /* ── DOF0: slide ─────────────────────────────────── */
    float slide = (slide_hint >= 0.0f) ? slide_hint : _compute_slide(target);
    slide = _clamp(slide, IK_SLIDE_MIN, IK_SLIDE_MAX);

    /* ── Chuyển sang Arm frame ─────────────────────────
     * DOF1=0 trùng DOF0 (trục X world).
     * Khi DOF1=0, arm duỗi theo trục Y world.
     * Công thức gốc: rot=asin(x/rrot_ee) với x=chiều ngang, y=chiều duỗi
     * → trong world frame: x_formula=X_world, y_formula=Y_world-slide
     */
    float xmm = target->x;            /* chiều ngang (DOF1 xoay)  */
    float ymm = target->y - slide;    /* chiều arm duỗi - slide   */
    float zmm = target->z;

    /* ── Công thức gốc ───────────────────────────────── */
    float rrot_ee = sqrtf(_sq(xmm) + _sq(ymm));         /* bán kính top view đến EE */
    float rrot    = rrot_ee - IK_EE_OFFSET;              /* bán kính đến tâm khớp   */

    if (rrot_ee < IK_EPS) return IK_NO_SOLUTION;

    /* DOF1 — waist */
    float rot = asinf(_clamp(xmm / rrot_ee, -1.0f, 1.0f));

    /* rside — bán kính side view */
    float rside = sqrtf(_sq(rrot) + _sq(zmm));

    /* Kiểm tra tầm với */
    float ratio = (rside * 0.5f) / IK_SHANK;
    if (ratio > 1.0f + IK_EPS) return IK_OUT_OF_REACH;
    if (ratio < -(1.0f + IK_EPS)) return IK_OUT_OF_REACH;
    ratio = _clamp(ratio, -1.0f, 1.0f);

    /* DOF3 — high (góc khuỷu, tuyệt đối sau khi cộng low) */
    float high = acosf(ratio) * 2.0f;

    /* DOF2 — low (góc vai) */
    float low;
    if (rside < IK_EPS) return IK_TOO_CLOSE;

    float asin_val = asinf(_clamp(rrot / rside, -1.0f, 1.0f));
    if (zmm > 0.0f) {
        low = asin_val + (3.14159f - high) / 2.0f - (3.14159f / 2.0f);
    } else {
        low = 3.14159f - asin_val + (3.14159f - high) / 2.0f - (3.14159f / 2.0f);
    }

    /* DOF3 tuyệt đối = high + low (giống code gốc) */
    high = high + low;

    /* ── Kiểm tra giới hạn khớp ──────────────────────── */
    if (rot  < IK_DOF1_MIN || rot  > IK_DOF1_MAX) return IK_JOINT_LIMIT;
    if (low  < IK_DOF2_MIN || low  > IK_DOF2_MAX) return IK_JOINT_LIMIT;
    if (high < IK_DOF3_MIN || high > IK_DOF3_MAX) return IK_JOINT_LIMIT;

    result->slide_mm     = slide;
    result->waist_rad    = rot;
    result->shoulder_rad = low;
    result->elbow_rad    = high;

    return IK_OK;
}

/* ============================================================
 * ik_forward — FK theo công thức gốc
 *
 * Từ (rot, low, high) → (x, y, z) trong arm frame:
 *   Góc khuỷu tương đối = high - low
 *   r_arm = shank*cos(low) + shank*cos(high)   (projection nằm ngang)
 *   z_arm = shank*sin(low) + shank*sin(high)
 *   x_arm = (r_arm + ee_offset) * sin(rot)
 *   y_arm = (r_arm + ee_offset) * cos(rot)    (nếu rot=0 → dọc trục X)
 *
 * Cộng slide vào x_world
 * ============================================================ */
void ik_forward(const IK_Joints_t* joints, IK_Point_t* p_world)
{
    /* joints chứa góc tương đối từ home (đơn vị rad, từ motion)
     * Cộng home offset để ra góc tuyệt đối từ nằm ngang */
    const float DOF2_HOME_RAD =  38.0f * 0.017453f;
    const float DOF3_HOME_RAD =  18.0f * 0.017453f;

    float rot  = joints->waist_rad;
    float low  = joints->shoulder_rad + DOF2_HOME_RAD;
    float high = joints->elbow_rad    + DOF3_HOME_RAD;

    float r_arm   = IK_SHANK * cosf(low) + IK_SHANK * cosf(high);
    float z_arm   = IK_SHANK * sinf(low) + IK_SHANK * sinf(high);
    float rrot_ee = r_arm + IK_EE_OFFSET;

    p_world->x = rrot_ee * sinf(rot);
    p_world->y = rrot_ee * cosf(rot) + joints->slide_mm;
    p_world->z = z_arm;
}

/* ============================================================
 * ik_joints_to_units
 * DOF0: mm, DOF1/2/3: degrees
 * ============================================================ */
void ik_joints_to_units(const IK_Joints_t* joints, float units[4])
{
    const float RAD2DEG      = 57.29578f;
    const float DOF2_HOME_DEG = 38.0f;   /* góc tuyệt đối của DOF2 tại home */
    const float DOF3_HOME_DEG = 18.0f;   /* góc tuyệt đối của DOF3 tại home */

    /* IK trả về góc tuyệt đối (từ nằm ngang).
     * Motion nhận góc tương đối từ home (home=0).
     * → trừ home offset */
    units[0] = joints->slide_mm;
    units[1] = joints->waist_rad    * RAD2DEG;
    units[2] = joints->shoulder_rad * RAD2DEG - DOF2_HOME_DEG;
    units[3] = joints->elbow_rad    * RAD2DEG - DOF3_HOME_DEG;

    g_dbg_ik_units[0] = units[0];
    g_dbg_ik_units[1] = units[1];
    g_dbg_ik_units[2] = units[2];
    g_dbg_ik_units[3] = units[3];
}

/* ============================================================
 * ik_move_to
 * ============================================================ */
IK_Result_t ik_move_to(const IK_Point_t* target,
                       IK_ElbowCfg_t     elbow,
                       float             slide_hint,
                       float             feed_mm_s,
                       float             feed_deg_s)
{
    IK_Joints_t joints;
    IK_Result_t res = ik_solve(target, &joints, elbow, slide_hint);
    if (res != IK_OK) return res;

    float units[4];
    ik_joints_to_units(&joints, units);

    /* Soft limit — không cho phép DOF2/3 về âm (dưới vị trí home) */
    if (units[2] < 0.0f) return IK_JOINT_LIMIT;
    if (units[3] < 0.0f) return IK_JOINT_LIMIT;

    float feed[4] = { feed_mm_s, feed_deg_s, feed_deg_s, feed_deg_s };
    motion_move_units(units, feed);

    return IK_OK;
}

/* ============================================================
 * ik_result_str
 * ============================================================ */
const char* ik_result_str(IK_Result_t r)
{
    switch (r) {
        case IK_OK:           return "OK";
        case IK_OUT_OF_REACH: return "OUT_OF_REACH";
        case IK_TOO_CLOSE:    return "TOO_CLOSE";
        case IK_JOINT_LIMIT:  return "JOINT_LIMIT";
        case IK_SLIDE_LIMIT:  return "SLIDE_LIMIT";
        case IK_NO_SOLUTION:  return "NO_SOLUTION";
        default:              return "UNKNOWN";
    }
}
