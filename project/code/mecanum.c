#include "zf_common_headfile.h"
#include "mecanum.h"
#include <math.h>

// 【新增】侧移耦合漂移系数，需通过实际测量校准 (假设向右平移会向前偏，设为 8%)
#define STRAFE_DRIFT_COMPENSATION_X  0.01f 

void Mecanum_SolveInverse(float vx_cm_s, float vy_cm_s, float wz_rad_s,
                          float k_cm, float out_v[4])
{
    if (!out_v) return;

    // 【新增】注入反向抵消矢量：当给定了横向速度 vy 时，产生一个极小的反向 vx 抵消机械前冲
    float comp_vx = vx_cm_s - (vy_cm_s * STRAFE_DRIFT_COMPENSATION_X);

    // 你指定的逆解公式（线速度 cm/s）
    const float kw = k_cm * wz_rad_s;

    // 【修改】使用补偿后的 comp_vx 替代原始的 vx_cm_s
    out_v[MEC_LF] = comp_vx - vy_cm_s - kw;
    out_v[MEC_RF] = comp_vx + vy_cm_s + kw;
    out_v[MEC_LB] = comp_vx + vy_cm_s - kw;
    out_v[MEC_RB] = comp_vx - vy_cm_s + kw;
}

float Mecanum_Normalize4(float v[4], float max_wheel_speed_cm_s)
{
    if (!v) return 1.0f;
    if (max_wheel_speed_cm_s <= 0.0f) return 1.0f; // <=0：关闭限幅

    float a = fabsf(v[MEC_LF]);
    float b = fabsf(v[MEC_RF]);
    float c = fabsf(v[MEC_LB]);
    float d = fabsf(v[MEC_RB]);

    float max_abs = a;
    if (b > max_abs) max_abs = b;
    if (c > max_abs) max_abs = c;
    if (d > max_abs) max_abs = d;

    if (max_abs <= max_wheel_speed_cm_s || max_abs <= 1e-6f)
        return 1.0f;

    const float scale = max_wheel_speed_cm_s / max_abs;
    v[MEC_LF] *= scale;
    v[MEC_RF] *= scale;
    v[MEC_LB] *= scale;
    v[MEC_RB] *= scale;
    return scale;
}

void Mecanum_SolveForward(float v_lf, float v_rf, float v_lb, float v_rb,
                          float k_cm, float *vx_cm_s, float *vy_cm_s, float *wz_rad_s)
{
    if (vx_cm_s) *vx_cm_s = (v_lf + v_rf + v_lb + v_rb) * 0.25f;
    if (vy_cm_s) *vy_cm_s = (-v_lf + v_rf + v_lb - v_rb) * 0.25f;

    if (wz_rad_s)
    {
        const float denom = 4.0f * k_cm;
        if (fabsf(denom) > 1e-6f)
            *wz_rad_s = (-v_lf + v_rf - v_lb + v_rb) / denom;
        else
            *wz_rad_s = 0.0f;
    }
}
