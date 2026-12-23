#ifndef MECANUM_H
#define MECANUM_H

#ifdef __cplusplus
extern "C" {
#endif

// 轮序固定：LF=0 RF=1 LB=2 RB=3
typedef enum
{
    MEC_LF = 0,
    MEC_RF = 1,
    MEC_LB = 2,
    MEC_RB = 3,
} mecanum_wheel_t;

/**
 * @brief 麦轮逆解：底盘 (vx,vy,wz) -> 四轮线速度 v[4]
 * @param vx_cm_s  +x 前进（cm/s）
 * @param vy_cm_s  +y 向左（cm/s）
 * @param wz_rad_s +z 右手系，俯视逆时针为正（rad/s）
 * @param k_cm     K = Lx + Ly（cm）
 * @param out_v    输出四轮线速度（cm/s），顺序 LF,RF,LB,RB
 */
void Mecanum_SolveInverse(float vx_cm_s, float vy_cm_s, float wz_rad_s,
                          float k_cm, float out_v[4]);

/**
 * @brief 四轮归一化限幅：若 max(|v_i|) > max_wheel_speed，则同比例缩放
 * @param v                     输入输出，四轮线速度（cm/s）
 * @param max_wheel_speed_cm_s  最大轮速（cm/s），<=0 表示不缩放
 * @return 缩放系数（1.0 表示未缩放）
 */
float Mecanum_Normalize4(float v[4], float max_wheel_speed_cm_s);

/**
 * @brief 麦轮正解：四轮线速度 -> 底盘 (vx,vy,wz)
 * @param v_lf/v_rf/v_lb/v_rb 四轮线速度（cm/s）
 * @param k_cm                K = Lx + Ly（cm）
 * @param vx_cm_s/vy_cm_s/wz_rad_s 输出（cm/s, cm/s, rad/s）
 */
void Mecanum_SolveForward(float v_lf, float v_rf, float v_lb, float v_rb,
                          float k_cm, float *vx_cm_s, float *vy_cm_s, float *wz_rad_s);

#ifdef __cplusplus
}
#endif

#endif // MECANUM_H
