#include "LaserRanging_kalman.h"

#include "Hero_Private_Fusion_Config.h"
#include <string.h>
#include <math.h>


DualLaser_KF_t LR_DualKF;   // 全局双激光滤波器实例

void DualLaser_KF_Init(DualLaser_KF_t *dkf)
{
    if (!dkf) return;

    static float F_Init[4] = {1.0f, -TIME_STEP, 0.0f, 1.0f};
    static float Q_Init[4] = {
        0.25f*LR_NOISE_V_2*TIME_STEP*TIME_STEP*TIME_STEP*TIME_STEP,
        0.5f*LR_NOISE_V_2*TIME_STEP*TIME_STEP*TIME_STEP,
        0.5f*LR_NOISE_V_2*TIME_STEP*TIME_STEP*TIME_STEP,
        LR_NOISE_V_2*TIME_STEP*TIME_STEP
    };
    static float H_Init[4] = {1.0f,0.0f,0.0f,1.0f};
    static float R_Init[4] = {LR_NOISE_D_MEAS,0.0f,0.0f,LR_NOISE_V_MEAS};
    static float P_Init[4] = LR_INITIAL_COVARIANCE;

    Kalman_Filter_Init(&dkf->kf, 2, 0, 2);
    memcpy(dkf->kf.F_data, F_Init, sizeof(F_Init));
    memcpy(dkf->kf.Q_data, Q_Init, sizeof(Q_Init));
    memcpy(dkf->kf.H_data, H_Init, sizeof(H_Init));
    memcpy(dkf->kf.R_data, R_Init, sizeof(R_Init));
    memcpy(dkf->kf.P_data, P_Init, sizeof(P_Init));

    dkf->kf.xhat_data[0] = 0.0f;
    dkf->kf.xhat_data[1] = 0.0f;
    dkf->first_update_flag = 1;
    dkf->fused_distance = 0.0f;
    dkf->fused_speed = 0.0f;
}

void DualLaser_KF_Update(DualLaser_KF_t *dkf,
                         float left_distance_m, bool left_valid,
                         float right_distance_m, bool right_valid,
                         float speed_mps)
{
    if (!dkf) return;

    float d_obs = 0.0f;
    uint8_t valid_count = 0;

    if (left_valid)
    {
        d_obs += left_distance_m;
        valid_count++;
    }
    if (right_valid)
    {
        d_obs += right_distance_m;
        valid_count++;
    }

    if (valid_count == 0)
    {
        // 两个激光都无效，不更新滤波器
        return;
    }

    // 平均值作为观测值
    d_obs /= valid_count;

    float v_obs = speed_mps; // m/s

    if (dkf->first_update_flag)
    {
        dkf->kf.xhat_data[0] = d_obs;
        dkf->kf.xhat_data[1] = v_obs;
        dkf->first_update_flag = 0;
        dkf->fused_distance = d_obs;
        dkf->fused_speed = v_obs;
        return;
    }

    // 设置观测向量
    dkf->kf.MeasuredVector[0] = d_obs;
    dkf->kf.MeasuredVector[1] = v_obs;

    // 执行卡尔曼滤波
    Kalman_Filter_Update(&dkf->kf);

    // 提取滤波结果
    dkf->fused_distance = dkf->kf.FilteredValue[0];
    dkf->fused_speed = dkf->kf.FilteredValue[1];

    // 限幅处理
    if(dkf->fused_distance < LR_DISTANCE_MIN_M)
        dkf->fused_distance = LR_DISTANCE_MIN_M;

    if(fabs(dkf->fused_distance) >= LR_DISTANCE_MAX_M)
        dkf->fused_distance = (dkf->fused_distance>0?1:-1)*LR_DISTANCE_MAX_M;
}
