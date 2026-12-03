#ifndef __LASERRANGING_KALMAN_H
#define __LASERRANGING_KALMAN_H

#include <stdbool.h>
#include <stdint.h>
#include "kalman_filter.h"
typedef struct
{
    KalmanFilter_t kf;
    uint8_t first_update_flag;
    float fused_distance;  // 输出融合距离
    float fused_speed;     // 输出融合速度
} DualLaser_KF_t;


// 双激光融合滤波器实例
extern DualLaser_KF_t LR_DualKF;

// 初始化双激光融合滤波器
void DualLaser_KF_Init(DualLaser_KF_t *dkf);

// 更新双激光融合滤波器（自动判断左右激光及置信度）
void DualLaser_KF_Update(DualLaser_KF_t *dkf,
                         float left_distance_m, bool left_valid,
                         float right_distance_m, bool right_valid,
                         float speed_mps);

#endif
