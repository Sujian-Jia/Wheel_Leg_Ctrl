/**
  ******************************************************************************
  * @file    observe_task.c
  * @author  RobotPilots-Hero
  * @brief   数据更新任务
  ******************************************************************************
  */
#include "observe_task.h"

#include "Chassis.h"
#include "LaserRanging_kalman.h"
#include "Hero_Private_Observation.h"

float speed_result, fused_distance, fused_speed;

void StartUpdataTask(void *argument)
{
    (void)argument;
    for (;;)
    {
        Chassis.Data_Update(&Chassis);

        Hero_RangeSample ranges = Hero_ReadDecodedRanges();
        speed_result = 0.5f * (Chassis.Leg_Unit[R_Leg]->Straight->info->sd1 + Chassis.Leg_Unit[L_Leg]->Straight->info->sd1);
        DualLaser_KF_Update(&LR_DualKF,
                           ranges.left_m, ranges.left_valid,
                           ranges.right_m, ranges.right_valid, speed_result);

        fused_distance = LR_DualKF.fused_distance; // m
        fused_speed    = LR_DualKF.fused_speed;    // m/s

        osDelay(HERO_OBSERVE_DELAY_TICKS);
    }
}
