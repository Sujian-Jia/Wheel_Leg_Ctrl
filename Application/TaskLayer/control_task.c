/**
  ******************************************************************************
  * @file    control_task.c
  * @author  RobotPilots-Hero
  * @brief   控制任务相关函数
  ******************************************************************************
  */

#include "control_task.h"

#include "Chassis.h"
#include "Hero_Private_ControlTask.h"

void StartCtrlTask(void *argument)
{
    (void)argument;
    for (;;)
    {
        #ifndef TEST_MY_LEG
        Chassis.Status_React(&Chassis);
        #else
        Chassis.mode = C_Test;  // 测试基本控制算法模式，主要用来遥控器控腿长腿角，只控关节电机
        #endif

        Chassis.Ctrl(&Chassis);
        Hero_DispatchChassisOutput();

        osDelay(HERO_CONTROL_DELAY_TICKS);
    }
}
