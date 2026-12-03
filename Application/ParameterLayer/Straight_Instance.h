#ifndef __STRAIGHT_H
#define __STRAIGHT_H

/* Includes ------------------------------------------------------------------*/
#include "Straight_Leg_Calc.h"
#include "car_info.h" // 仅用作引入枚举

/* Exported macro ------------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported functions --------------------------------------------------------*/

/* Servo functions */
extern Straight_Leg_t Straight_Leg[Leg_Num];

typedef enum
{
    STRAIGHT_K_PROFILE_NORMAL = 0,
    STRAIGHT_K_PROFILE_JUMP_CHECK,
    STRAIGHT_K_PROFILE_JUMP_LAND,

    STRAIGHT_K_PROFILE_NUM
} Straight_K_Profile_e;

/**
 * @brief 切换直腿模型K矩阵
 */
void Straight_Leg_Set_K_Profile(Straight_K_Profile_e profile);

/**
 * @brief 获取当前K矩阵配置，便于调试
 */
Straight_K_Profile_e Straight_Leg_Get_K_Profile(void);

#endif
