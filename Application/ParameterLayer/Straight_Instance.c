#include "Straight_Instance.h"
#include "pid.h"
#include <string.h>
#include "Hero_Private_Lqr_Config.h"

/**
 * 固定K矩阵表。
 * 主要用于关闭K拟合，即定义NO_K_Fitting的情况。
 */
static const float K_Coefficient_Profile
    [STRAIGHT_K_PROFILE_NUM][u_Num][X_Num] =
{
    [STRAIGHT_K_PROFILE_NORMAL] =
        K_MATRIX_COEFFICIENT_NORMAL,

    [STRAIGHT_K_PROFILE_JUMP_CHECK] =
        K_MATRIX_COEFFICIENT_JUMP_CHECK,

    [STRAIGHT_K_PROFILE_JUMP_LAND] = 
        K_MATRIX_COEFFICIENT_JUMP_LAND,
};


/**
 * 腿长拟合系数表。
 * 正常启用K_fitting时，实际使用的是这里的参数。
 */
static const float K_Fit_Coefficient_Profile
    [STRAIGHT_K_PROFILE_NUM][u_Num][X_Num][K_FIT_COEFF_NUM] =
{
    [STRAIGHT_K_PROFILE_NORMAL] =
        K_MATRIX_FIT_COEFFICIENT_NORMAL,

    [STRAIGHT_K_PROFILE_JUMP_CHECK] =
        K_MATRIX_FIT_COEFFICIENT_JUMP_CHECK,

    [STRAIGHT_K_PROFILE_JUMP_LAND] =
        K_MATRIX_FIT_COEFFICIENT_JUMP_LAND,

};


static Straight_K_Profile_e Current_K_Profile =
    STRAIGHT_K_PROFILE_NORMAL;

K_Matrix_t K_Matrix[Leg_Num] =
{
    [R_Leg] =
    {
        .K_coefficient = K_MATRIX_COEFFICIENT_NORMAL,
        .K_coefficient_fit = K_MATRIX_FIT_COEFFICIENT_NORMAL,
    },

    [L_Leg] =
    {
        .K_coefficient = K_MATRIX_COEFFICIENT_NORMAL,
        .K_coefficient_fit = K_MATRIX_FIT_COEFFICIENT_NORMAL,
    },
};

X_Matrix_t X_Matrix[Leg_Num];
State_info_t Straight_Leg_info[Leg_Num];
Ex_leg_data_t Ex_leg_data[Leg_Num];
u_t u[Leg_Num];
Straight_Leg_t Straight_Leg[Leg_Num] = {
    [R_Leg] = {
        .info        = &Straight_Leg_info[R_Leg],
        .K_info      = &K_Matrix[R_Leg],
        .X_info      = &X_Matrix[R_Leg],
        .Ex_leg_data = &Ex_leg_data[R_Leg],
        .u           = &u[R_Leg],
        .init        = Straight_Leg_Init,
    },

    [L_Leg] = {
        .info        = &Straight_Leg_info[L_Leg],
        .K_info      = &K_Matrix[L_Leg],
        .X_info      = &X_Matrix[L_Leg],
        .Ex_leg_data = &Ex_leg_data[L_Leg],
        .u           = &u[L_Leg],
        .init        = Straight_Leg_Init,
    },
};


/**
 * @brief 切换左右腿的K矩阵配置
 *
 * @note
 * 1. 只在profile发生变化时复制。
 * 2. 必须在K_fitting()之前调用。
 * 3. 同时复制固定K和拟合K，兼容NO_K_Fitting。
 * 4. 不需要重新初始化CMSIS矩阵。
 */
void Straight_Leg_Set_K_Profile(Straight_K_Profile_e profile)
{
    if (profile >= STRAIGHT_K_PROFILE_NUM)
        profile = STRAIGHT_K_PROFILE_NORMAL;

    if (profile == Current_K_Profile)
        return;

    for (int leg = 0; leg < Leg_Num; leg++)
    {
        memcpy(
            K_Matrix[leg].K_coefficient,
            K_Coefficient_Profile[profile],
            sizeof(K_Matrix[leg].K_coefficient)
        );

        memcpy(
            K_Matrix[leg].K_coefficient_fit,
            K_Fit_Coefficient_Profile[profile],
            sizeof(K_Matrix[leg].K_coefficient_fit)
        );
    }

    Current_K_Profile = profile;
}

Straight_K_Profile_e Straight_Leg_Get_K_Profile(void)
{
    return Current_K_Profile;
}
