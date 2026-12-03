/**
  ******************************************************************************
  * File Name          : Straight_Leg_Calc.c
  * Description        : Code for Straight_Leg_Calc applications
  ******************************************************************************
  * @attention
  * Copyright (c) 2026 SZU RobotPilots.
  * @author
  * Liang 
  ==============================================================================
                      ##### How To Use #####
  ==============================================================================

  (#) 调用初始化函数
      Straight_Leg_Init

  (#) 调用获取外部数据API
      Straight_Leg_Target_State_update
      Straight_Leg_External_data_update
      Straight_Leg_Bullet_Num_Update

  (#) 在使用LQR模式时先调用K_Matrix_Fitting_Update，后调用Straight_Leg_Torque_Cal，
      即可自动计算控制量u=[Tw Tp]^T

  (#) 调用以下函数获取控制量的值
      Get_LQR_Tw
      Get_LQR_Tp
  */

#include "Straight_Leg_Calc.h"
#include "Hero_Private_Lqr_Config.h"

#include "rp_math.h"
#include <math.h>
#include <string.h>

#ifndef STRAIGHT_LEG_USE_MODEL_EQUILIBRIUM_FOR_CONTROL
/*
 * 0：保持你当前实车行为，控制目标和静态补偿仍为0；
 *    但LESO内部仍使用MATLAB线性化工作点做增量化。
 * 1：控制目标和静态补偿也使用MATLAB工作点。
 *
 * 初次接入LESO建议保持0，确认符号和扰动估计正确后再单独测试1。
 */
#define STRAIGHT_LEG_USE_MODEL_EQUILIBRIUM_FOR_CONTROL  0
#endif

// ===================== 机体与弹丸参数 =====================
// 单发弹丸质量，kg
// 满弹丸数量

// 单侧腿等效质量，kg
// 重力加速度，m/s^2
#define G_VAL               9.81f

// SolidWorks 实测，单位 m
// cx > 0 表示质心在髋关节转轴前方

// ===================== Straight_Leg_t 相关函数声明 =====================
static void Straight_Leg_Target_State_update(Straight_Leg_t* My_Model,
                                             float tar_thetal,
                                             float tar_thetald1,
                                             float tar_s,
                                             float tar_sd1,
                                             float tar_thetab,
                                             float tar_thetabd1);

static void Straight_Leg_External_data_update(Straight_Leg_t* My_Model, float l0);
static void Straight_Leg_Bullet_Num_Update(Straight_Leg_t* My_Model, float bullet_num);
static void Straight_Leg_Torque_Cal(Straight_Leg_t* My_Model);
static void K_Matrix_Fitting_Update(Straight_Leg_t* My_Model);
static float Get_LQR_Tw(Straight_Leg_t* My_Model);
static float Get_LQR_Tp(Straight_Leg_t* My_Model);

static void Straight_Leg_LESO_Actual_Input_Update(Straight_Leg_t* My_Model,
                                                   float applied_Tw_model,
                                                   float applied_Tp_model);
static void Straight_Leg_LESO_Disturbance_Update_Set(Straight_Leg_t* My_Model,
                                                      bool enable);
static void Straight_Leg_LESO_Reset(Straight_Leg_t* My_Model);

// ===================== private functions =====================
static void Straight_Leg_Mat_Init(Straight_Leg_t* My_Model);
static void Straight_Leg_Xmat_update(Straight_Leg_t* My_Model);
static void Straight_Leg_Err_State_update(Straight_Leg_t* My_Model);
static float Limit_Float(float x, float min_val, float max_val);
static void Straight_Leg_Body_Param_Update(Straight_Leg_t* My_Model);
static void Straight_Leg_Equilibrium_Update(Straight_Leg_t* My_Model);
static void Straight_Leg_LESO_Measurement_Build(Straight_Leg_t* My_Model,
                                                 float y[MIMO_LESO_STATE_DIM]);

/**
  * @brief  直腿模型软件层初始化
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval None
  */
void Straight_Leg_Init(Straight_Leg_t* My_Model)
{
    // 矩阵初始化，用于后面计算
    Straight_Leg_Mat_Init(My_Model);

    // 初始化默认弹丸参数为空仓
    Straight_Leg_Body_Param_Update(My_Model);

    #if MIMO_LESO_ENABLE
    MIMO_LESO_Init(&My_Model->leso);
    My_Model->leso_comp_enable = false;
    My_Model->leso_disturbance_update_enable = true;
    My_Model->leso_comp_gain = 0.0f;
    #endif

    // 函数指针初始化
    My_Model->target_state_update = Straight_Leg_Target_State_update;
    My_Model->ex_data_update      = Straight_Leg_External_data_update;
    My_Model->bullet_num_update   = Straight_Leg_Bullet_Num_Update;

    My_Model->LQR_cal             = Straight_Leg_Torque_Cal;
    My_Model->K_fitting           = K_Matrix_Fitting_Update;
    My_Model->get_Tw              = Get_LQR_Tw;
    My_Model->get_Tp              = Get_LQR_Tp;

    My_Model->leso_actual_input_update		=	Straight_Leg_LESO_Actual_Input_Update;
    My_Model->leso_disturbance_update_set =	Straight_Leg_LESO_Disturbance_Update_Set;
    My_Model->leso_reset =	Straight_Leg_LESO_Reset;
}

/**
  * @brief  状态结构体目标更新API
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval None
  */
static void Straight_Leg_Target_State_update(Straight_Leg_t* My_Model,
                                             float tar_thetal,
                                             float tar_thetald1,
                                             float tar_s,
                                             float tar_sd1,
                                             float tar_thetab,
                                             float tar_thetabd1)
{
    My_Model->info->target_thetal   = tar_thetal;
    My_Model->info->target_thetald1 = tar_thetald1;
    My_Model->info->target_s        = tar_s;
    My_Model->info->target_sd1      = tar_sd1;
    My_Model->info->target_thetab   = tar_thetab;
    My_Model->info->target_thetabd1 = tar_thetabd1;
}

/**
  * @brief  外部腿长数据更新API
  * @param  Straight_Leg_t* model 直腿结构体
  * @param  l0 当前腿长
  * @retval None
  */
static void Straight_Leg_External_data_update(Straight_Leg_t* My_Model, float l0)
{
    My_Model->Ex_leg_data->l0 = l0;
}

/**
  * @brief  限幅函数
  * @retval 限幅后的值
  */
static float Limit_Float(float x, float min_val, float max_val)
{
    if (x < min_val) return min_val;
    if (x > max_val) return max_val;

    return x;
}

/**
  * @brief  根据弹丸数量更新机体质量和质心参数
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval None
  */
static void Straight_Leg_Body_Param_Update(Straight_Leg_t* My_Model)
{
    float bullet_num = Limit_Float(My_Model->Ex_leg_data->bullet_num, 0.0f, BULLET_MAX_NUM);
    float q = bullet_num / BULLET_MAX_NUM;

    My_Model->Ex_leg_data->bullet_num = bullet_num;
    My_Model->Ex_leg_data->bullet_q   = q;

    My_Model->Ex_leg_data->M_body = M_EMPTY_BODY_KG + bullet_num * BULLET_MASS_KG;

    // 空仓到满仓质心线性插值
    My_Model->Ex_leg_data->cx = CX_EMPTY_M + (CX_FULL_M - CX_EMPTY_M) * q;
    My_Model->Ex_leg_data->cz = CZ_EMPTY_M + (CZ_FULL_M - CZ_EMPTY_M) * q;
}

/**
  * @brief  弹丸数量更新API
  * @param  Straight_Leg_t* model 直腿结构体
  * @param  bullet_num 当前弹丸数量
  * @retval None
  */
static void Straight_Leg_Bullet_Num_Update(Straight_Leg_t* My_Model, float bullet_num)
{
    My_Model->Ex_leg_data->bullet_num = bullet_num;
    Straight_Leg_Body_Param_Update(My_Model);
}

static void Straight_Leg_LESO_Actual_Input_Update(
    Straight_Leg_t* My_Model,
    float applied_Tw_model,
    float applied_Tp_model)
{
#if MIMO_LESO_ENABLE
    /*
     * MATLAB模型在u_eq附近线性化，观测器输入必须使用：
     * delta_u = u_applied - u_eq。
     */
    MIMO_LESO_Set_Input(
        &My_Model->leso,
        applied_Tw_model - My_Model->Ex_leg_data->model_Tw_eq,
        applied_Tp_model - My_Model->Ex_leg_data->model_Tp_eq);
#else
    (void)My_Model;
    (void)applied_Tw_model;
    (void)applied_Tp_model;
#endif
}

static void Straight_Leg_LESO_Disturbance_Update_Set(
    Straight_Leg_t* My_Model,
    bool enable)
{
    #if MIMO_LESO_ENABLE
    My_Model->leso_disturbance_update_enable = enable;
    MIMO_LESO_Set_Disturbance_Update(&My_Model->leso, enable);
    #else
    (void)My_Model;
    (void)enable;
    #endif
}

static void Straight_Leg_LESO_Reset(Straight_Leg_t* My_Model)
{
#if MIMO_LESO_ENABLE
    MIMO_LESO_Invalidate(&My_Model->leso);
#else
    (void)My_Model;
#endif
}

/**
  * @brief  根据当前腿长、弹丸数量、质心位置计算静态平衡点和补偿力矩
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval None
  */
static void Straight_Leg_Equilibrium_Update(Straight_Leg_t* My_Model)
{
    Straight_Leg_Body_Param_Update(My_Model);

    float l0     = My_Model->Ex_leg_data->l0;
    float M_body = My_Model->Ex_leg_data->M_body;
    float cx     = My_Model->Ex_leg_data->cx;

    float sin_thetal_eq = 0.0f;

    /*
     * 静态平衡近似：机体质量作用在髋关节偏移 cx 处；
     * 腿质量 MP_LEG_KG 的质心近似在腿中点；
     *
     * 分母 = M_body*l0 + MP_LEG_KG*l0/2
     *
     * cx > 0 表示质心在前方；
     * 当前模型中 thetal 顺时针为正；
     * 由力矩平衡得到 sin(thetal_eq) 取负号。
     */
    float denom = M_body * l0 + MP_LEG_KG * l0 * 0.5f;

    if (fabsf(denom) > 1.0e-6f) sin_thetal_eq = -M_body * cx / denom;
    else                        sin_thetal_eq = 0.0f;
    sin_thetal_eq = Limit_Float(sin_thetal_eq, -1.0f, 1.0f);

    /*
     * MATLAB线性化工作点：
     * theta_eq = asin(-M*cx / (M*l0 + Mp*l0/2))
     * phi_eq   = 0
     * T_eq     = 0
     * Tp_eq    = M*g*cx
     */
    My_Model->Ex_leg_data->model_thetal_eq = asinf(sin_thetal_eq);
    My_Model->Ex_leg_data->model_thetab_eq = 0.0f;
    My_Model->Ex_leg_data->model_Tw_eq = 0.0f;
    My_Model->Ex_leg_data->model_Tp_eq = M_body * G_VAL * cx;

#if STRAIGHT_LEG_USE_MODEL_EQUILIBRIUM_FOR_CONTROL
    My_Model->Ex_leg_data->thetal_eq =
        My_Model->Ex_leg_data->model_thetal_eq;
    My_Model->Ex_leg_data->thetab_eq =
        My_Model->Ex_leg_data->model_thetab_eq;
    My_Model->Ex_leg_data->Tw_eq =
        My_Model->Ex_leg_data->model_Tw_eq;
    My_Model->Ex_leg_data->Tp_eq =
        My_Model->Ex_leg_data->model_Tp_eq;
#else
    /* 保持原有控制输出行为，避免接入LESO时同时改变静态补偿。 */
    My_Model->Ex_leg_data->thetal_eq = 0.0f;
    My_Model->Ex_leg_data->thetab_eq = 0.0f;
    My_Model->Ex_leg_data->Tw_eq = 0.0f;
    My_Model->Ex_leg_data->Tp_eq = 0.0f;
#endif
}

/**
  * @brief  计算直腿模型驱动轮、关节力矩
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval None
  *
  * @note   当前控制律：
  *         X_err = X_target - X_state
  *         u = K * X_err
  *         u_final = u + u_eq
  */
static void Straight_Leg_Torque_Cal(Straight_Leg_t* My_Model)
{
    arm_status status = ARM_MATH_SUCCESS;

    // 先根据弹丸数量和腿长计算新的平衡点与静态补偿
    Straight_Leg_Equilibrium_Update(My_Model);

    // 更新状态矩阵，X_state, X_target
    Straight_Leg_Xmat_update(My_Model);

#if MIMO_LESO_ENABLE
    /*
     * 允许每周期调用；MIMO_LESO_Update_Model内部有腿长/弹量变化阈值。
     */
    const bool leso_model_ok =
        MIMO_LESO_Update_Model(
            &My_Model->leso,
            My_Model->Ex_leg_data->l0,
            My_Model->Ex_leg_data->bullet_q);

    MIMO_LESO_Set_Disturbance_Update(
        &My_Model->leso,
        My_Model->leso_disturbance_update_enable);

    if (leso_model_ok)
    {
        float y[MIMO_LESO_STATE_DIM];
        Straight_Leg_LESO_Measurement_Build(My_Model, y);

        /*
         * 此时u_last仍是上一周期实际输入，时序正确：
         * y[k] + u_applied[k-1] -> observer update。
         */
        MIMO_LESO_Update(&My_Model->leso, y);
    }
#endif

    // X_err = X_target - X_state
    status |= Matrix_Subtract(&My_Model->X_info->X_target_mat,
                              &My_Model->X_info->X_state_mat,
                              &My_Model->X_info->X_err_mat);


    // X_err更新到状态结构体，方便debug
    Straight_Leg_Err_State_update(My_Model);

    // u_delta_lqr = K * X_err
    status |= Matrix_Multiply(&My_Model->K_info->K_mat,
                              &My_Model->X_info->X_err_mat,
                              &My_Model->u->u_mat);

    // u_physical = u_delta_lqr + u_eq
    My_Model->u->u_mat_storage[Tw] += My_Model->Ex_leg_data->Tw_eq;
    My_Model->u->u_mat_storage[Tp] += My_Model->Ex_leg_data->Tp_eq;

#if MIMO_LESO_ENABLE
    /*
     * 扰动与控制输入通过同一个B矩阵进入，因此使用负补偿。
     */
    if (My_Model->leso_comp_enable &&
        My_Model->leso_disturbance_update_enable)
    {
        const float gain =
            Limit_Float(My_Model->leso_comp_gain, 0.0f, 1.0f);

        My_Model->u->u_mat_storage[Tw] -=
            gain * My_Model->leso.d_comp[0];

        My_Model->u->u_mat_storage[Tp] -=
            gain * My_Model->leso.d_comp[1];
    }

    /*
     * 回退值：假设本模块输出就是实际施加力矩。
     * 若后级还有力矩限幅、功率限制等，必须在限幅后调用
     * leso_actual_input_update()覆盖这里的值。
     */
    Straight_Leg_LESO_Actual_Input_Update(
        My_Model,
        My_Model->u->u_mat_storage[Tw],
        My_Model->u->u_mat_storage[Tp]);
#endif

    (void)status;
}

/**
  * @brief  根据实时腿长和弹丸比例拟合K矩阵
  * @param  Straight_Leg_t* My_Model
  * @retval None
  *
  * @note   K = a0 + a1*l0 + a2*l0^2 + a3*l0^3
  *           + q*(b0 + b1*l0 + b2*l0^2 + b3*l0^3)
  *
  *         系数顺序：
  *         {a0, a1, a2, a3, b0, b1, b2, b3}
  */
static void K_Matrix_Fitting_Update(Straight_Leg_t* My_Model)
{
    arm_status status = ARM_MATH_SUCCESS;

    Straight_Leg_Body_Param_Update(My_Model);

    float l0 = My_Model->Ex_leg_data->l0;
    float q  = My_Model->Ex_leg_data->bullet_q;

    float l0_2 = l0 * l0;
    float l0_3 = l0_2 * l0;

    float l0_coefficient_vector[K_FIT_COEFF_NUM];

    mat l0_Coefficient_Vector;

    l0_coefficient_vector[0] = 1.0f;
    l0_coefficient_vector[1] = l0;
    l0_coefficient_vector[2] = l0_2;
    l0_coefficient_vector[3] = l0_3;

    l0_coefficient_vector[4] = q;
    l0_coefficient_vector[5] = q * l0;
    l0_coefficient_vector[6] = q * l0_2;
    l0_coefficient_vector[7] = q * l0_3;

    Matrix_Init(&l0_Coefficient_Vector,
                K_FIT_COEFF_NUM,
                1,
                l0_coefficient_vector);

    // 计算K_Tw
    float K_Tw_coe[6];
    mat K_Tw_Vector;
    Matrix_Init(&K_Tw_Vector, 6, 1, K_Tw_coe);

    mat K_Tw;
    Matrix_Init(&K_Tw, 1, 6, &My_Model->K_info->K_coefficient[0][0]);

    status |= Matrix_Multiply(&My_Model->K_info->K_fit_Tw_mat,
                              &l0_Coefficient_Vector,
                              &K_Tw_Vector);

    status |= Matrix_Transpose(&K_Tw_Vector, &K_Tw);

    // 计算K_Tp
    float K_Tp_coe[6];
    mat K_Tp_Vector;
    Matrix_Init(&K_Tp_Vector, 6, 1, K_Tp_coe);

    mat K_Tp;
    Matrix_Init(&K_Tp, 1, 6, &My_Model->K_info->K_coefficient[1][0]);

    status |= Matrix_Multiply(&My_Model->K_info->K_fit_Tp_mat,
                              &l0_Coefficient_Vector,
                              &K_Tp_Vector);

    status |= Matrix_Transpose(&K_Tp_Vector, &K_Tp);

    (void)status;
}

// -------- Straight_Leg_Torque_Cal 相关函数实现 begin -------- //

static void Straight_Leg_LESO_Measurement_Build(
    Straight_Leg_t* My_Model,
    float y[MIMO_LESO_STATE_DIM])
{
    /*
     * MATLAB状态：
     * [theta, theta_dot, x, x_dot, phi, phi_dot]^T
     *
     * A、B、L是在(theta_eq, 0, 0, 0, phi_eq, 0)附近线性化，
     * 因此角度必须减去对应平衡点。x方向具有平移不变性，
     * s可直接使用当前累计位移。
     */
    y[0] = My_Model->info->thetal -
           My_Model->Ex_leg_data->model_thetal_eq;
    y[1] = My_Model->info->thetald1;
    y[2] = My_Model->info->s;
    y[3] = My_Model->info->sd1;
    y[4] = My_Model->info->thetab -
           My_Model->Ex_leg_data->model_thetab_eq;
    y[5] = My_Model->info->thetabd1;
}

/**
  * @brief  直腿状态矩阵和目标矩阵更新
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval None
  */
static void Straight_Leg_Xmat_update(Straight_Leg_t* My_Model)
{
    /*状态矩阵更新*/
    My_Model->X_info->X_state_mat_storage[X_s]         = My_Model->info->s;
    My_Model->X_info->X_state_mat_storage[X_sd1]       = My_Model->info->sd1;
    My_Model->X_info->X_state_mat_storage[X_thetal]    = My_Model->info->thetal;
    My_Model->X_info->X_state_mat_storage[X_thetald1]  = My_Model->info->thetald1;
    My_Model->X_info->X_state_mat_storage[X_thetab]    = My_Model->info->thetab;
    My_Model->X_info->X_state_mat_storage[X_thetabd1]  = My_Model->info->thetabd1;

    /*目标矩阵更新*/
    My_Model->X_info->X_target_mat_storage[X_s]        = My_Model->info->target_s;
    My_Model->X_info->X_target_mat_storage[X_sd1]      = My_Model->info->target_sd1;

    /*
     * 内部自动叠加当前弹丸数量和质心对应的静态平衡角。
     */
    My_Model->X_info->X_target_mat_storage[X_thetal] = My_Model->info->target_thetal + My_Model->Ex_leg_data->thetal_eq;
    My_Model->X_info->X_target_mat_storage[X_thetald1] = My_Model->info->target_thetald1;
    /*
     * 机体pitch目标通常仍然为0；
     * 这里保留thetab_eq接口，方便以后扩展。
     */
    My_Model->X_info->X_target_mat_storage[X_thetab] = My_Model->info->target_thetab + My_Model->Ex_leg_data->thetab_eq;
    My_Model->X_info->X_target_mat_storage[X_thetabd1] = My_Model->info->target_thetabd1;
}

/**
  * @brief  状态结构体误差更新,方便debug
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval None
  */
static void Straight_Leg_Err_State_update(Straight_Leg_t* My_Model)
{
    My_Model->info->s_err         = My_Model->X_info->X_err_mat_storage[X_s];
    My_Model->info->sd1_err       = My_Model->X_info->X_err_mat_storage[X_sd1];
    My_Model->info->thetal_err    = My_Model->X_info->X_err_mat_storage[X_thetal];
    My_Model->info->thetald1_err  = My_Model->X_info->X_err_mat_storage[X_thetald1];
    My_Model->info->thetab_err    = My_Model->X_info->X_err_mat_storage[X_thetab];
    My_Model->info->thetabd1_err  = My_Model->X_info->X_err_mat_storage[X_thetabd1];
}

// -------- Straight_Leg_Torque_Cal 相关函数实现 end -------- //

/**
  * @brief  获取结构体里的驱动轮力矩Tw，计算需要外部自己调用
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval Tw
  */
static float Get_LQR_Tw(Straight_Leg_t* My_Model)
{
    return My_Model->u->u_mat_storage[Tw];
}

/**
  * @brief  获取结构体里的关节力矩Tp，计算需要外部自己调用
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval Tp
  */
static float Get_LQR_Tp(Straight_Leg_t* My_Model)
{
    return My_Model->u->u_mat_storage[Tp];
}

/**
  * @brief  直腿相关矩阵初始化
  * @param  Straight_Leg_t* model 直腿结构体
  * @retval None
  */
static void Straight_Leg_Mat_Init(Straight_Leg_t* My_Model)
{
    /*初始化X部分的矩阵*/
    Matrix_Init(&My_Model->X_info->X_state_mat,
                6,
                1,
                My_Model->X_info->X_state_mat_storage);

    memset(My_Model->X_info->X_state_mat_storage,
           0,
           6 * sizeof_float);

    Matrix_Init(&My_Model->X_info->X_target_mat,
                6,
                1,
                My_Model->X_info->X_target_mat_storage);

    memset(My_Model->X_info->X_target_mat_storage,
           0,
           6 * sizeof_float);

    Matrix_Init(&My_Model->X_info->X_err_mat,
                6,
                1,
                My_Model->X_info->X_err_mat_storage);

    memset(My_Model->X_info->X_err_mat_storage,
           0,
           6 * sizeof_float);

    /*初始化K部分的矩阵*/
    Matrix_Init(&My_Model->K_info->K_mat,
                2,
                6,
                &My_Model->K_info->K_coefficient[0][0]);

    // K_fit_Tw_mat 指向 K_coefficient_fit 的第一组
    Matrix_Init(&My_Model->K_info->K_fit_Tw_mat,
                6,
                K_FIT_COEFF_NUM,
                &My_Model->K_info->K_coefficient_fit[0][0][0]);

    // K_fit_Tp_mat 指向 K_coefficient_fit 的第二组
    Matrix_Init(&My_Model->K_info->K_fit_Tp_mat,
                6,
                K_FIT_COEFF_NUM,
                &My_Model->K_info->K_coefficient_fit[1][0][0]);

    /*初始化u控制量矩阵*/
    Matrix_Init(&My_Model->u->u_mat,
                2,
                1,
                My_Model->u->u_mat_storage);

    memset(My_Model->u->u_mat_storage,
           0,
           2 * sizeof_float);

    /*初始化外部数据*/
    memset(My_Model->Ex_leg_data,
           0,
           sizeof(Ex_leg_data_t));
}
