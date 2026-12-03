#ifndef CHASSIS_ROLL_HEIGHT_MPC_H
#define CHASSIS_ROLL_HEIGHT_MPC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ROLL_HEIGHT_MPC_ENABLE
#define ROLL_HEIGHT_MPC_ENABLE 0
#endif

#define RH_MPC_NX          6U
#define RH_MPC_NU          2U
#define RH_MPC_MAX_HORIZON 20U

/*
 * 状态（全部在控制器内部归一化）：
 * x = [平均腿长误差, 平均腿长速度, roll误差, roll角速度,
 *      差动腿长误差, 差动腿长速度]
 *
 * 定义：
 * h     = 0.5 * (l_left + l_right)
 * delta = 0.5 * (l_left - l_right)
 *
 * 输入：
 * u_common：左右腿同向反馈力
 * u_diff：左腿加、右腿减的差动力
 * F_left_fb  = u_common + u_diff
 * F_right_fb = u_common - u_diff
 */

typedef struct
{
    /* 调度 */
    float control_period_s; /* Chassis_Torque_Cal 的周期 */
    float sample_time_s;    /* MPC 离散模型周期 */
    uint16_t call_divider;  /* control_period_s * call_divider = sample_time_s */
    uint8_t horizon;        /* 预测步数，最大 RH_MPC_MAX_HORIZON */
    uint8_t solver_iterations;

    /* 低阶物理模型。roll_inertia 必须尽量用 CAD/摆振辨识值替换。 */
    float supported_mass_kg;
    float half_track_m;
    float roll_inertia_kgm2;
    float height_velocity_damping_1ps;
    float roll_rate_damping_1ps;
    float diff_velocity_damping_1ps;
    float diff_force_gain_mps2_per_N;

    /* 归一化尺度；让 Q/R 调参处于 0.01~100 的正常量级。 */
    float height_error_scale_m;
    float height_rate_scale_mps;
    float roll_error_scale_rad;
    float roll_rate_scale_radps;
    float diff_error_scale_m;
    float diff_rate_scale_mps;
    float common_force_scale_N;
    float diff_force_scale_N;

    /* 对角代价：Q、Qf 对状态，R 对输入，Rd 对输入变化率。 */
    float Q[RH_MPC_NX];
    float Qf[RH_MPC_NX];
    float R[RH_MPC_NU];
    float Rd[RH_MPC_NU];

    /* 约束 */
    float leg_length_min_m;
    float leg_length_max_m;
    float leg_limit_soft_margin_m;
    float leg_limit_soft_weight;
    float common_force_max_N;
    float diff_force_max_N;
    float per_leg_feedback_force_max_N;
    float common_force_slew_N_per_step;
    float diff_force_slew_N_per_step;

    /* 求解器 */
    float initial_step_size;
    float min_step_size;
    float max_step_size;

    /* 状态估计 */
    float roll_rate_lpf_hz;

    float pitch_rate_to_diff_force_N_per_radps;
    float pitch_rate_ff_limit_N;

} RH_MPC_Config_t;

typedef struct
{
    bool enable;

    float leg_length_right_m;
    float leg_length_left_m;
    float leg_speed_right_mps;
    float leg_speed_left_mps;

    float target_leg_length_right_m;
    float target_leg_length_left_m;

    float roll_rad;
    float target_roll_rad;

    bool roll_rate_valid;
    float roll_rate_radps;

    float pitch_rate_radps;
} RH_MPC_Input_t;

typedef struct
{
    bool valid;
    float common_force_feedback_N;
    float diff_force_feedback_N;
    float right_force_feedback_N;
    float left_force_feedback_N;
    float estimated_roll_rate_radps;
    float cost;
} RH_MPC_Output_t;

typedef struct
{
    RH_MPC_Config_t cfg;

    float A[RH_MPC_NX][RH_MPC_NX];
    float B[RH_MPC_NX][RH_MPC_NU];

    float x[RH_MPC_MAX_HORIZON + 1U][RH_MPC_NX];
    float lambda[RH_MPC_MAX_HORIZON + 1U][RH_MPC_NX];
    float u[RH_MPC_MAX_HORIZON][RH_MPC_NU];
    float u_trial[RH_MPC_MAX_HORIZON][RH_MPC_NU];
    float grad[RH_MPC_MAX_HORIZON][RH_MPC_NU];

    float previous_applied_u[RH_MPC_NU];
    float held_force_right_N;
    float held_force_left_N;

    float last_roll_rad;
    float filtered_roll_rate_radps;
    float solver_step_size;
    float last_cost;

    uint16_t divider_count;
    bool initialized;
    bool was_enabled;
    bool roll_estimator_initialized;
} RH_MPC_t;

void RH_MPC_Default_Config(RH_MPC_Config_t *cfg);
bool RH_MPC_Init(RH_MPC_t *mpc, const RH_MPC_Config_t *cfg);
void RH_MPC_Reset(RH_MPC_t *mpc, float roll_rad);
bool RH_MPC_Update(RH_MPC_t *mpc,
                   const RH_MPC_Input_t *input,
                   RH_MPC_Output_t *output);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_ROLL_HEIGHT_MPC_H */
