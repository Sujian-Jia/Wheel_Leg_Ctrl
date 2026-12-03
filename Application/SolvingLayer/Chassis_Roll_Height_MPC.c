#include "Chassis_Roll_Height_MPC.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define RH_MPC_EPS 1.0e-6f

static float rh_clampf(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static bool rh_is_finite(float value)
{
    return isfinite(value) != 0;
}

static void rh_zero_matrix(RH_MPC_t *mpc)
{
    memset(mpc->A, 0, sizeof(mpc->A));
    memset(mpc->B, 0, sizeof(mpc->B));
}

static bool rh_config_valid(const RH_MPC_Config_t *cfg)
{
    if (cfg == NULL) return false;
    if (cfg->control_period_s <= 0.0f || cfg->sample_time_s <= 0.0f) return false;
    if (cfg->call_divider == 0U) return false;
    if (cfg->horizon == 0U || cfg->horizon > RH_MPC_MAX_HORIZON) return false;
    if (cfg->solver_iterations == 0U) return false;
    if (cfg->supported_mass_kg <= RH_MPC_EPS) return false;
    if (cfg->half_track_m <= RH_MPC_EPS) return false;
    if (cfg->roll_inertia_kgm2 <= RH_MPC_EPS) return false;
    if (cfg->height_error_scale_m <= RH_MPC_EPS) return false;
    if (cfg->height_rate_scale_mps <= RH_MPC_EPS) return false;
    if (cfg->roll_error_scale_rad <= RH_MPC_EPS) return false;
    if (cfg->roll_rate_scale_radps <= RH_MPC_EPS) return false;
    if (cfg->diff_error_scale_m <= RH_MPC_EPS) return false;
    if (cfg->diff_rate_scale_mps <= RH_MPC_EPS) return false;
    if (cfg->common_force_scale_N <= RH_MPC_EPS) return false;
    if (cfg->diff_force_scale_N <= RH_MPC_EPS) return false;
    if (cfg->leg_length_min_m >= cfg->leg_length_max_m) return false;
    if (cfg->common_force_max_N <= 0.0f || cfg->diff_force_max_N <= 0.0f) return false;
    if (cfg->per_leg_feedback_force_max_N <= 0.0f) return false;
    return true;
}

void RH_MPC_Default_Config(RH_MPC_Config_t *cfg)
{
    if (cfg == NULL) return;
    memset(cfg, 0, sizeof(*cfg));

    /* Supply the platform parameters before RH_MPC_Init. */
}

static void rh_build_model(RH_MPC_t *mpc)
{
    const RH_MPC_Config_t *c = &mpc->cfg;
    const float dt = c->sample_time_s;

    const float gh = 2.0f / c->supported_mass_kg;
    const float gr = 2.0f * c->half_track_m / c->roll_inertia_kgm2;
    const float gd = c->diff_force_gain_mps2_per_N;

    rh_zero_matrix(mpc);

    /* 平均腿长通道 */
    mpc->A[0][0] = 1.0f;
    mpc->A[0][1] = dt * c->height_rate_scale_mps / c->height_error_scale_m;
    mpc->A[1][1] = rh_clampf(1.0f - dt * c->height_velocity_damping_1ps, 0.0f, 1.0f);
    mpc->B[1][0] = dt * gh * c->common_force_scale_N / c->height_rate_scale_mps;

    /* roll 通道 */
    mpc->A[2][2] = 1.0f;
    mpc->A[2][3] = dt * c->roll_rate_scale_radps / c->roll_error_scale_rad;
    mpc->A[3][3] = rh_clampf(1.0f - dt * c->roll_rate_damping_1ps, 0.0f, 1.0f);
    mpc->B[3][1] = dt * gr * c->diff_force_scale_N / c->roll_rate_scale_radps;

    /* 差动腿长通道。与 roll 共用同一个差动力输入。 */
    mpc->A[4][4] = 1.0f;
    mpc->A[4][5] = dt * c->diff_rate_scale_mps / c->diff_error_scale_m;
    mpc->A[5][5] = rh_clampf(1.0f - dt * c->diff_velocity_damping_1ps, 0.0f, 1.0f);
    mpc->B[5][1] = dt * gd * c->diff_force_scale_N / c->diff_rate_scale_mps;
}

bool RH_MPC_Init(RH_MPC_t *mpc, const RH_MPC_Config_t *cfg)
{
    if (mpc == NULL || !rh_config_valid(cfg)) return false;

    memset(mpc, 0, sizeof(*mpc));
    mpc->cfg = *cfg;
    mpc->solver_step_size = rh_clampf(cfg->initial_step_size,
                                     cfg->min_step_size,
                                     cfg->max_step_size);
    rh_build_model(mpc);
    mpc->initialized = true;
    return true;
}

void RH_MPC_Reset(RH_MPC_t *mpc, float roll_rad)
{
    if (mpc == NULL) return;

    memset(mpc->x, 0, sizeof(mpc->x));
    memset(mpc->lambda, 0, sizeof(mpc->lambda));
    memset(mpc->u, 0, sizeof(mpc->u));
    memset(mpc->u_trial, 0, sizeof(mpc->u_trial));
    memset(mpc->grad, 0, sizeof(mpc->grad));
    memset(mpc->previous_applied_u, 0, sizeof(mpc->previous_applied_u));

    mpc->held_force_right_N = 0.0f;
    mpc->held_force_left_N = 0.0f;
    mpc->last_roll_rad = roll_rad;
    mpc->filtered_roll_rate_radps = 0.0f;
    mpc->divider_count = 0U;
    mpc->was_enabled = false;
    mpc->roll_estimator_initialized = true;
    mpc->last_cost = 0.0f;
    mpc->solver_step_size = rh_clampf(mpc->cfg.initial_step_size,
                                     mpc->cfg.min_step_size,
                                     mpc->cfg.max_step_size);
}

static float rh_update_roll_rate(RH_MPC_t *mpc, const RH_MPC_Input_t *input)
{
    if (input->roll_rate_valid && rh_is_finite(input->roll_rate_radps))
    {
        mpc->last_roll_rad = input->roll_rad;
        mpc->roll_estimator_initialized = true;
        mpc->filtered_roll_rate_radps = input->roll_rate_radps;
        return input->roll_rate_radps;
    }

    if (!mpc->roll_estimator_initialized)
    {
        mpc->last_roll_rad = input->roll_rad;
        mpc->filtered_roll_rate_radps = 0.0f;
        mpc->roll_estimator_initialized = true;
        return 0.0f;
    }

    const float dt = mpc->cfg.control_period_s;
    const float raw_rate = (input->roll_rad - mpc->last_roll_rad) / dt;
    mpc->last_roll_rad = input->roll_rad;

    const float two_pi = 6.2831853071795864769f;
    const float cutoff = fmaxf(mpc->cfg.roll_rate_lpf_hz, 0.1f);
    const float rc = 1.0f / (two_pi * cutoff);
    const float alpha = dt / (rc + dt);

    mpc->filtered_roll_rate_radps += alpha * (raw_rate - mpc->filtered_roll_rate_radps);
    return mpc->filtered_roll_rate_radps;
}

static void rh_make_state(const RH_MPC_t *mpc,
                          const RH_MPC_Input_t *input,
                          float roll_rate,
                          float state[RH_MPC_NX],
                          float *height_ref,
                          float *diff_ref)
{
    const RH_MPC_Config_t *c = &mpc->cfg;

    const float height = 0.5f * (input->leg_length_left_m + input->leg_length_right_m);
    const float height_rate = 0.5f * (input->leg_speed_left_mps + input->leg_speed_right_mps);
    const float target_height = 0.5f * (input->target_leg_length_left_m + input->target_leg_length_right_m);

    const float diff = 0.5f * (input->leg_length_left_m - input->leg_length_right_m);
    const float diff_rate = 0.5f * (input->leg_speed_left_mps - input->leg_speed_right_mps);
    const float target_diff = 0.5f * (input->target_leg_length_left_m - input->target_leg_length_right_m);

    state[0] = (height - target_height) / c->height_error_scale_m;
    state[1] = height_rate / c->height_rate_scale_mps;
    state[2] = (input->roll_rad - input->target_roll_rad) / c->roll_error_scale_rad;
    state[3] = roll_rate / c->roll_rate_scale_radps;
    state[4] = (diff - target_diff) / c->diff_error_scale_m;
    state[5] = diff_rate / c->diff_rate_scale_mps;

    *height_ref = target_height;
    *diff_ref = target_diff;
}

static void rh_state_cost_gradient(const RH_MPC_t *mpc,
                                   const float state[RH_MPC_NX],
                                   const float weights[RH_MPC_NX],
                                   float height_ref,
                                   float diff_ref,
                                   float *cost,
                                   float gradient[RH_MPC_NX])
{
    const RH_MPC_Config_t *c = &mpc->cfg;
    uint8_t i;

    *cost = 0.0f;
    for (i = 0U; i < RH_MPC_NX; ++i)
    {
        *cost += weights[i] * state[i] * state[i];
        gradient[i] = 2.0f * weights[i] * state[i];
    }

    /* 预测腿长软约束：l_left = h + delta, l_right = h - delta */
    const float h = height_ref + c->height_error_scale_m * state[0];
    const float d = diff_ref + c->diff_error_scale_m * state[4];
    const float leg_left = h + d;
    const float leg_right = h - d;
    const float lower = c->leg_length_min_m + c->leg_limit_soft_margin_m;
    const float upper = c->leg_length_max_m - c->leg_limit_soft_margin_m;
    const float margin = fmaxf(c->leg_limit_soft_margin_m, 0.001f);
    const float inv_margin_sq = 1.0f / (margin * margin);

    float dcost_dleft = 0.0f;
    float dcost_dright = 0.0f;

    if (leg_left < lower)
    {
        const float v = leg_left - lower;
        *cost += c->leg_limit_soft_weight * v * v * inv_margin_sq;
        dcost_dleft = 2.0f * c->leg_limit_soft_weight * v * inv_margin_sq;
    }
    else if (leg_left > upper)
    {
        const float v = leg_left - upper;
        *cost += c->leg_limit_soft_weight * v * v * inv_margin_sq;
        dcost_dleft = 2.0f * c->leg_limit_soft_weight * v * inv_margin_sq;
    }

    if (leg_right < lower)
    {
        const float v = leg_right - lower;
        *cost += c->leg_limit_soft_weight * v * v * inv_margin_sq;
        dcost_dright = 2.0f * c->leg_limit_soft_weight * v * inv_margin_sq;
    }
    else if (leg_right > upper)
    {
        const float v = leg_right - upper;
        *cost += c->leg_limit_soft_weight * v * v * inv_margin_sq;
        dcost_dright = 2.0f * c->leg_limit_soft_weight * v * inv_margin_sq;
    }

    gradient[0] += c->height_error_scale_m * (dcost_dleft + dcost_dright);
    gradient[4] += c->diff_error_scale_m * (dcost_dleft - dcost_dright);
}

static void rh_rollout(RH_MPC_t *mpc,
                       const float x0[RH_MPC_NX],
                       const float u_seq[RH_MPC_MAX_HORIZON][RH_MPC_NU])
{
    const uint8_t N = mpc->cfg.horizon;
    uint8_t i, j, k;

    memcpy(mpc->x[0], x0, RH_MPC_NX * sizeof(float));

    for (k = 0U; k < N; ++k)
    {
        for (i = 0U; i < RH_MPC_NX; ++i)
        {
            float value = 0.0f;
            for (j = 0U; j < RH_MPC_NX; ++j)
                value += mpc->A[i][j] * mpc->x[k][j];
            for (j = 0U; j < RH_MPC_NU; ++j)
                value += mpc->B[i][j] * u_seq[k][j];
            mpc->x[k + 1U][i] = value;
        }
    }
}

static float rh_cost_only(RH_MPC_t *mpc,
                          const float x0[RH_MPC_NX],
                          const float u_seq[RH_MPC_MAX_HORIZON][RH_MPC_NU],
                          const float u_reference[RH_MPC_NU],
                          float height_ref,
                          float diff_ref)
{
    const uint8_t N = mpc->cfg.horizon;
    float cost = 0.0f;
    float state_cost;
    float dummy_gradient[RH_MPC_NX];
    uint8_t i, k;

    rh_rollout(mpc, x0, u_seq);

    for (k = 0U; k < N; ++k)
    {
        rh_state_cost_gradient(mpc, mpc->x[k], mpc->cfg.Q,
                               height_ref, diff_ref,
                               &state_cost, dummy_gradient);
        cost += state_cost;

        for (i = 0U; i < RH_MPC_NU; ++i)
        {
            const float du_ref = u_seq[k][i] - u_reference[i];
            const float previous = (k == 0U) ? mpc->previous_applied_u[i] : u_seq[k - 1U][i];
            const float slew = u_seq[k][i] - previous;
            cost += mpc->cfg.R[i] * du_ref * du_ref;
            cost += mpc->cfg.Rd[i] * slew * slew;
        }
    }

    rh_state_cost_gradient(mpc, mpc->x[N], mpc->cfg.Qf,
                           height_ref, diff_ref,
                           &state_cost, dummy_gradient);
    return cost + state_cost;
}

static float rh_cost_and_gradient(RH_MPC_t *mpc,
                                  const float x0[RH_MPC_NX],
                                  const float u_reference[RH_MPC_NU],
                                  float height_ref,
                                  float diff_ref)
{
    const uint8_t N = mpc->cfg.horizon;
    float cost = 0.0f;
    float state_cost;
    float state_gradient[RH_MPC_NX];
    uint8_t i, j;
    int k;

    rh_rollout(mpc, x0, mpc->u);

    for (k = 0; k < (int)N; ++k)
    {
        rh_state_cost_gradient(mpc, mpc->x[k], mpc->cfg.Q,
                               height_ref, diff_ref,
                               &state_cost, state_gradient);
        cost += state_cost;

        for (i = 0U; i < RH_MPC_NU; ++i)
        {
            const float du_ref = mpc->u[k][i] - u_reference[i];
            const float previous = (k == 0) ? mpc->previous_applied_u[i] : mpc->u[k - 1][i];
            const float slew = mpc->u[k][i] - previous;
            cost += mpc->cfg.R[i] * du_ref * du_ref;
            cost += mpc->cfg.Rd[i] * slew * slew;
        }
    }

    rh_state_cost_gradient(mpc, mpc->x[N], mpc->cfg.Qf,
                           height_ref, diff_ref,
                           &state_cost, state_gradient);
    cost += state_cost;
    memcpy(mpc->lambda[N], state_gradient, sizeof(state_gradient));

    for (k = (int)N - 1; k >= 0; --k)
    {
        rh_state_cost_gradient(mpc, mpc->x[k], mpc->cfg.Q,
                               height_ref, diff_ref,
                               &state_cost, state_gradient);

        for (i = 0U; i < RH_MPC_NU; ++i)
        {
            float g = 2.0f * mpc->cfg.R[i] * (mpc->u[k][i] - u_reference[i]);
            const float previous = (k == 0) ? mpc->previous_applied_u[i] : mpc->u[k - 1][i];
            g += 2.0f * mpc->cfg.Rd[i] * (mpc->u[k][i] - previous);

            if (k < (int)N - 1)
                g -= 2.0f * mpc->cfg.Rd[i] * (mpc->u[k + 1][i] - mpc->u[k][i]);

            for (j = 0U; j < RH_MPC_NX; ++j)
                g += mpc->B[j][i] * mpc->lambda[k + 1][j];

            mpc->grad[k][i] = g;
        }

        for (i = 0U; i < RH_MPC_NX; ++i)
        {
            float value = state_gradient[i];
            for (j = 0U; j < RH_MPC_NX; ++j)
                value += mpc->A[j][i] * mpc->lambda[k + 1][j];
            mpc->lambda[k][i] = value;
        }
    }

    return cost;
}

static void rh_project_sequence(const RH_MPC_t *mpc,
                                float sequence[RH_MPC_MAX_HORIZON][RH_MPC_NU])
{
    const RH_MPC_Config_t *c = &mpc->cfg;
    const uint8_t N = c->horizon;
    const float limits[RH_MPC_NU] = {
        c->common_force_max_N / c->common_force_scale_N,
        c->diff_force_max_N / c->diff_force_scale_N
    };
    const float slew_limits[RH_MPC_NU] = {
        c->common_force_slew_N_per_step / c->common_force_scale_N,
        c->diff_force_slew_N_per_step / c->diff_force_scale_N
    };
    uint8_t i, k;

    for (k = 0U; k < N; ++k)
    {
        for (i = 0U; i < RH_MPC_NU; ++i)
        {
            const float previous = (k == 0U) ? mpc->previous_applied_u[i] : sequence[k - 1U][i];
            const float low_slew = previous - slew_limits[i];
            const float high_slew = previous + slew_limits[i];
            sequence[k][i] = rh_clampf(sequence[k][i], low_slew, high_slew);
            sequence[k][i] = rh_clampf(sequence[k][i], -limits[i], limits[i]);
        }
    }
}

static void rh_warm_start_shift(RH_MPC_t *mpc)
{
    const uint8_t N = mpc->cfg.horizon;
    uint8_t i, k;

    if (N <= 1U) return;

    for (k = 0U; k < N - 1U; ++k)
        for (i = 0U; i < RH_MPC_NU; ++i)
            mpc->u[k][i] = mpc->u[k + 1U][i];

    for (i = 0U; i < RH_MPC_NU; ++i)
        mpc->u[N - 1U][i] = mpc->u[N - 2U][i];
}

static bool rh_solve(RH_MPC_t *mpc,
                     const float x0[RH_MPC_NX],
                     const float u_reference[RH_MPC_NU],
                     float height_ref,
                     float diff_ref)
{
    const uint8_t N = mpc->cfg.horizon;
    uint8_t iter, i, k;

    rh_warm_start_shift(mpc);
    rh_project_sequence(mpc, mpc->u);

    float current_cost = rh_cost_only(mpc, x0, mpc->u, u_reference, height_ref, diff_ref);
    if (!rh_is_finite(current_cost)) return false;

    for (iter = 0U; iter < mpc->cfg.solver_iterations; ++iter)
    {
        (void)rh_cost_and_gradient(mpc, x0, u_reference, height_ref, diff_ref);

        float alpha = mpc->solver_step_size;
        bool accepted = false;
        uint8_t backtrack;

        for (backtrack = 0U; backtrack < 5U; ++backtrack)
        {
            for (k = 0U; k < N; ++k)
                for (i = 0U; i < RH_MPC_NU; ++i)
                    mpc->u_trial[k][i] = mpc->u[k][i] - alpha * mpc->grad[k][i];

            rh_project_sequence(mpc, mpc->u_trial);
            const float trial_cost = rh_cost_only(mpc, x0, mpc->u_trial,
                                                  u_reference, height_ref, diff_ref);

            if (rh_is_finite(trial_cost) && trial_cost <= current_cost)
            {
                memcpy(mpc->u, mpc->u_trial, sizeof(mpc->u));
                current_cost = trial_cost;
                mpc->solver_step_size = rh_clampf(alpha * 1.08f,
                                                  mpc->cfg.min_step_size,
                                                  mpc->cfg.max_step_size);
                accepted = true;
                break;
            }

            alpha *= 0.5f;
        }

        if (!accepted)
        {
            mpc->solver_step_size = rh_clampf(alpha,
                                              mpc->cfg.min_step_size,
                                              mpc->cfg.max_step_size);
            break;
        }
    }

    mpc->last_cost = current_cost;
    return true;
}

static void rh_make_output(RH_MPC_t *mpc, RH_MPC_Output_t *output)
{
    float common_N = mpc->u[0][0] * mpc->cfg.common_force_scale_N;
    float diff_N = mpc->u[0][1] * mpc->cfg.diff_force_scale_N;
    float right_N = common_N - diff_N;
    float left_N = common_N + diff_N;

    const float max_abs = fmaxf(fabsf(right_N), fabsf(left_N));
    if (max_abs > mpc->cfg.per_leg_feedback_force_max_N)
    {
        const float scale = mpc->cfg.per_leg_feedback_force_max_N / max_abs;
        common_N *= scale;
        diff_N *= scale;
        right_N *= scale;
        left_N *= scale;
    }

    mpc->held_force_right_N = right_N;
    mpc->held_force_left_N = left_N;
    mpc->previous_applied_u[0] = common_N / mpc->cfg.common_force_scale_N;
    mpc->previous_applied_u[1] = diff_N / mpc->cfg.diff_force_scale_N;

    output->valid = true;
    output->common_force_feedback_N = common_N;
    output->diff_force_feedback_N = diff_N;
    output->right_force_feedback_N = right_N;
    output->left_force_feedback_N = left_N;
    output->estimated_roll_rate_radps = mpc->filtered_roll_rate_radps;
    output->cost = mpc->last_cost;
}

bool RH_MPC_Update(RH_MPC_t *mpc,
                   const RH_MPC_Input_t *input,
                   RH_MPC_Output_t *output)
{
    if (mpc == NULL || input == NULL || output == NULL || !mpc->initialized)
        return false;

    memset(output, 0, sizeof(*output));

    if (!rh_is_finite(input->leg_length_right_m) ||
        !rh_is_finite(input->leg_length_left_m) ||
        !rh_is_finite(input->leg_speed_right_mps) ||
        !rh_is_finite(input->leg_speed_left_mps) ||
        !rh_is_finite(input->target_leg_length_right_m) ||
        !rh_is_finite(input->target_leg_length_left_m) ||
        !rh_is_finite(input->roll_rad) ||
        !rh_is_finite(input->target_roll_rad) ||
        !rh_is_finite(input->pitch_rate_radps))
    {
        RH_MPC_Reset(mpc, 0.0f);
        return false;
    }

    const float roll_rate = rh_update_roll_rate(mpc, input);

    if (!input->enable)
    {
        if (mpc->was_enabled)
            RH_MPC_Reset(mpc, input->roll_rad);
        return false;
    }

    if (!mpc->was_enabled)
    {
        RH_MPC_Reset(mpc, input->roll_rad);
        mpc->was_enabled = true;
    }

    mpc->divider_count++;
    if (mpc->divider_count < mpc->cfg.call_divider)
    {
        output->valid = true;
        output->right_force_feedback_N = mpc->held_force_right_N;
        output->left_force_feedback_N = mpc->held_force_left_N;
        output->common_force_feedback_N = 0.5f * (mpc->held_force_left_N + mpc->held_force_right_N);
        output->diff_force_feedback_N = 0.5f * (mpc->held_force_left_N - mpc->held_force_right_N);
        output->estimated_roll_rate_radps = roll_rate;
        output->cost = mpc->last_cost;
        return true;
    }
    mpc->divider_count = 0U;

    float x0[RH_MPC_NX];
    float height_ref;
    float diff_ref;
    rh_make_state(mpc, input, roll_rate, x0, &height_ref, &diff_ref);

    const float pitch_ff_N = rh_clampf(
        mpc->cfg.pitch_rate_to_diff_force_N_per_radps * input->pitch_rate_radps,
        -mpc->cfg.pitch_rate_ff_limit_N,
        mpc->cfg.pitch_rate_ff_limit_N);

    const float u_reference[RH_MPC_NU] = {
        0.0f,
        pitch_ff_N / mpc->cfg.diff_force_scale_N
    };

    if (!rh_solve(mpc, x0, u_reference, height_ref, diff_ref))
    {
        RH_MPC_Reset(mpc, input->roll_rad);
        return false;
    }

    rh_make_output(mpc, output);
    return true;
}
