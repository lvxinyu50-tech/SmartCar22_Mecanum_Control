#include "motor_plant.h"
#include "pid_controller.h"
#include <math.h>

#define PLANT_DT_S 0.010f
#define PLANT_COUNTS_PER_TURN 4096.0f
#define PLANT_BIAS_DPS 0.83f

void motor_plant_init(motor_plant_t *plant)
{
    *plant = (motor_plant_t){0};
    plant->noise_seed = 23017U;
    plant->gyro_raw_dps = PLANT_BIAS_DPS;
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        plant->counter[i] = 65528U;
    }
}

void motor_plant_impulse(motor_plant_t *plant, float impulse_nm_s)
{
    /* J·Δω = 角冲量；假定底盘绕 Z 轴转动惯量为 0.018 kg·m²。 */
    plant->external_rad_s += impulse_nm_s / 0.018f;
}

static float noise_sample(motor_plant_t *plant)
{
    /* 可复现的均匀白噪声，范围约 ±0.06 deg/s。 */
    plant->noise_seed = 1664525U * plant->noise_seed + 1013904223U;
    return ((float)(plant->noise_seed >> 8) / 16777216.0f - 0.5f) * 0.12f;
}

void motor_plant_step(motor_plant_t *plant)
{
    static const float gain_rad_s[] = {47.0f, 46.2f, 47.8f, 46.9f};
    static const float tau_s[] = {0.085f, 0.094f, 0.080f, 0.090f};
    static const float dead_zone[] = {0.055f, 0.060f, 0.051f, 0.057f};
    const mecanum_config_t mechanics = {0.024f, 0.056f, 0.084f, 0.0f};
    float interval_speed[WHEEL_COUNT];
    float turn_deg;
    float mid_rad;
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        const float duty = plant->duty[i];
        const float effective = fmaxf(0.0f, fabsf(duty) - dead_zone[i]);
        const float steady_rad_s = copysignf(effective * gain_rad_s[i], duty);
        const float initial = plant->wheel_rad_s[i];
        const float decay = expf(-PLANT_DT_S / tau_s[i]);
        int32_t whole_ticks;
        /* 一阶电机的指数响应；区间平均轮速用于位移和编码器积分。 */
        plant->wheel_rad_s[i] = steady_rad_s + (initial - steady_rad_s) * decay;
        interval_speed[i] = steady_rad_s + (initial - steady_rad_s)
                          * (tau_s[i] / PLANT_DT_S) * (1.0f - decay);
        plant->fractional_ticks[i] += interval_speed[i] * PLANT_DT_S
                                   * PLANT_COUNTS_PER_TURN / MECANUM_RAD_PER_TURN;
        whole_ticks = (int32_t)plant->fractional_ticks[i];
        plant->fractional_ticks[i] -= (float)whole_ticks;
        plant->counter[i] = (uint16_t)((int32_t)plant->counter[i] + whole_ticks);
    }
    plant->actual = mecanum_forward_kinematics(&mechanics, interval_speed);
    /* 横向损失 1.8%，纵向行驶附带轻微横漂，控制器看不到这两项。 */
    plant->actual.vy_mps = 0.982f * plant->actual.vy_mps
                         + 0.003f * plant->actual.vx_mps;
    plant->actual.wz_rad_s += plant->external_rad_s;
    plant->external_rad_s *= expf(-PLANT_DT_S / 0.12f);
    turn_deg = plant->actual.wz_rad_s * PLANT_DT_S / MECANUM_RAD_PER_DEG;
    mid_rad = (plant->yaw_deg + 0.5f * turn_deg) * MECANUM_RAD_PER_DEG;
    plant->x_m += (cosf(mid_rad) * plant->actual.vx_mps
                 - sinf(mid_rad) * plant->actual.vy_mps) * PLANT_DT_S;
    plant->y_m += (sinf(mid_rad) * plant->actual.vx_mps
                 + cosf(mid_rad) * plant->actual.vy_mps) * PLANT_DT_S;
    plant->yaw_deg = wrap_angle_deg(plant->yaw_deg + turn_deg);
    plant->gyro_raw_dps = plant->actual.wz_rad_s / MECANUM_RAD_PER_DEG
                        + PLANT_BIAS_DPS + noise_sample(plant);
    plant->clock_ms += 10U;
}
