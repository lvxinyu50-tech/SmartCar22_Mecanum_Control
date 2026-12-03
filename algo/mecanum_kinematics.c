#include "mecanum_kinematics.h"
#include <math.h>

void mecanum_inverse_configured(const mecanum_config_t *config,
                                chassis_velocity_t target,
                                float wheel_rad_s[WHEEL_COUNT])
{
    const float turn_mps = (config->half_length_m + config->half_width_m)
                         * target.wz_rad_s;
    float peak_rad_s = 0.0f;
    /* 车体旋转在各轮处的切向分量等于力臂乘角速度，单位 m/s。 */
    wheel_rad_s[WHEEL_FL] = target.vx_mps - target.vy_mps - turn_mps;
    wheel_rad_s[WHEEL_FR] = target.vx_mps + target.vy_mps + turn_mps;
    wheel_rad_s[WHEEL_RL] = target.vx_mps + target.vy_mps - turn_mps;
    wheel_rad_s[WHEEL_RR] = target.vx_mps - target.vy_mps + turn_mps;
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        wheel_rad_s[i] /= config->radius_m;
        peak_rad_s = fmaxf(peak_rad_s, fabsf(wheel_rad_s[i]));
    }
    if (peak_rad_s > config->max_wheel_rad_s) {
        /* 同一个比例保留平移方向，以及平移与自转的速度比例。 */
        const float scale = config->max_wheel_rad_s / peak_rad_s;
        for (int i = 0; i < WHEEL_COUNT; ++i) {
            wheel_rad_s[i] *= scale;
        }
    }
}

void mecanum_inverse_kinematics(float vx, float vy, float wz,
                                float wheel_rad_s[WHEEL_COUNT])
{
    const mecanum_config_t config = MECANUM_DEFAULT_CONFIG;
    const chassis_velocity_t target = {vx, vy, wz};
    mecanum_inverse_configured(&config, target, wheel_rad_s);
}

chassis_velocity_t mecanum_forward_kinematics(const mecanum_config_t *config,
                                              const float wheel_rad_s[4])
{
    const float front_left = wheel_rad_s[WHEEL_FL];
    const float front_right = wheel_rad_s[WHEEL_FR];
    const float rear_left = wheel_rad_s[WHEEL_RL];
    const float rear_right = wheel_rad_s[WHEEL_RR];
    const float quarter_radius = config->radius_m * 0.25f;
    chassis_velocity_t result;

    /* 四轮相加提取纵向，共同项经符号抵消后分别得到横向和旋转。 */
    result.vx_mps = quarter_radius *
        (front_left + front_right + rear_left + rear_right);
    result.vy_mps = quarter_radius *
        (-front_left + front_right + rear_left - rear_right);
    result.wz_rad_s = quarter_radius *
        (-front_left + front_right - rear_left + rear_right) /
        (config->half_length_m + config->half_width_m);
    return result;
}
