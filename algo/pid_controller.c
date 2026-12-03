#include "pid_controller.h"
#include <math.h>

void pid_inc_reset(speed_pi_t *controller)
{
    controller->accumulated_output = 0.0f;
    controller->previous_error = 0.0f;
}

float pid_inc_update(speed_pi_t *controller, float target_rad_s,
                     float measured_rad_s, float dt_s)
{
    const float error = target_rad_s - measured_rad_s;
    const float delta = controller->kp * (error - controller->previous_error)
                      + controller->ki * error * dt_s;
    const float limit = controller->output_limit - controller->dead_zone;
    float drive;
    /* 增大 kp 加快瞬态；增大 ki 消除稳态误差，过大易振荡。 */
    drive = fminf(limit, fmaxf(-limit, controller->accumulated_output + delta));
    controller->accumulated_output = drive;
    controller->previous_error = error;
    /* 预留驱动死区的空间，累计值在饱和时不会继续增长。 */
    if (drive == 0.0f) {
        return 0.0f;
    }
    return drive + copysignf(controller->dead_zone, drive);
}

float wrap_angle_deg(float angle_deg)
{
    float wrapped = fmodf(angle_deg, 360.0f);
    if (wrapped >= 180.0f) {
        wrapped -= 360.0f;
    } else if (wrapped < -180.0f) {
        wrapped += 360.0f;
    }
    return wrapped;
}

float pid_heading_update(const heading_pd_t *controller, float target_deg,
                         float yaw_deg, float gyro_z_dps)
{
    const float error_deg = wrap_angle_deg(target_deg - yaw_deg);
    /* 陀螺直接提供微分阻尼，增大 kd 可减轻回正过冲。 */
    const float turn = controller->kp_rad_s_per_deg * error_deg
                     - controller->kd_rad_s_per_dps * gyro_z_dps;
    return fminf(controller->limit_rad_s, fmaxf(-controller->limit_rad_s,
                                                turn));
}
