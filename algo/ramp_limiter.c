#include "ramp_limiter.h"
#include <math.h>

void ramp_limit(chassis_velocity_t *current, chassis_velocity_t target,
                float accel_mps2, float angular_accel_rad_s2, float dt_s)
{
    const float delta_x = target.vx_mps - current->vx_mps;
    const float delta_y = target.vy_mps - current->vy_mps;
    const float distance = hypotf(delta_x, delta_y);
    const float linear_step = accel_mps2 * dt_s;
    const float turn_step = angular_accel_rad_s2 * dt_s;
    const float delta_turn = target.wz_rad_s - current->wz_rad_s;
    float scale = 1.0f;
    /* 每拍最多改变 a·dt；按速度差的方向逼近，斜走也不超限。 */
    if (distance > linear_step) {
        scale = linear_step / distance;
    }
    current->vx_mps += scale * delta_x;
    current->vy_mps += scale * delta_y;
    current->wz_rad_s += fminf(turn_step, fmaxf(-turn_step, delta_turn));
}
