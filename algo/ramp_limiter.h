#ifndef RAMP_LIMITER_H
#define RAMP_LIMITER_H
#include "mecanum_kinematics.h"

/** 限制平移加速度模长 (m/s²) 与独立角加速度 (rad/s²)。 */
void ramp_limit(chassis_velocity_t *current, chassis_velocity_t target,
                float accel_mps2, float angular_accel_rad_s2, float dt_s);
#endif
