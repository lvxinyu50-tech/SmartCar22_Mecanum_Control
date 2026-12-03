#ifndef MOTOR_PLANT_H
#define MOTOR_PLANT_H
#include "mecanum_kinematics.h"
#include <stdint.h>

typedef struct {
    float wheel_rad_s[4];
    float duty[4];
    uint16_t counter[4];
    float fractional_ticks[4];
    chassis_velocity_t actual;
    float yaw_deg;
    float x_m;
    float y_m;
    float external_rad_s;
    float gyro_raw_dps;
    uint32_t noise_seed;
    uint32_t clock_ms;
} motor_plant_t;

/** 固定种子便于重放。传感器物理参数独立于控制器的标定参数。 */
void motor_plant_init(motor_plant_t *plant);
/** 瞬时角冲量 N·m·s；通过惯量和阻尼改变陀螺可观测的真实角速度。 */
void motor_plant_impulse(motor_plant_t *plant, float impulse_nm_s);
/** 在上一拍占空比作用下推进一个 10 ms 物理区间。 */
void motor_plant_step(motor_plant_t *plant);
#endif
