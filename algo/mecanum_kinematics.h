#ifndef MECANUM_KINEMATICS_H
#define MECANUM_KINEMATICS_H

/* 俯视，x 向车头，y 向车左，逆时针角速度为正。
 *         +x 车头
 *      FL \     / FR
 * +y ←        X
 *      RL /     \ RR
 * 斜线为滚子轴投影。轮正转定义为驱动车体向前。
 */
enum { WHEEL_FL, WHEEL_FR, WHEEL_RL, WHEEL_RR, WHEEL_COUNT };

typedef struct {
    float vx_mps;
    float vy_mps;
    float wz_rad_s;
} chassis_velocity_t;

typedef struct {
    float radius_m;
    float half_length_m;
    float half_width_m;
    float max_wheel_rad_s;
} mecanum_config_t;

#define MECANUM_DEFAULT_CONFIG {0.024f, 0.056f, 0.084f, 42.0f}
#define MECANUM_RAD_PER_DEG (0.01745329252f)
#define MECANUM_RAD_PER_TURN (6.28318530718f)

/** 默认几何的逆解。轮速单位 rad/s，平移单位 m/s。 */
void mecanum_inverse_kinematics(float vx, float vy, float wz,
                                float wheel_rad_s[WHEEL_COUNT]);
/** 每台车独立配置轮径、几何、最大轮速；尺寸与上限均须为正。 */
void mecanum_inverse_configured(const mecanum_config_t *config,
                                chassis_velocity_t target,
                                float wheel_rad_s[WHEEL_COUNT]);
/** 由四轮角速度推算车体系速度，供里程计积分。 */
chassis_velocity_t mecanum_forward_kinematics(const mecanum_config_t *config,
                                              const float wheel_rad_s[4]);
#endif
