#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

typedef struct {
    float kp;
    float ki;
    float output_limit;
    float dead_zone;
    float accumulated_output; /* 增量 PI 累计的总输出，含比例作用。 */
    float previous_error;
} speed_pi_t;

typedef struct {
    float kp_rad_s_per_deg;
    float kd_rad_s_per_dps;
    float limit_rad_s;
} heading_pd_t;

/** 只清除动态记忆，保留调参结果。 */
void pid_inc_reset(speed_pi_t *controller);
/** 输入轴端 rad/s，输出归一化有符号占空比。 */
float pid_inc_update(speed_pi_t *controller, float target_rad_s,
                     float measured_rad_s, float dt_s);
/** 角差折返到 [-180,180)。 */
float wrap_angle_deg(float angle_deg);
/** 位置式航向 PD；微分输入为去零漂角速度 (deg/s)。 */
float pid_heading_update(const heading_pd_t *controller, float target_deg,
                         float yaw_deg, float gyro_z_dps);
#endif
