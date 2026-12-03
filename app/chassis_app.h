#ifndef CHASSIS_APP_H
#define CHASSIS_APP_H
#include "bsp_chassis.h"
#include "imu_heading.h"
#include "pid_controller.h"
#include "vofa_protocol.h"
#include "mecanum_kinematics.h"

#define CHASSIS_DT_S 0.01f
#define CHASSIS_ENCODER_CPR 4096.0f
#define CHASSIS_STEP_RAD_S 18.0f
#define CHASSIS_SQUARE_M 0.6f

typedef enum {
    CALIBRATING, IDLE, RUNNING_STEP, RUNNING_MANUAL, RUNNING_SQUARE, ESTOP
} chassis_state_t;

typedef struct {
    bsp_chassis_t bsp;
    mecanum_config_t geometry;
    float encoder_counts_per_turn;
    chassis_state_t state;
    imu_heading_t imu;
    heading_pd_t heading;
    speed_pi_t speed[WHEEL_COUNT];
    vofa_format_t format;
    vofa_line_t receiver;
    chassis_velocity_t manual;
    chassis_velocity_t ramped;
    chassis_velocity_t measured;
    float measured_rad_s[WHEEL_COUNT];
    float target_rad_s[WHEEL_COUNT];
    float duty[WHEEL_COUNT];
    float x_m;
    float y_m;
    float square_start_x_m;
    float square_start_y_m;
    uint8_t completed_sides;
    uint32_t dropped_frames;
} chassis_app_t;

/** 调用者持有上下文，首次调用写零 PWM。所有必需回调应已就绪。 */
bool chassis_app_init(chassis_app_t *app, const bsp_chassis_t *bsp,
                      vofa_format_t format);
/** 每 10 ms 由单一控制任务调用一次；中断只采集数据。 */
void chassis_app_tick(chassis_app_t *app);
#endif
