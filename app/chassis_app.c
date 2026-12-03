#include "chassis_app.h"
#include "ramp_limiter.h"
#include <math.h>

static void clear_drive(chassis_app_t *app)
{
    app->ramped = (chassis_velocity_t){0};
    app->manual = (chassis_velocity_t){0};
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        pid_inc_reset(&app->speed[i]);
        app->target_rad_s[i] = 0.0f;
        app->duty[i] = 0.0f;
    }
}

static void stop_drive(chassis_app_t *app)
{
    /* 急停跳过斜坡并撤去当拍输出，显式复位前一直锁存。 */
    app->state = ESTOP;
    clear_drive(app);
    app->bsp.write_pwm(app->bsp.context, app->duty);
}

bool chassis_app_init(chassis_app_t *app, const bsp_chassis_t *bsp,
                      vofa_format_t format)
{
    const mecanum_config_t geometry = MECANUM_DEFAULT_CONFIG;
    if (app == NULL || bsp == NULL || bsp->read_encoders == NULL ||
        bsp->read_gyro == NULL || bsp->write_pwm == NULL ||
        bsp->read_byte == NULL || bsp->send_frame == NULL ||
        bsp->millis == NULL) {
        return false;
    }
    *app = (chassis_app_t){0};
    app->bsp = *bsp;
    app->geometry = geometry;
    app->encoder_counts_per_turn = CHASSIS_ENCODER_CPR;
    app->format = format;
    app->state = CALIBRATING;
    app->heading = (heading_pd_t){0.095f, 0.004f, 2.2f};
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        app->speed[i] = (speed_pi_t){0.023f, 0.28f, 1.0f, 0.055f, 0, 0};
    }
    imu_heading_init(&app->imu, 200U, 0.04f);
    app->bsp.write_pwm(app->bsp.context, app->duty);
    return true;
}

static bool apply_command(chassis_app_t *app, vofa_command_t command,
                          bool may_reset)
{
    const float value = command.values[0];
    if (command.kind == CMD_STOP) {
        stop_drive(app);
        return true;
    }
    if (command.kind == CMD_RESET) {
        if (app->state != ESTOP || !may_reset) {
            return false;
        }
        /* 未取满有效样本只可回标定；已标定则回待机。 */
        app->state = app->imu.ready ? IDLE : CALIBRATING;
        return true;
    }
    if (command.kind == CMD_SPEED_KP || command.kind == CMD_SPEED_KI) {
        if (value < 0.0f || value > 5.0f) {
            return false;
        }
        for (int i = 0; i < WHEEL_COUNT; ++i) {
            if (command.kind == CMD_SPEED_KP) {
                app->speed[i].kp = value;
            } else {
                app->speed[i].ki = value;
            }
        }
        return true;
    }
    if (command.kind == CMD_HEADING_KP || command.kind == CMD_HEADING_KD) {
        if (value < 0.0f || value > 2.0f) {
            return false;
        }
        if (command.kind == CMD_HEADING_KP) {
            app->heading.kp_rad_s_per_deg = value;
        } else {
            app->heading.kd_rad_s_per_dps = value;
        }
        return true;
    }
    if (!app->imu.ready || app->state == ESTOP) {
        return false;
    }
    switch (command.kind) {
    case CMD_STEP:
        clear_drive(app);
        app->state = RUNNING_STEP;
        return true;
    case CMD_SQUARE:
        clear_drive(app);
        app->square_start_x_m = app->x_m;
        app->square_start_y_m = app->y_m;
        app->completed_sides = 0;
        app->state = RUNNING_SQUARE;
        return true;
    case CMD_VELOCITY:
        if (fabsf(value) > 2.0f || fabsf(command.values[1]) > 2.0f ||
            fabsf(command.values[2]) > 8.0f) {
            return false;
        }
        if (app->state != RUNNING_MANUAL) {
            clear_drive(app);
        }
        app->manual = (chassis_velocity_t){value, command.values[1],
                                          command.values[2]};
        app->state = RUNNING_MANUAL;
        return true;
    default:
        return false;
    }
}

static void receive_commands(chassis_app_t *app, bool may_reset)
{
    uint8_t byte;
    vofa_command_t command;
    /* 限定串口处理预算，突发流量顺延到下一拍。 */
    for (size_t i = 0; i < 160U; ++i) {
        if (!app->bsp.read_byte(app->bsp.context, &byte)) {
            break;
        }
        if (vofa_feed(&app->receiver, byte, &command)) {
            const bool accepted = apply_command(app, command, may_reset);
            if (command.kind == CMD_STOP || command.kind == CMD_RESET) {
                may_reset = false;
            }
            if (app->bsp.command_result != NULL) {
                app->bsp.command_result(app->bsp.context,
                                        app->receiver.text, accepted);
            }
        }
    }
}

static bool observe(chassis_app_t *app, bool *stationary)
{
    int32_t ticks[WHEEL_COUNT];
    float raw_dps;
    const float old_yaw = app->imu.yaw_deg;
    float mid_rad;
    if (!app->bsp.read_encoders(app->bsp.context, ticks) ||
        !app->bsp.read_gyro(app->bsp.context, &raw_dps)) {
        return false;
    }
    *stationary = true;
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        if (ticks[i] != 0) {
            *stationary = false;
        }
        app->measured_rad_s[i] = (float)ticks[i] * MECANUM_RAD_PER_TURN
                               / (app->encoder_counts_per_turn * CHASSIS_DT_S);
    }
    if (!imu_heading_update(&app->imu, raw_dps, *stationary, CHASSIS_DT_S)) {
        return false;
    }
    app->measured = mecanum_forward_kinematics(&app->geometry,
                                               app->measured_rad_s);
    /* 零航向尚未建立时，搬动车体不能累加进新坐标系的里程。 */
    if (!app->imu.ready) {
        return true;
    }
    /* 用该拍中点航向把车体速度旋到地面坐标，跨 ±180° 也连续。 */
    mid_rad = (old_yaw + 0.5f * wrap_angle_deg(app->imu.yaw_deg - old_yaw))
            * MECANUM_RAD_PER_DEG;
    app->x_m += (cosf(mid_rad) * app->measured.vx_mps
               - sinf(mid_rad) * app->measured.vy_mps) * CHASSIS_DT_S;
    app->y_m += (sinf(mid_rad) * app->measured.vx_mps
               + cosf(mid_rad) * app->measured.vy_mps) * CHASSIS_DT_S;
    return true;
}

static chassis_velocity_t square_target(chassis_app_t *app)
{
    static const float vertex_x[] = {1.0f, 1.0f, 0.0f, 0.0f};
    static const float vertex_y[] = {0.0f, -1.0f, -1.0f, 0.0f};
    const size_t side = app->completed_sides;
    const float error_x = app->square_start_x_m + CHASSIS_SQUARE_M
                        * vertex_x[side] - app->x_m;
    const float error_y = app->square_start_y_m + CHASSIS_SQUARE_M
                        * vertex_y[side] - app->y_m;
    const float distance = hypotf(error_x, error_y);
    const float yaw_rad = app->imu.yaw_deg * MECANUM_RAD_PER_DEG;
    /* 远处限速 0.38 m/s，近处速度与距离成正比（系数 4/s）。 */
    const float gain = 0.38f / fmaxf(0.38f / 4.0f, distance);
    chassis_velocity_t result = {0};
    if (distance < 0.004f &&
        hypotf(app->measured.vx_mps, app->measured.vy_mps) < 0.025f) {
        ++app->completed_sides;
        if (app->completed_sides == 4U) {
            clear_drive(app);
            app->state = IDLE;
        }
        return result;
    }
    /* 对地坐标误差逆旋转回车体，轮子只接收车体系速度。 */
    result.vx_mps = gain * (cosf(yaw_rad) * error_x + sinf(yaw_rad) * error_y);
    result.vy_mps = gain * (-sinf(yaw_rad) * error_x + cosf(yaw_rad) * error_y);
    return result;
}

static void update_drive(chassis_app_t *app)
{
    chassis_velocity_t target = app->manual;
    chassis_velocity_t corrected;
    if (app->state == RUNNING_SQUARE) {
        target = square_target(app);
    }
    if (app->state == IDLE || app->state == ESTOP ||
        app->state == CALIBRATING) {
        return;
    }
    if (app->state == RUNNING_STEP) {
        /* 台架单轮试验直接施加阶跃，其余三个通道保持断驱。 */
        app->target_rad_s[WHEEL_FL] = CHASSIS_STEP_RAD_S;
        app->duty[WHEEL_FL] = pid_inc_update(&app->speed[WHEEL_FL],
            CHASSIS_STEP_RAD_S, app->measured_rad_s[WHEEL_FL], CHASSIS_DT_S);
        return;
    }
    ramp_limit(&app->ramped, target, 1.8f, 6.0f, CHASSIS_DT_S);
    corrected = app->ramped;
    corrected.wz_rad_s += pid_heading_update(&app->heading, 0.0f,
        app->imu.yaw_deg, app->imu.corrected_dps);
    mecanum_inverse_configured(&app->geometry, corrected, app->target_rad_s);
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        app->duty[i] = pid_inc_update(&app->speed[i], app->target_rad_s[i],
                                      app->measured_rad_s[i], CHASSIS_DT_S);
    }
}

static void send_wave(chassis_app_t *app)
{
    uint8_t packet[192];
    const float channels[] = {
        app->target_rad_s[WHEEL_FL], app->measured_rad_s[WHEEL_FL],
        app->target_rad_s[WHEEL_FR], app->measured_rad_s[WHEEL_FR],
        app->imu.yaw_deg, app->ramped.vx_mps, app->measured.vx_mps,
        app->measured.vy_mps, app->x_m, app->y_m
    };
    const size_t length = vofa_pack(app->format, channels, 10U, packet,
                                    sizeof(packet));
    if (length == 0U ||
        !app->bsp.send_frame(app->bsp.context, packet, length)) {
        ++app->dropped_frames;
    }
}

void chassis_app_tick(chassis_app_t *app)
{
    bool stationary = false;
    const bool valid = observe(app, &stationary);
    const bool may_reset = valid && stationary && app->state == ESTOP;
    if (!valid) {
        /* 采样中断后期间的转动未知，恢复时须静置重建零航向与里程原点。 */
        imu_heading_init(&app->imu, app->imu.required_samples,
                         app->imu.max_variance);
        app->x_m = 0.0f;
        app->y_m = 0.0f;
        stop_drive(app);
    } else if (app->state == CALIBRATING && app->imu.ready) {
        app->state = IDLE;
    }
    receive_commands(app, may_reset);
    update_drive(app);
    app->bsp.write_pwm(app->bsp.context, app->duty);
    send_wave(app);
}
