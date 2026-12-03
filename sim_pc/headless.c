#include "headless.h"
#include "sim_chassis.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif

static bool calibrate(sim_chassis_t *sim)
{
    if (!sim_init(sim, false, VOFA_JUSTFLOAT)) {
        return false;
    }
    for (int i = 0; i < 200; ++i) {
        sim_tick(sim);
    }
    return sim->app.state == IDLE && sim->app.imu.ready;
}

static bool enqueue(sim_chassis_t *sim, const char *line)
{
    return sim_enqueue(sim, (const uint8_t *)line, strlen(line));
}

static FILE *open_log(const char *path)
{
    FILE *log = fopen(path, "w");
    if (log != NULL) {
        fputs("time_s,phase,state,sides,x_true_m,y_true_m,yaw_true_deg,"
              "x_odom_m,y_odom_m,yaw_imu_deg,vx_true_mps,vy_true_mps,"
              "fl_ref,fl_meas,fr_ref,fr_meas,rl_ref,rl_meas,rr_ref,rr_meas,"
              "fl_pwm,fr_pwm,rl_pwm,rr_pwm,fl_true_rad_s,gyro_raw_dps\n", log);
    }
    return log;
}

static void sample(FILE *log, const sim_chassis_t *sim, const char *phase)
{
    const motor_plant_t *plant = &sim->plant;
    const chassis_app_t *app = &sim->app;
    const double time_s = (plant->clock_ms - 2000U) * 0.001;
    fprintf(log, "%.3f,%s,%d,%u,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f",
            time_s, phase, (int)app->state, (unsigned)app->completed_sides,
            plant->x_m, plant->y_m, plant->yaw_deg, app->x_m, app->y_m,
            app->imu.yaw_deg, plant->actual.vx_mps, plant->actual.vy_mps);
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        fprintf(log, ",%.6f,%.6f", app->target_rad_s[i], app->measured_rad_s[i]);
    }
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        fprintf(log, ",%.6f", app->duty[i]);
    }
    fprintf(log, ",%.6f,%.6f\n", plant->wheel_rad_s[0], plant->gyro_raw_dps);
}

static bool close_log(FILE *log)
{
    const bool written = ferror(log) == 0;
    return fclose(log) == 0 && written;
}

static bool step_experiment(FILE *report)
{
    sim_chassis_t sim;
    float peak = 0.0f;
    float speed_sum = 0.0f;
    int low_tick = -1;
    int high_tick = -1;
    bool isolated = true;
    if (!calibrate(&sim) || !enqueue(&sim, "mode=step")) {
        return false;
    }
    FILE *log = open_log("outputs/step.csv");
    if (log == NULL) {
        return false;
    }
    sample(log, &sim, "baseline");
    for (int i = 0; i < 400; ++i) {
        sim_tick(&sim);
        sample(log, &sim, "step");
        const float speed = sim.app.measured_rad_s[WHEEL_FL];
        if (low_tick < 0 && speed >= 0.1f * CHASSIS_STEP_RAD_S) {
            low_tick = i;
        }
        if (high_tick < 0 && speed >= 0.9f * CHASSIS_STEP_RAD_S) {
            high_tick = i;
        }
        peak = fmaxf(peak, speed);
        if (i >= 300) {
            speed_sum += speed;
        }
        for (int j = 1; j < WHEEL_COUNT; ++j) {
            if (sim.app.duty[j] != 0.0f || sim.app.target_rad_s[j] != 0.0f) {
                isolated = false;
            }
        }
    }
    const float rise_s = (high_tick - low_tick) * CHASSIS_DT_S;
    const float overshoot = fmaxf(0, peak / CHASSIS_STEP_RAD_S - 1) * 100;
    const float steady_error = fabsf(speed_sum / 100 / CHASSIS_STEP_RAD_S - 1)
                             * 100;
    const bool pass = close_log(log) && isolated && low_tick >= 0 &&
        high_tick > low_tick && rise_s < 0.5f && overshoot < 10.0f &&
        steady_error < 2.0f;
    fprintf(report, "## 1. FL 单轮阶跃 · %s\n\n"
        "目标 %.1f rad/s。编码器 10%%–90%% 上升时间 %.3f s（<0.50），"
        "峰值 %.3f rad/s，超调 %.3f%%（<10），"
        "末 1 s 均值 %.3f rad/s，稳态误差 %.3f%%（<2）。\n\n",
        pass ? "PASS" : "FAIL", CHASSIS_STEP_RAD_S, rise_s, peak,
        overshoot, speed_sum / 100, steady_error);
    return pass;
}

static bool heading_experiment(FILE *report)
{
    sim_chassis_t sim;
    float peak_deg = 0.0f;
    int last_outside = -1;
    if (!calibrate(&sim) || !enqueue(&sim, "cmd=0,0,0")) {
        return false;
    }
    FILE *log = open_log("outputs/heading.csv");
    if (log == NULL) {
        return false;
    }
    for (int i = 0; i < 500; ++i) {
        if (i == 100) {
            motor_plant_impulse(&sim.plant, 0.045f);
        }
        sim_tick(&sim);
        sample(log, &sim, i < 100 ? "hold" : "impulse_response");
        if (i >= 100) {
            const float error = fabsf(sim.plant.yaw_deg);
            peak_deg = fmaxf(peak_deg, error);
            if (error > 1.0f) {
                last_outside = i;
            }
        }
    }
    /* 时间从施加冲量开始计；最后一次越界后直到记录结束均须在带内。 */
    const float recovery_s = (last_outside + 2 - 100) * CHASSIS_DT_S;
    const bool pass = close_log(log) && sim.app.state == RUNNING_MANUAL &&
        peak_deg > 3.0f && last_outside >= 100 && recovery_s < 2.0f &&
        499 - last_outside >= 50 && fabsf(sim.plant.yaw_deg) < 0.3f;
    fprintf(report, "## 2. 航向抗扰 · %s\n\n"
        "t=1.00 s 施加 0.045 N·m·s 角冲量。真实峰值偏航 %.3f°（>3），"
        "%.3f s 后持续保持在 ±1°（<2.0 s，保持 ≥0.5 s），"
        "末端真实偏航 %.3f°（绝对值 <0.3）。\n\n",
        pass ? "PASS" : "FAIL", peak_deg, recovery_s, sim.plant.yaw_deg);
    return pass;
}

static float translation_speed(const motor_plant_t *plant)
{
    return hypotf(plant->actual.vx_mps, plant->actual.vy_mps);
}

static bool square_experiment(FILE *report)
{
    static const float corner_x[] = {0.6f, 0.6f, 0.0f, 0.0f};
    static const float corner_y[] = {0.0f, -0.6f, -0.6f, 0.0f};
    sim_chassis_t sim;
    float vertex_error[4] = {0};
    float worst_corner = 0.0f;
    float max_yaw = 0.0f;
    float max_stop_yaw = 0.0f;
    float max_stop_distance = 0.0f;
    bool zero_pwm = true;
    if (!calibrate(&sim) || !enqueue(&sim, "mode=square")) {
        return false;
    }
    FILE *log = open_log("outputs/square.csv");
    if (log == NULL) {
        return false;
    }
    sample(log, &sim, "square");
    for (int i = 0; i < 2000 && sim.app.completed_sides < 4U; ++i) {
        const size_t side = sim.app.completed_sides;
        sim_tick(&sim);
        sample(log, &sim, "square");
        max_yaw = fmaxf(max_yaw, fabsf(sim.plant.yaw_deg));
        if (sim.app.completed_sides > side) {
            vertex_error[side] = hypotf(sim.plant.x_m - corner_x[side],
                                        sim.plant.y_m - corner_y[side]);
            worst_corner = fmaxf(worst_corner, vertex_error[side]);
        }
    }
    const bool completed = sim.app.completed_sides == 4U && sim.app.state == IDLE;
    for (int i = 0; i < 100; ++i) {
        sim_tick(&sim);
        sample(log, &sim, "settle");
        max_yaw = fmaxf(max_yaw, fabsf(sim.plant.yaw_deg));
    }
    const float endpoint = hypotf(sim.plant.x_m, sim.plant.y_m);
    /* 回原点评分结束后独立加速横移，直接测试运动中的急停。 */
    bool queued = enqueue(&sim, "cmd=0,-0.35,0");
    for (int i = 0; i < 75; ++i) {
        sim_tick(&sim);
        sample(log, &sim, "brake_approach");
        max_yaw = fmaxf(max_yaw, fabsf(sim.plant.yaw_deg));
    }
    const float approach = translation_speed(&sim.plant);
    queued = enqueue(&sim, "mode=stop") && queued;
    sim_tick(&sim);
    sample(log, &sim, "estop");
    const float stop_yaw = sim.plant.yaw_deg;
    const float stop_x = sim.plant.x_m;
    const float stop_y = sim.plant.y_m;
    for (int i = 0; i <= 100; ++i) {
        if (i > 0) {
            sim_tick(&sim);
            sample(log, &sim, "estop");
        }
        for (int j = 0; j < WHEEL_COUNT; ++j) {
            if (sim.plant.duty[j] != 0.0f) {
                zero_pwm = false;
            }
        }
        max_yaw = fmaxf(max_yaw, fabsf(sim.plant.yaw_deg));
        max_stop_yaw = fmaxf(max_stop_yaw,
                             fabsf(wrap_angle_deg(sim.plant.yaw_deg - stop_yaw)));
        max_stop_distance = fmaxf(max_stop_distance,
            hypotf(sim.plant.x_m - stop_x, sim.plant.y_m - stop_y));
    }
    const bool pass = close_log(log) && completed && queued && zero_pwm &&
        sim.app.state == ESTOP && endpoint < 0.03f && worst_corner < 0.03f &&
        max_yaw < 2.0f && approach > 0.25f && max_stop_yaw < 1.0f &&
        max_stop_distance < 0.06f && translation_speed(&sim.plant) < 0.01f;
    fprintf(report, "## 3. 四边轨迹和运动中急停 · %s\n\n"
        "四边完成 %s。四个顶点的真实位置误差依次为 "
        "%.2f / %.2f / %.2f / %.2f mm（各 <30）。"
        "回原点静置 1 s 后位置误差 %.2f mm（<30）。"
        "全程真实最大航向误差 %.3f°（<2.0）。\n\n"
        "回原点评分后追加横移急停。停前速度 %.3f m/s（>0.25），"
        "当拍及后续 PWM 全零 %s，1 s 内最大滑移 %.2f mm（<60），"
        "额外偏航 %.3f°（<1），末速 %.5f m/s（<0.01）。\n\n",
        pass ? "PASS" : "FAIL", completed ? "YES" : "NO",
        vertex_error[0] * 1000, vertex_error[1] * 1000,
        vertex_error[2] * 1000, vertex_error[3] * 1000, endpoint * 1000,
        max_yaw, approach, zero_pwm ? "YES" : "NO", max_stop_distance * 1000,
        max_stop_yaw, translation_speed(&sim.plant));
    return pass;
}

int run_headless(void)
{
#ifdef _WIN32
    const int created = _mkdir("outputs");
#else
    const int created = mkdir("outputs", 0777);
#endif
    if (created != 0 && errno != EEXIST) {
        perror("outputs");
        return 1;
    }
    FILE *report = fopen("outputs/acceptance.md", "w");
    if (report == NULL) {
        perror("acceptance.md");
        return 1;
    }
    fputs("# 四麦轮无头验收\n\n"
          "固定种子 23017，100 Hz，三项实验均从上电标定及文本命令入口启动。"
          "阶跃按编码器反馈评分，航向与位置按物理模型真值评分。\n\n", report);
    const bool step_ok = step_experiment(report);
    const bool heading_ok = heading_experiment(report);
    const bool square_ok = square_experiment(report);
    const bool saved = close_log(report);
    printf("Step %s | Heading %s | Square + moving ESTOP %s\n",
           step_ok ? "PASS" : "FAIL", heading_ok ? "PASS" : "FAIL",
           square_ok ? "PASS" : "FAIL");
    return saved && step_ok && heading_ok && square_ok ? 0 : 1;
}
