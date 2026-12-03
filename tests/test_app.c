#include "chassis_app.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 无操作系统的假 BSP：故障注入也走公开的 chassis_app_tick。 */
typedef struct {
    const char *input;
    float gyro_dps;
    int32_t ticks_fl;
    bool encoder_ok;
    bool send_ok;
    float duty[4];
    uint32_t time_ms;
} fake_board_t;

static bool encoders(void *context, int32_t delta[4])
{
    fake_board_t *board = context;
    memset(delta, 0, 4U * sizeof(*delta));
    delta[0] = board->ticks_fl;
    return board->encoder_ok;
}

static bool gyro(void *context, float *result)
{
    fake_board_t *board = context;
    *result = board->gyro_dps;
    return true;
}

static void pwm(void *context, const float duty[4])
{
    fake_board_t *board = context;
    memcpy(board->duty, duty, sizeof(board->duty));
}

static bool frame(void *context, const uint8_t *bytes, size_t length)
{
    fake_board_t *board = context;
    return board->send_ok && length == 44U && bytes[43] == 0x7f;
}

static bool read_byte(void *context, uint8_t *byte)
{
    fake_board_t *board = context;
    if (*board->input == '\0') {
        return false;
    }
    *byte = (uint8_t)*board->input++;
    return true;
}

static uint32_t millis(void *context)
{
    fake_board_t *board = context;
    return board->time_ms;
}

static bool all_zero(const fake_board_t *board)
{
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        if (board->duty[i] != 0) {
            return false;
        }
    }
    return true;
}

#define REQUIRE(expression) do { \
    if (!(expression)) { \
        printf("FAIL app line %d: %s\n", __LINE__, #expression); \
        return false; \
    } \
} while (0)

bool test_app_sequences(void)
{
    chassis_app_t app;
    fake_board_t board = {"cmd=1,0,0\n", 0.82f, 0, true, true, {0}, 0};
    const bsp_chassis_t bsp = {&board, encoders, pwm, gyro, frame, read_byte,
                               millis, NULL};
    REQUIRE(chassis_app_init(&app, &bsp, VOFA_JUSTFLOAT));
    chassis_app_tick(&app);
    REQUIRE(app.state == CALIBRATING && all_zero(&board));
    board.input = "mode=stop\nmode=reset\nmode=step\n";
    chassis_app_tick(&app);
    REQUIRE(app.state == ESTOP && all_zero(&board));
    board.input = "mode=reset\n";
    chassis_app_tick(&app);
    REQUIRE(app.state == CALIBRATING);
    for (int i = 0; i < 197; ++i) {
        chassis_app_tick(&app);
    }
    REQUIRE(app.state == IDLE && app.imu.ready);
    board.input = "sp_kp=0.032\nsp_ki=0.31\nhd_kp=0.12\nhd_kd=0.008\n";
    chassis_app_tick(&app);
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        REQUIRE(app.speed[i].kp == 0.032f && app.speed[i].ki == 0.31f);
    }
    REQUIRE(app.heading.kp_rad_s_per_deg == 0.12f);
    REQUIRE(app.heading.kd_rad_s_per_dps == 0.008f);
    board.input = "sp_kp=-4\ncmd=0.4,0,0\n";
    chassis_app_tick(&app);
    REQUIRE(app.speed[0].kp == 0.032f);
    REQUIRE(app.state == RUNNING_MANUAL && !all_zero(&board));
    board.input = "mode=stop\ncmd=0.4,0,0\n";
    chassis_app_tick(&app);
    REQUIRE(app.state == ESTOP && all_zero(&board));
    board.ticks_fl = 4;
    board.input = "mode=reset\n";
    chassis_app_tick(&app);
    REQUIRE(app.state == ESTOP);
    board.ticks_fl = 0;
    board.input = "mode=reset\n";
    chassis_app_tick(&app);
    REQUIRE(app.state == IDLE && all_zero(&board));
    board.input = "mode=step\n";
    chassis_app_tick(&app);
    REQUIRE(app.state == RUNNING_STEP && board.duty[0] > 0);
    board.encoder_ok = false;
    board.input = "mode=reset\nmode=square\n";
    chassis_app_tick(&app);
    REQUIRE(app.state == ESTOP && all_zero(&board));
    board.encoder_ok = true;
    board.gyro_dps = NAN;
    chassis_app_tick(&app);
    REQUIRE(app.state == ESTOP && !app.imu.ready);
    board.gyro_dps = 0.82f;
    board.ticks_fl = 10;
    chassis_app_tick(&app);
    REQUIRE(app.x_m == 0.0f && app.y_m == 0.0f);
    board.ticks_fl = 0;
    board.send_ok = false;
    board.input = "mode=reset\n";
    chassis_app_tick(&app);
    REQUIRE(app.state == CALIBRATING && app.dropped_frames == 1U);
    puts("Application sequences: calibration, tuning, ESTOP, faults PASS");
    return true;
}
