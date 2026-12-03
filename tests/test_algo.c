#include "chassis_app.h"
#include "ramp_limiter.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned checks;
static unsigned failures;
bool test_app_sequences(void);
static void check(bool condition, int line, const char *expression)
{
    ++checks;
    if (!condition) {
        ++failures;
        printf("FAIL line %d: %s\n", line, expression);
    }
}
#define CHECK(expression) check((expression), __LINE__, #expression)

static bool near(float actual, float expected)
{
    return fabsf(actual - expected) < 0.0001f;
}

static void test_kinematics(void)
{
    mecanum_config_t geometry = MECANUM_DEFAULT_CONFIG;
    float wheel[4];
    const float targets[][3] = {{0.24f,0,0}, {0,0.24f,0}, {0,0,1.2f}};
    const int signs[][4] = {{1,1,1,1}, {-1,1,1,-1}, {-1,1,-1,1}};
    for (size_t i = 0; i < 3U; ++i) {
        mecanum_inverse_kinematics(targets[i][0], targets[i][1], targets[i][2],
                                   wheel);
        const float magnitude = i == 2U ? 7.0f : 10.0f;
        for (int j = 0; j < WHEEL_COUNT; ++j) {
            CHECK(near(wheel[j], magnitude * signs[i][j]));
        }
        const chassis_velocity_t measured =
            mecanum_forward_kinematics(&geometry, wheel);
        CHECK(near(measured.vx_mps, targets[i][0]));
        CHECK(near(measured.vy_mps, targets[i][1]));
        CHECK(near(measured.wz_rad_s, targets[i][2]));
    }
    const chassis_velocity_t mixed = {0.9f, -0.3f, 1.0f};
    geometry.max_wheel_rad_s = 20;
    mecanum_inverse_configured(&geometry, mixed, wheel);
    const float scale = 20.0f * 0.024f / (0.9f + 0.3f + 0.14f);
    const chassis_velocity_t scaled = mecanum_forward_kinematics(&geometry, wheel);
    CHECK(near(wheel[WHEEL_RR], 20));
    CHECK(near(scaled.vx_mps, mixed.vx_mps * scale));
    CHECK(near(scaled.vy_mps, mixed.vy_mps * scale));
    CHECK(near(scaled.wz_rad_s, mixed.wz_rad_s * scale));
}

static void test_controllers(void)
{
    chassis_velocity_t current = {0};
    chassis_velocity_t target = {0.3f, -0.4f, 0.8f};
    ramp_limit(&current, target, 1.8f, 5, 0.01f);
    CHECK(near(hypotf(current.vx_mps, current.vy_mps), 0.018f));
    CHECK(near(current.vx_mps, 0.0108f));
    CHECK(near(current.wz_rad_s, 0.05f));
    for (int i = 0; i < 40; ++i) {
        ramp_limit(&current, target, 1.8f, 5, 0.01f);
    }
    CHECK(near(current.vx_mps, target.vx_mps));
    CHECK(near(current.vy_mps, target.vy_mps));
    CHECK(near(current.wz_rad_s, target.wz_rad_s));
    speed_pi_t speed = {0.1f, 0.5f, 1, 0.05f, 0, 0};
    CHECK(near(pid_inc_update(&speed, 2, 0, 0.01f), 0.26f));
    CHECK(near(pid_inc_update(&speed, 2, 0, 0.01f), 0.27f));
    CHECK(near(pid_inc_update(&speed, 100, 0, 0.01f), 1.0f));
    CHECK(near(pid_inc_update(&speed, -100, 0, 0.01f), -1.0f));
    pid_inc_reset(&speed);
    CHECK(near(pid_inc_update(&speed, 0, 0, 0.01f), 0));
    CHECK(near(wrap_angle_deg(179 - (-179)), -2));
    CHECK(near(wrap_angle_deg(-179 - 179), 2));
    CHECK(near(wrap_angle_deg(540), -180));
    const heading_pd_t heading = {0.05f, 0.01f, 1.0f};
    CHECK(near(pid_heading_update(&heading, 179, -179, 5), -0.15f));
    CHECK(near(pid_heading_update(&heading, 100, 0, 0), 1.0f));
}

static void test_imu(void)
{
    imu_heading_t imu;
    imu_heading_init(&imu, 4, 0.05f);
    for (int i = 0; i < 4; ++i) {
        CHECK(imu_heading_update(&imu, i % 2 == 0 ? 2 : -2, true, 0.01f));
    }
    CHECK(!imu.ready && imu.count == 0U && imu.rejected_windows == 1U);
    CHECK(imu_heading_update(&imu, 1, true, 0.01f));
    CHECK(imu_heading_update(&imu, 1, false, 0.01f));
    CHECK(imu.count == 0U);
    for (int i = 0; i < 4; ++i) {
        CHECK(imu_heading_update(&imu, 0.8f, true, 0.01f));
    }
    CHECK(imu.ready && near(imu.bias_dps, 0.8f));
    imu.yaw_deg = 179.5f;
    CHECK(imu_heading_update(&imu, 100.8f, false, 0.01f));
    CHECK(near(imu.yaw_deg, -179.5f));
    CHECK(!imu_heading_update(&imu, NAN, true, 0.01f));
    CHECK(bsp_encoder_delta(4U, 65530U) == 10);
    CHECK(bsp_encoder_delta(65530U, 4U) == -10);
}

static void count_hook(void *context)
{
    unsigned *calls = context;
    ++*calls;
}

static void test_protocol(void)
{
    uint8_t frame[40];
    const float values[] = {1, -2};
    const uint8_t binary[] = {0,0,128,63, 0,0,0,192, 0,0,128,127};
    CHECK(vofa_pack(VOFA_JUSTFLOAT, values, 2, frame, 40) == sizeof(binary));
    CHECK(memcmp(frame, binary, sizeof(binary)) == 0);
    CHECK(vofa_pack(VOFA_JUSTFLOAT, values, 2, frame, 11) == 0);
    CHECK(vofa_pack(VOFA_FIREWATER, values, 2, frame, 40) == 5);
    CHECK(memcmp(frame, "1,-2\n", 5) == 0);
    CHECK(vofa_pack(VOFA_FIREWATER, values, 2, frame, 3) == 0);
    ring_buffer_t ring;
    unsigned calls = 0;
    uint8_t byte;
    ring_init(&ring, count_hook, count_hook, &calls);
    for (int j = 0; j < 2; ++j) {
        for (size_t i = 0; i < VOFA_RING_SIZE - 1U; ++i) {
            CHECK(ring_write(&ring, (uint8_t)i));
        }
        CHECK(!ring_write(&ring, 0));
        CHECK(ring_free(&ring) == 0U);
        for (size_t i = 0; i < VOFA_RING_SIZE - 1U; ++i) {
            CHECK(ring_read(&ring, &byte) && byte == (uint8_t)i);
        }
        CHECK(!ring_read(&ring, &byte));
    }
    CHECK(calls == 4U * (2U * (VOFA_RING_SIZE - 1U) + 3U));
    CHECK(vofa_parse("cmd=1,-0.45,0").kind == CMD_VELOCITY);
    CHECK(vofa_parse("sp_kp=NaN").kind == CMD_INVALID);
    CHECK(vofa_parse("hd_kp=1e100").kind == CMD_INVALID);
    CHECK(vofa_parse("cmd=0,1,").kind == CMD_INVALID);
    CHECK(vofa_parse("cmd=0,1,0!").kind == CMD_INVALID);
    vofa_line_t line = {0};
    vofa_command_t command;
    for (size_t i = 0; i < VOFA_LINE_SIZE + 2; ++i) {
        CHECK(!vofa_feed(&line, 'a', &command));
    }
    CHECK(vofa_feed(&line, '\n', &command) && command.kind == CMD_INVALID);
    const char *stop = "mode=stop\r\n";
    while (*stop != '\0') {
        bool complete = vofa_feed(&line, (uint8_t)*stop, &command);
        CHECK(complete == (*stop == '\n'));
        ++stop;
    }
    CHECK(command.kind == CMD_STOP);
}

int main(void)
{
    test_kinematics();
    test_controllers();
    test_imu();
    test_protocol();
    CHECK(test_app_sequences());
    printf("Unit checks: %u, failures: %u, %s\n", checks, failures,
           failures == 0U ? "PASS" : "FAIL");
    return failures == 0U ? 0 : 1;
}
