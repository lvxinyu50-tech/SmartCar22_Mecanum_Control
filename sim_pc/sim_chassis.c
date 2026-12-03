#include "sim_chassis.h"
#include "vofa_udp_bridge.h"
#include <stdio.h>
#include <string.h>

static bool read_encoders(void *context, int32_t ticks[4])
{
    sim_chassis_t *sim = context;
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        ticks[i] = bsp_encoder_delta(sim->plant.counter[i], sim->previous[i]);
        sim->previous[i] = sim->plant.counter[i];
    }
    return true;
}

static void write_pwm(void *context, const float duty[4])
{
    sim_chassis_t *sim = context;
    memcpy(sim->plant.duty, duty, sizeof(sim->plant.duty));
}

static bool read_gyro(void *context, float *gyro_z_dps)
{
    sim_chassis_t *sim = context;
    *gyro_z_dps = sim->plant.gyro_raw_dps;
    return true;
}

static bool send_frame(void *context, const uint8_t *bytes, size_t length)
{
    sim_chassis_t *sim = context;
    return !sim->live || udp_send_wave(bytes, length);
}

static bool read_byte(void *context, uint8_t *byte)
{
    sim_chassis_t *sim = context;
    return ring_read(&sim->rx, byte);
}

static uint32_t millis(void *context)
{
    sim_chassis_t *sim = context;
    return sim->plant.clock_ms;
}

static void command_result(void *context, const char *line, bool accepted)
{
    sim_chassis_t *sim = context;
    if (accepted) {
        ++sim->accepted;
    } else {
        ++sim->rejected;
    }
    if (sim->live) {
        printf("[%lu ms] %s %s (state=%d)\n",
               (unsigned long)sim->plant.clock_ms,
               accepted ? "OK" : "REJECT", line, (int)sim->app.state);
        fflush(stdout);
    }
}

bool sim_init(sim_chassis_t *sim, bool live, vofa_format_t format)
{
    const bsp_chassis_t bsp = {
        sim, read_encoders, write_pwm, read_gyro, send_frame, read_byte,
        millis, command_result
    };
    *sim = (sim_chassis_t){0};
    sim->live = live;
    motor_plant_init(&sim->plant);
    memcpy(sim->previous, sim->plant.counter, sizeof(sim->previous));
    ring_init(&sim->rx, NULL, NULL, NULL);
    return chassis_app_init(&sim->app, &bsp, format);
}

void sim_tick(sim_chassis_t *sim)
{
    motor_plant_step(&sim->plant);
    chassis_app_tick(&sim->app);
}

bool sim_enqueue(sim_chassis_t *sim, const uint8_t *bytes, size_t length)
{
    if (length == 0U || length > UDP_MAX_COMMAND ||
        memchr(bytes, 0, length) != NULL) {
        return false;
    }
    const bool add_lf = bytes[length - 1U] != '\n';
    if (ring_free(&sim->rx) < length + (add_lf ? 1U : 0U)) {
        return false;
    }
    /* PC 单一生产者，全包空间已确认，和 UART 共用行解析。 */
    for (size_t i = 0; i < length; ++i) {
        ring_write(&sim->rx, bytes[i]);
    }
    return !add_lf || ring_write(&sim->rx, '\n');
}
