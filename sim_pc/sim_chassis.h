#ifndef SIM_CHASSIS_H
#define SIM_CHASSIS_H
#include "chassis_app.h"
#include "motor_plant.h"

typedef struct {
    motor_plant_t plant;
    chassis_app_t app;
    ring_buffer_t rx;
    uint16_t previous[4];
    bool live;
    uint32_t accepted;
    uint32_t rejected;
} sim_chassis_t;

/** 两种模式共享同一 BSP、传感器、控制节拍和命令入口。 */
bool sim_init(sim_chassis_t *sim, bool live, vofa_format_t format);
void sim_tick(sim_chassis_t *sim);
/** 收一份完整文本数据报；允许省略末尾 LF，有界缓冲满则整包丢弃。 */
bool sim_enqueue(sim_chassis_t *sim, const uint8_t *bytes, size_t length);
#endif
