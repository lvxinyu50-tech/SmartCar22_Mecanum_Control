#ifndef BSP_CHASSIS_H
#define BSP_CHASSIS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    void *context;
    /* 每拍四路有符号增量，固定 FL/FR/RL/RR；失败则急停。 */
    bool (*read_encoders)(void *context, int32_t delta_ticks[4]);
    /* [-1,1]，0 的电气制动方式由所接 H 桥定义。 */
    void (*write_pwm)(void *context, const float duty[4]);
    bool (*read_gyro)(void *context, float *gyro_z_dps);
    /* 以下为非阻塞接口；发送函数返回前必须复制完整数据帧。 */
    bool (*send_frame)(void *context, const uint8_t *bytes, size_t length);
    bool (*read_byte)(void *context, uint8_t *byte);
    uint32_t (*millis)(void *context);
    /* 可选：命令回执由 PC 打印，真机可写到独立日志。 */
    void (*command_result)(void *context, const char *line, bool accepted);
} bsp_chassis_t;

/** 单个采样周期内 |增量| 必须小于 32768，硬件正反转均可越零。 */
static inline int32_t bsp_encoder_delta(uint16_t now, uint16_t previous)
{
    const uint16_t wrapped = (uint16_t)(now - previous);
    if (wrapped >= 32768U) {
        return (int32_t)wrapped - 65536;
    }
    return (int32_t)wrapped;
}
#endif
