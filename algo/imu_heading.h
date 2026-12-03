#ifndef IMU_HEADING_H
#define IMU_HEADING_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t required_samples;
    uint32_t count;
    uint32_t rejected_windows;
    float max_variance;
    float mean_dps;
    float sum_squares;
    float variance_dps2;
    float bias_dps;
    float corrected_dps;
    float yaw_deg;
    bool ready;
} imu_heading_t;

/** 初始化静态窗口，样本数至少 2，方差单位 (deg/s)²。 */
void imu_heading_init(imu_heading_t *imu, uint32_t samples, float variance);
/** 静止时估偏，完成后每拍以 dt 秒积分；无效输入报错。 */
bool imu_heading_update(imu_heading_t *imu, float raw_dps, bool stationary,
                        float dt_s);
#endif
