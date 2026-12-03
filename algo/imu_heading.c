#include "imu_heading.h"
#include "pid_controller.h"
#include <math.h>

void imu_heading_init(imu_heading_t *imu, uint32_t samples, float variance)
{
    *imu = (imu_heading_t){0};
    imu->required_samples = samples < 2U ? 2U : samples;
    imu->max_variance = variance;
}

static void imu_restart_window(imu_heading_t *imu)
{
    imu->count = 0;
    imu->mean_dps = 0.0f;
    imu->sum_squares = 0.0f;
    ++imu->rejected_windows;
}

bool imu_heading_update(imu_heading_t *imu, float raw_dps, bool stationary,
                        float dt_s)
{
    float difference;
    if (!isfinite(raw_dps) || !isfinite(dt_s) || dt_s <= 0.0f) {
        if (!imu->ready) {
            imu_restart_window(imu);
        }
        return false;
    }
    if (imu->ready) {
        imu->corrected_dps = raw_dps - imu->bias_dps;
        imu->yaw_deg = wrap_angle_deg(imu->yaw_deg + imu->corrected_dps * dt_s);
        return true;
    }
    if (!stationary) {
        imu_restart_window(imu);
        return true;
    }
    /* Welford 在线样本方差，只保存均值与平方差和。 */
    ++imu->count;
    difference = raw_dps - imu->mean_dps;
    imu->mean_dps += difference / (float)imu->count;
    imu->sum_squares += difference * (raw_dps - imu->mean_dps);
    if (imu->count == imu->required_samples) {
        imu->variance_dps2 = imu->sum_squares / (float)(imu->count - 1U);
        if (imu->variance_dps2 <= imu->max_variance) {
            imu->bias_dps = imu->mean_dps;
            imu->ready = true;
        } else {
            imu_restart_window(imu);
        }
    }
    return true;
}
