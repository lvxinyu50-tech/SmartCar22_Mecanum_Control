/*
 * 真机移植工作页。此文件有意不加入 PC 或 MCU 的编译清单。
 * 两种模板中的 board_*、引脚表、驱动句柄都由具体板卡提供。
 * 先填写 FL / FR / RL / RR 的编码器、PWM、DIR 与极性表。
 * 只允许一颗核读写 chassis_app_t。采集、DMA 和控制任务共享的
 * 缓冲使用临界区；TC264 若跨核，关本核中断不能保护另一核。
 */
#if 0

/* ---------- STM32 HAL：TIM 编码器 + TIM PWM + SPI IMU + UART DMA ---------- */
#include "main.h"
#include "chassis_app.h"
#include <math.h>
#include <string.h>

static uint16_t previous_count[4];
static ring_buffer_t uart_rx;
static uint8_t tx_dma[192];              /* 生命周期跨过 DMA 传输 */
static uint8_t rx_dma[128];              /* CubeMX 配成循环 DMA */
static uint16_t rx_position;
static bool drop_rx_line;
static uint32_t saved_primask;

static void enter_irq(void *unused)
{
    (void)unused;
    const uint32_t previous_mask = __get_PRIMASK();
    __disable_irq();
    saved_primask = previous_mask;
}

static void leave_irq(void *unused)
{
    (void)unused;
    __set_PRIMASK(saved_primask);
}

static void stm_encoder_start(void)
{
    for (int i = 0; i < 4; ++i) {
        board_check_hal(HAL_TIM_Encoder_Start(enc_timer[i], TIM_CHANNEL_ALL));
        previous_count[i] = (uint16_t)__HAL_TIM_GET_COUNTER(enc_timer[i]);
        /* 打开通道前清比较值；板级 EN 此时保持失能。 */
        __HAL_TIM_SET_COMPARE(pwm_timer[i], pwm_channel[i], 0U);
        board_set_direction(i, 0.0f);
        board_check_hal(HAL_TIM_PWM_Start(pwm_timer[i], pwm_channel[i]));
    }
}

static bool stm_read_encoders(void *context, int32_t delta[4])
{
    (void)context;
    for (int i = 0; i < 4; ++i) {
        const uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(enc_timer[i]);
        delta[i] = enc_sign[i] * bsp_encoder_delta(now, previous_count[i]);
        previous_count[i] = now;
    }
    return true;
}

static void stm_write_pwm(void *context, const float duty[4])
{
    (void)context;
    for (int i = 0; i < 4; ++i) {
        const float signed_duty = duty[i] * motor_sign[i];
        const uint32_t period = __HAL_TIM_GET_AUTORELOAD(pwm_timer[i]);
        board_set_direction(i, signed_duty);
        __HAL_TIM_SET_COMPARE(pwm_timer[i], pwm_channel[i],
                              (uint32_t)(fabsf(signed_duty) * period));
    }
}

static bool stm_read_gyro(void *context, float *gyro_z_dps)
{
    (void)context;
    /* 以下为配置成小端、连续读、不需额外 dummy 字节的传感器示例。
     * 地址、读标志、量程、轴向与 SPI 模式以所用 IMU 手册为准。
     */
    uint8_t request[3] = {BOARD_GYRO_Z_LOW | BOARD_SPI_READ_BIT, 0, 0};
    uint8_t response[3];
    board_imu_cs_low();
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        &hspi_imu, request, response, sizeof(request), 1);
    board_imu_cs_high();
    if (status != HAL_OK) {
        return false;
    }
    const uint16_t raw = (uint16_t)response[1] | ((uint16_t)response[2] << 8);
    const int32_t signed_raw = bsp_encoder_delta(raw, 0U);
    *gyro_z_dps = imu_sign * (float)signed_raw / board_lsb_per_dps;
    return true;
}

static bool stm_send_frame(void *context, const uint8_t *bytes, size_t length)
{
    (void)context;
    /* 单一发送者。TX 未空闲时丢整帧，绝不能覆盖 DMA 正读取的数组。 */
    if (length > sizeof(tx_dma) || huart_vofa.gState != HAL_UART_STATE_READY) {
        return false;
    }
    memcpy(tx_dma, bytes, length);
    return HAL_UART_Transmit_DMA(&huart_vofa, tx_dma, (uint16_t)length) == HAL_OK;
}

static bool board_read_byte(void *context, uint8_t *byte)
{
    (void)context;
    return ring_read(&uart_rx, byte);
}

/* UART IDLE、DMA 半满、全满事件可能重复通知同一写入位置。
 * 保留 DMA 半满中断；最坏服务延迟须小于半个缓冲的接收时间。
 * 配置优先级避免两个回调互相抢占。保留两个槽供溢出时写 NUL/LF，
 * 使软件行解析器放弃当前坏行；丢弃直至下一个物理 LF 后重新同步。
 */
static void receive_one_byte(uint8_t byte)
{
    if (drop_rx_line) {
        drop_rx_line = byte != '\n';
        return;
    }
    if (ring_free(&uart_rx) < 3U) {
        if (ring_free(&uart_rx) >= 2U) {
            ring_write(&uart_rx, 0);
            ring_write(&uart_rx, '\n');
        }
        drop_rx_line = byte != '\n';
        return;
    }
    ring_write(&uart_rx, byte);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t position)
{
    if (uart == &huart_vofa) {
        const uint16_t end = position % sizeof(rx_dma);
        while (rx_position != end) {
            receive_one_byte(rx_dma[rx_position]);
            rx_position = (rx_position + 1U) % sizeof(rx_dma);
        }
    }
}

static uint32_t stm_millis(void *context)
{
    (void)context;
    return HAL_GetTick();
}

/* 上电在主线程执行；enc_timer/pwm_timer 等均来自本车接线表。 */
static void stm_start(chassis_app_t *app)
{
    const bsp_chassis_t bsp = {
        NULL, stm_read_encoders, stm_write_pwm, stm_read_gyro, stm_send_frame,
        board_read_byte, stm_millis, NULL
    };
    board_motor_enable(false);
    stm_encoder_start();
    ring_init(&uart_rx, enter_irq, leave_irq, NULL);
    board_check_hal(HAL_UARTEx_ReceiveToIdle_DMA(
        &huart_vofa, rx_dma, sizeof(rx_dma)));
    board_require(chassis_app_init(app, &bsp, VOFA_JUSTFLOAT));
    app->encoder_counts_per_turn = board_counts_per_wheel_turn;
    board_motor_enable(true);   /* 此前 CCR/PWM 均已确认归零。 */
}

/* ---------- NXP RT / Infineon TC264：逐飞 zf_* 库接入示例 ---------- */
#include "zf_common_headfile.h"

/* zf_driver_encoder、zf_driver_pwm、zf_driver_uart、zf_device_imu660ra
 * 为逐飞库模块名。具体函数在不同发布版中可不带 zf_ 前缀。
 * 此例用脉冲+方向、自由运行计数器。上电先保存四个初值。
 * 若四倍频模式的 encoder_get_count() 已经除以 4，不能把该结果
 * 当原始 16 位寄存器求模差。取未缩放寄存器快照后统一校准 CPR。
 * NXP 32 位 ENC 则按其原始位宽求模差，或取低 16 位复用此函数。
 */
static bool zf_read_encoders(void *context, int32_t delta[4])
{
    (void)context;
    for (int i = 0; i < 4; ++i) {
        const uint16_t now = (uint16_t)encoder_get_count(encoder_channel[i]);
        delta[i] = enc_sign[i] * bsp_encoder_delta(now, previous_count[i]);
        previous_count[i] = now;
    }
    return true;
}

static void zf_write_pwm(void *context, const float duty[4])
{
    (void)context;
    for (int i = 0; i < 4; ++i) {
        const float signed_duty = motor_sign[i] * duty[i];
        board_set_direction(i, signed_duty);
        pwm_set_duty(pwm_pin[i], (uint32_t)(fabsf(signed_duty) * PWM_DUTY_MAX));
    }
}

static bool zf_read_gyro(void *context, float *gyro_z_dps)
{
    (void)context;
    imu660ra_get_gyro();
    *gyro_z_dps = imu_sign * imu660ra_gyro_transition(imu660ra_gyro_z);
    return board_imu_sample_is_fresh();
}

static void zf_start(chassis_app_t *app)
{
    /* uart_init、pwm_init、encoder_dir_init、imu660ra_init 在板级执行。
     * 初始化前保持驱动失能，pwm_init 的初始占空比必须为 0。
     * UART RX ISR 调用 receive_one_byte，ring_init 的钩子换为对应
     * CPU 的保存/恢复中断接口。TX 用第二个环或 DMA：一次复制整帧，
     * 可用空间不足返回 false。同步逐字节等待发送会占用控制周期。
     * board_millis 使用系统毫秒计数；10 ms 周期中断仅通知控制任务。
     */
    const bsp_chassis_t bsp = {
        NULL, zf_read_encoders, zf_write_pwm, zf_read_gyro,
        board_uart_tx_enqueue_frame, board_read_byte, board_millis, NULL
    };
    ring_init(&uart_rx, board_irq_save, board_irq_restore, NULL);
    for (int i = 0; i < 4; ++i) {
        previous_count[i] = (uint16_t)encoder_get_count(encoder_channel[i]);
    }
    board_require(chassis_app_init(app, &bsp, VOFA_JUSTFLOAT));
    app->encoder_counts_per_turn = board_counts_per_wheel_turn;
    board_motor_enable(true);
}

/* 两种平台均由唯一的 100 Hz 任务调用 chassis_app_tick(app)；
 * 不要在控制中断内阻塞等待 SPI/UART。带数据缓存的平台须配置
 * DMA 一致性（不可缓存区或按缓存行清理/失效）。
 */
#endif
