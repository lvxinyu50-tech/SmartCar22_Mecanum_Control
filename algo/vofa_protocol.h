#ifndef VOFA_PROTOCOL_H
#define VOFA_PROTOCOL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define VOFA_RING_SIZE 512U
#define VOFA_LINE_SIZE 80U
typedef enum { VOFA_JUSTFLOAT, VOFA_FIREWATER } vofa_format_t;
typedef void (*ring_hook_t)(void *context);

typedef struct {
    uint8_t bytes[VOFA_RING_SIZE];
    size_t write_idx;
    size_t read_idx;
    ring_hook_t enter;
    ring_hook_t leave;
    void *context;
} ring_buffer_t;

/** 初始化时设成对钩子；单线程可同时设为 NULL。 */
void ring_init(ring_buffer_t *ring, ring_hook_t enter, ring_hook_t leave,
               void *context);
/** 单字节操作，仅索引和对应字节在短临界区内。满时返回 false。 */
bool ring_write(ring_buffer_t *ring, uint8_t byte);
bool ring_read(ring_buffer_t *ring, uint8_t *byte);
size_t ring_free(ring_buffer_t *ring);

typedef struct {
    char text[VOFA_LINE_SIZE];
    size_t length;
    bool discard;
} vofa_line_t;

typedef enum {
    CMD_INVALID, CMD_SPEED_KP, CMD_SPEED_KI, CMD_HEADING_KP, CMD_HEADING_KD,
    CMD_VELOCITY, CMD_STEP, CMD_SQUARE, CMD_STOP, CMD_RESET
} command_kind_t;

typedef struct {
    command_kind_t kind;
    float values[3];
} vofa_command_t;

/** LF/CRLF 行完成时返回 true，非法行返回 CMD_INVALID。 */
bool vofa_feed(vofa_line_t *line, uint8_t byte, vofa_command_t *command);
/** 数据格式须是 ASCII，拒绝尾随垃圾、溢出和非有限数。 */
vofa_command_t vofa_parse(const char *line);
/** 输出一个完整帧。容量不足返回 0，调用者须丢弃该帧。 */
size_t vofa_pack(vofa_format_t format, const float *values, size_t count,
                 uint8_t *output, size_t capacity);
#endif
