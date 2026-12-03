#include "vofa_protocol.h"
#include <errno.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if CHAR_BIT != 8 || FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error JustFloat requires IEEE-754 binary32
#endif
typedef char require_float32[sizeof(float) == sizeof(uint32_t) ? 1 : -1];

static void ring_lock(ring_buffer_t *ring)
{
    if (ring->enter != NULL) {
        ring->enter(ring->context);
    }
}

static void ring_unlock(ring_buffer_t *ring)
{
    if (ring->leave != NULL) {
        ring->leave(ring->context);
    }
}

void ring_init(ring_buffer_t *ring, ring_hook_t enter, ring_hook_t leave,
               void *context)
{
    *ring = (ring_buffer_t){0};
    ring->enter = enter;
    ring->leave = leave;
    ring->context = context;
}

size_t ring_free(ring_buffer_t *ring)
{
    size_t free_slots;
    ring_lock(ring);
    free_slots = (ring->read_idx + VOFA_RING_SIZE - ring->write_idx - 1U)
               % VOFA_RING_SIZE;
    ring_unlock(ring);
    return free_slots;
}

bool ring_write(ring_buffer_t *ring, uint8_t byte)
{
    size_t next;
    bool written = false;
    ring_lock(ring);
    next = (ring->write_idx + 1U) % VOFA_RING_SIZE;
    if (next != ring->read_idx) {
        ring->bytes[ring->write_idx] = byte;
        ring->write_idx = next;
        written = true;
    }
    ring_unlock(ring);
    return written;
}

bool ring_read(ring_buffer_t *ring, uint8_t *byte)
{
    bool available = false;
    ring_lock(ring);
    if (ring->read_idx != ring->write_idx) {
        *byte = ring->bytes[ring->read_idx];
        ring->read_idx = (ring->read_idx + 1U) % VOFA_RING_SIZE;
        available = true;
    }
    ring_unlock(ring);
    return available;
}

static bool read_values(const char *text, float *values, size_t count)
{
    char *end;
    for (size_t i = 0; i < count; ++i) {
        errno = 0;
        values[i] = strtof(text, &end);
        if (end == text || errno == ERANGE || !isfinite(values[i])) {
            return false;
        }
        if (i + 1U == count) {
            return *end == '\0';
        }
        if (*end != ',') {
            return false;
        }
        text = end + 1;
    }
    return false;
}

vofa_command_t vofa_parse(const char *line)
{
    static const char *const keys[] = {"sp_kp=", "sp_ki=", "hd_kp=", "hd_kd="};
    static const command_kind_t kinds[] = {
        CMD_SPEED_KP, CMD_SPEED_KI, CMD_HEADING_KP, CMD_HEADING_KD
    };
    vofa_command_t command = {CMD_INVALID, {0}};
    if (strcmp(line, "mode=step") == 0) {
        command.kind = CMD_STEP;
    } else if (strcmp(line, "mode=square") == 0) {
        command.kind = CMD_SQUARE;
    } else if (strcmp(line, "mode=stop") == 0) {
        command.kind = CMD_STOP;
    } else if (strcmp(line, "mode=reset") == 0) {
        command.kind = CMD_RESET;
    } else if (strncmp(line, "cmd=", 4) == 0) {
        if (read_values(line + 4, command.values, 3)) {
            command.kind = CMD_VELOCITY;
        }
    } else {
        for (size_t i = 0; i < sizeof(kinds) / sizeof(kinds[0]); ++i) {
            if (strncmp(line, keys[i], 6) == 0 &&
                read_values(line + 6, command.values, 1)) {
                command.kind = kinds[i];
                break;
            }
        }
    }
    return command;
}

bool vofa_feed(vofa_line_t *line, uint8_t byte, vofa_command_t *command)
{
    if (byte == '\n') {
        if (line->length > 0U && line->text[line->length - 1U] == '\r') {
            --line->length;
        }
        line->text[line->length] = '\0';
        *command = line->discard ? (vofa_command_t){CMD_INVALID, {0}}
                                 : vofa_parse(line->text);
        line->length = 0;
        line->discard = false;
        return true;
    }
    /* 溢出或包含二进制字符时整行作废，避免误执行后缀。 */
    if (byte == 0U || line->length >= sizeof(line->text) - 1U) {
        line->discard = true;
    } else if (!line->discard) {
        line->text[line->length++] = (char)byte;
    }
    return false;
}

size_t vofa_pack(vofa_format_t format, const float *values, size_t count,
                 uint8_t *output, size_t capacity)
{
    size_t used = 0;
    if (count == 0U) {
        return 0;
    }
    if (format == VOFA_JUSTFLOAT) {
        const uint8_t tail[] = {0x00, 0x00, 0x80, 0x7f};
        if (capacity < 4U || count > (capacity - 4U) / 4U) {
            return 0;
        }
        for (size_t i = 0; i < count; ++i) {
            uint32_t bits;
            memcpy(&bits, &values[i], sizeof(bits));
            for (size_t j = 0; j < 4U; ++j) {
                output[used++] = (uint8_t)(bits >> (8U * j));
            }
        }
        memcpy(output + used, tail, sizeof(tail));
        return used + sizeof(tail);
    }
    for (size_t i = 0; i < count; ++i) {
        const int written = snprintf((char *)output + used, capacity - used,
                                     "%.6g%c", (double)values[i],
                                     i + 1U == count ? '\n' : ',');
        if (written < 0 || (size_t)written >= capacity - used) {
            return 0;
        }
        used += (size_t)written;
    }
    return used;
}
