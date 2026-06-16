/*
 * bb_cmd.h - serial command line parser (pure, no I/O).
 */
#ifndef BB_CMD_H
#define BB_CMD_H

#include <stdint.h>

#include "bb_ctrl.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BB_CMD_NAME_MAX 12

typedef enum {
    BB_CMD_EMPTY = 0,   /* blank line: treated as STOP by the console */
    BB_CMD_HELP,
    BB_CMD_STATUS,
    BB_CMD_CAL,
    BB_CMD_ARM,
    BB_CMD_STOP,
    BB_CMD_CLEAR,
    BB_CMD_ZERO,
    BB_CMD_GET,         /* list all parameters */
    BB_CMD_SET,         /* name, value */
    BB_CMD_TEL,         /* value = rate in Hz */
    BB_CMD_TEST,        /* side, value = duty, duration_ms (0 = default) */
    BB_CMD_UNKNOWN,
    BB_CMD_BAD_ARGS,
} bb_cmd_type_t;

typedef struct {
    bb_cmd_type_t type;
    char name[BB_CMD_NAME_MAX];
    float value;
    bb_side_t side;
    uint32_t duration_ms;
} bb_cmd_t;

/* Parses one line (no trailing newline needed). Case-insensitive. Never
 * fails silently: malformed input yields BB_CMD_UNKNOWN or BB_CMD_BAD_ARGS. */
void bb_cmd_parse(const char *line, bb_cmd_t *out);

#ifdef __cplusplus
}
#endif
#endif /* BB_CMD_H */
