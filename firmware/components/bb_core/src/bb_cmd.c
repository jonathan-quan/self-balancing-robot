#include "bb_cmd.h"

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define MAX_TOKENS 5
#define MAX_LINE 80

static bool parse_float(const char *s, float *out)
{
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) {
        return false;
    }
    *out = v;
    return true;
}

static bool parse_side(const char *s, bb_side_t *out)
{
    if (!strcmp(s, "l") || !strcmp(s, "left")) {
        *out = BB_SIDE_LEFT;
    } else if (!strcmp(s, "r") || !strcmp(s, "right")) {
        *out = BB_SIDE_RIGHT;
    } else if (!strcmp(s, "b") || !strcmp(s, "both")) {
        *out = BB_SIDE_BOTH;
    } else {
        return false;
    }
    return true;
}

void bb_cmd_parse(const char *line, bb_cmd_t *out)
{
    char buf[MAX_LINE];
    char *tok[MAX_TOKENS];
    int n = 0;

    memset(out, 0, sizeof(*out));
    out->type = BB_CMD_UNKNOWN;

    size_t len = strlen(line);
    if (len >= sizeof(buf)) {
        return;
    }
    for (size_t i = 0; i <= len; i++) {
        buf[i] = (char)tolower((unsigned char)line[i]);
    }
    for (char *p = strtok(buf, " \t\r\n"); p; p = strtok(NULL, " \t\r\n")) {
        if (n == MAX_TOKENS) {
            out->type = BB_CMD_BAD_ARGS;
            return;
        }
        tok[n++] = p;
    }
    if (n == 0) {
        out->type = BB_CMD_EMPTY;
        return;
    }

    static const struct { const char *word; bb_cmd_type_t type; } simple[] = {
        { "help", BB_CMD_HELP }, { "?", BB_CMD_HELP },
        { "status", BB_CMD_STATUS }, { "s", BB_CMD_STATUS },
        { "cal", BB_CMD_CAL }, { "calibrate", BB_CMD_CAL },
        { "arm", BB_CMD_ARM },
        { "stop", BB_CMD_STOP }, { "disarm", BB_CMD_STOP }, { "x", BB_CMD_STOP },
        { "clear", BB_CMD_CLEAR },
        { "zero", BB_CMD_ZERO },
        { "get", BB_CMD_GET },
    };
    for (unsigned i = 0; i < sizeof(simple) / sizeof(simple[0]); i++) {
        if (!strcmp(tok[0], simple[i].word)) {
            /* Extra words after a safety-relevant command are a typo, not
             * something to guess at ("arm 1"?), except for stop. */
            out->type = (n == 1 || simple[i].type == BB_CMD_STOP) ? simple[i].type
                                                                  : BB_CMD_BAD_ARGS;
            return;
        }
    }

    if (!strcmp(tok[0], "set")) {
        out->type = BB_CMD_BAD_ARGS;
        if (n == 3 && strlen(tok[1]) < BB_CMD_NAME_MAX && parse_float(tok[2], &out->value)) {
            strcpy(out->name, tok[1]);
            out->type = BB_CMD_SET;
        }
        return;
    }
    if (!strcmp(tok[0], "tel")) {
        out->type = BB_CMD_BAD_ARGS;
        if (n == 2 && parse_float(tok[1], &out->value) && out->value >= 0.0f) {
            out->type = BB_CMD_TEL;
        }
        return;
    }
    if (!strcmp(tok[0], "test")) {
        out->type = BB_CMD_BAD_ARGS;
        float ms = 0.0f;
        if ((n == 3 || n == 4) && parse_side(tok[1], &out->side) &&
            parse_float(tok[2], &out->value) &&
            (n == 3 || (parse_float(tok[3], &ms) && ms >= 1.0f && ms <= 60000.0f))) {
            out->duration_ms = (uint32_t)ms;
            out->type = BB_CMD_TEST;
        }
        return;
    }
}
