#ifndef STAGE5M_COMMAND_H
#define STAGE5M_COMMAND_H

#include <errno.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define STAGE5M_MAX_TARGET_EDGES_S 2800

typedef struct {
    int right;
    int left;
    bool stop;
} stage5m_command_t;

/* Diagnostics is an authenticated subscription, never a motion heartbeat. */
static inline bool stage5m_parse_diagnostic_enable(const char *input, const char *nonce)
{
    char buffer[160];
    if (strlen(input) >= sizeof(buffer)) return false;
    strcpy(buffer, input);
    char *save = NULL;
    char *name = strtok_r(buffer, " \t\r\n", &save);
    char *token = strtok_r(NULL, " \t\r\n", &save);
    return name && token && strcmp(name, "DIAG_ON") == 0 && strcmp(token, nonce) == 0 &&
        strtok_r(NULL, " \t\r\n", &save) == NULL;
}

static inline bool stage5m_parse_command(const char *input, const char *nonce, stage5m_command_t *out)
{
    char buffer[160];
    if (strlen(input) >= sizeof(buffer)) return false;
    strcpy(buffer, input);
    char *save = NULL;
    char *parts[5] = {0};
    unsigned count = 0;
    for (char *token = strtok_r(buffer, " \t\r\n", &save); token;
         token = strtok_r(NULL, " \t\r\n", &save)) {
        if (count == 5) return false;
        parts[count++] = token;
    }
    if (count == 2 && strcmp(parts[0], "STOP") == 0 && strcmp(parts[1], nonce) == 0) {
        *out = (stage5m_command_t){.right = 0, .left = 0, .stop = true};
        return true;
    }
    if (count != 4 || strcmp(parts[0], "SET_EDGES") != 0 || strcmp(parts[3], nonce) != 0) return false;
    int rates[2];
    for (unsigned i = 0; i < 2; ++i) {
        char *end = NULL;
        errno = 0;
        long value = strtol(parts[i + 1], &end, 10);
        if (errno || end == parts[i + 1] || *end ||
            value < -STAGE5M_MAX_TARGET_EDGES_S || value > STAGE5M_MAX_TARGET_EDGES_S) return false;
        rates[i] = (int)value;
    }
    *out = (stage5m_command_t){.right = rates[0], .left = rates[1], .stop = false};
    return true;
}

#endif
