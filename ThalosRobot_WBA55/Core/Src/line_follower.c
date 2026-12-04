#include "line_follower.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float limit_rpm(const LineFollower_t *line, float rpm) {
    if (rpm < line->min_rpm) return line->min_rpm;
    if (rpm > line->max_rpm) return line->max_rpm;
    return rpm;
}

static void follow(LineFollower_t *line, float error, float factor) {
    // Ambas ruedas comparten referencia y correccion; no hay ajuste por lado.
    float base = (line->min_rpm + line->max_rpm) * 0.5f * factor;
    float correction = (line->max_rpm - line->min_rpm) * 0.5f * error * factor;
    line->left_rpm = limit_rpm(line, base + correction);
    line->right_rpm = limit_rpm(line, base - correction);
}

void LineFollower_Init(LineFollower_t *line, float min_rpm, float max_rpm) {
    if (line == NULL) return;
    memset(line, 0, sizeof(*line));
    line->state = LINE_WAITING;
    if (min_rpm > 0.0f && max_rpm >= min_rpm && isfinite(max_rpm)) {
        line->min_rpm = min_rpm;
        line->max_rpm = max_rpm;
    }
}

void LineFollower_Update(LineFollower_t *line, uint8_t raw_pattern,
                         uint32_t now_ms, float speed_factor) {
    if (line == NULL) return;
    line->raw_pattern = raw_pattern & 7U;
    line->history[line->history_index] = line->raw_pattern;
    line->history_index = (uint8_t)((line->history_index + 1U) % 3U);
    if (line->history_count < 3U) line->history_count++;

    uint8_t a = line->history[0], b = line->history[1], c = line->history[2];
    // Mayoria de tres lecturas, independiente para cada sensor.
    line->pattern = (uint8_t)((a & b) | (a & c) | (b & c));
    line->left_rpm = 0.0f;
    line->right_rpm = 0.0f;

    if (!(speed_factor > 0.0f && speed_factor <= 1.0f) || line->min_rpm <= 0.0f) {
        line->state = LINE_BLOCKED;
        line->has_line = 0;
        line->last_side = 0;
        line->last_error = 0.0f;
        return;
    }
    if (line->history_count < 3U) {
        line->state = LINE_WAITING;
        return;
    }

    if (line->pattern != 0U) {
        int left = (line->pattern >> 2) & 1U;
        int center = (line->pattern >> 1) & 1U;
        int right = line->pattern & 1U;
        float error = (float)(right - left) / (float)(left + center + right);
        line->last_error = error;
        if (error < 0.0f) line->last_side = -1;
        if (error > 0.0f) line->last_side = 1;
        line->last_seen_ms = now_ms;
        line->has_line = 1;
        line->state = LINE_FOLLOWING;
        follow(line, error, speed_factor);
        return;
    }

    if (!line->has_line) {
        if (line->state != LINE_STOPPED) line->state = LINE_WAITING;
        return;
    }
    uint32_t elapsed = now_ms - line->last_seen_ms;
    if (elapsed < LINE_GAP_MS) {
        line->state = LINE_GAP;
        follow(line, line->last_error, speed_factor);
        return;
    }
    uint32_t searching = elapsed - LINE_GAP_MS;
    if (searching < LINE_SEARCH_MS) {
        line->state = LINE_SEARCHING;
        int8_t side = line->last_side;
        if (side == 0) {
            // Barrido alrededor del rumbo inicial: izquierda, derecha, izquierda.
            side = searching < LINE_SEARCH_MS / 4U ? -1 :
                   searching < LINE_SEARCH_MS * 3U / 4U ? 1 : -1;
        }
        if (side < 0) line->right_rpm = line->min_rpm;
        else line->left_rpm = line->min_rpm;
        return;
    }

    line->state = LINE_STOPPED;
    line->has_line = 0;
    line->last_side = 0;
    line->last_error = 0.0f;
}

const char *LineFollower_StateName(LineState_t state) {
    switch (state) {
        case LINE_WAITING: return "esperando_linea";
        case LINE_FOLLOWING: return "siguiendo";
        case LINE_GAP: return "corte_breve";
        case LINE_SEARCHING: return "buscando";
        case LINE_STOPPED: return "sin_linea";
        case LINE_BLOCKED: return "bloqueado_vl";
        default: return "estado_invalido";
    }
}
