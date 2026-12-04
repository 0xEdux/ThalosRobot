#ifndef INC_LINE_FOLLOWER_H_
#define INC_LINE_FOLLOWER_H_

#include <stdint.h>

#define LINE_SAMPLE_MS 10U
#define LINE_GAP_MS 200U
#define LINE_SEARCH_MS 3000U

typedef enum {
    LINE_WAITING,
    LINE_FOLLOWING,
    LINE_GAP,
    LINE_SEARCHING,
    LINE_STOPPED,
    LINE_BLOCKED
} LineState_t;

typedef struct {
    LineState_t state;
    float min_rpm, max_rpm;
    float left_rpm, right_rpm;
    float last_error;
    uint32_t last_seen_ms;
    uint8_t raw_pattern, pattern;
    uint8_t history[3], history_index, history_count;
    uint8_t has_line;
    int8_t last_side; // -1: izquierda, 0: sin lado conocido, 1: derecha.
} LineFollower_t;

void LineFollower_Init(LineFollower_t *line, float min_rpm, float max_rpm);
// raw_pattern usa bits I-C-D; 1 significa cinta negra. Llamar cada LINE_SAMPLE_MS.
void LineFollower_Update(LineFollower_t *line, uint8_t raw_pattern,
                         uint32_t now_ms, float speed_factor);
const char *LineFollower_StateName(LineState_t state);

#endif
