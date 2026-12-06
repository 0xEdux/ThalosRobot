#include "person_fusion.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

// aplica el giro y el espejo de la matriz antes de compararla con el radar
static uint8_t thermal_column(uint8_t pixel) {
    uint8_t row = pixel / 8U, column = pixel % 8U;
    for (uint8_t i = 0; i < PERSON_THERMAL_ROTATION; ++i) {
        uint8_t next = column;
        column = 7U - row;
        row = next;
    }
    return PERSON_THERMAL_MIRROR ? 7U - column : column;
}

static uint8_t hot_columns(const int32_t *pixels, int32_t *background) {
    int32_t sorted[PERSON_PIXEL_COUNT];
    memcpy(sorted, pixels, sizeof(sorted));
    for (uint8_t i = 1; i < PERSON_PIXEL_COUNT; ++i) {
        int32_t value = sorted[i];
        uint8_t j = i;
        while (j > 0U && sorted[j - 1U] > value) {
            sorted[j] = sorted[j - 1U];
            --j;
        }
        sorted[j] = value;
    }
    // estima el fondo con la mediana del cuadro
    *background = (int32_t)(((int64_t)sorted[31] + sorted[32]) / 2);
    uint64_t pending = 0;
    for (uint8_t i = 0; i < PERSON_PIXEL_COUNT; ++i) {
        if ((int64_t)pixels[i] - *background >= PERSON_HEAT_DELTA_CC) {
            pending |= UINT64_C(1) << i;
        }
    }

    // agrupa los pixeles vecinos y descarta los puntos calientes aislados
    uint8_t columns = 0;
    while (pending != 0U) {
        uint8_t first = 0;
        while ((pending & (UINT64_C(1) << first)) == 0U) ++first;
        uint8_t queue[PERSON_PIXEL_COUNT], head = 0, count = 1, component = 0;
        queue[0] = first;
        pending &= ~(UINT64_C(1) << first);
        while (head < count) {
            uint8_t pixel = queue[head++];
            component |= (uint8_t)(1U << thermal_column(pixel));
            int neighbors[4] = {pixel - 8, pixel + 8,
                                pixel % 8U ? pixel - 1 : -1,
                                pixel % 8U < 7U ? pixel + 1 : -1};
            for (uint8_t n = 0; n < 4U; ++n) {
                int next = neighbors[n];
                if (next >= 0 && next < (int)PERSON_PIXEL_COUNT &&
                    (pending & (UINT64_C(1) << next)) != 0U) {
                    pending &= ~(UINT64_C(1) << next);
                    queue[count++] = (uint8_t)next;
                }
            }
        }
        if (count >= PERSON_MIN_HOT_PIXELS) columns |= component;
    }
    return columns;
}

void PersonFusion_Init(PersonFusion_t *fusion) {
    if (fusion == NULL) return;
    memset(fusion, 0, sizeof(*fusion));
    fusion->result.radar_column = -1;
}

void PersonFusion_Update(PersonFusion_t *fusion, const PersonFusionInput_t *input) {
    if (fusion == NULL || input == NULL) return;
    PersonFusionResult_t *out = &fusion->result;
    memset(out, 0, sizeof(*out));
    out->updated_ms = input->now_ms;
    out->radar_column = -1;
    uint32_t thermal_age = input->now_ms - input->frame_ms;
    uint32_t skew = thermal_age > input->radar_age_ms ? thermal_age - input->radar_age_ms :
                                                       input->radar_age_ms - thermal_age;
    uint8_t radar_fresh = input->radar_ok && input->count <= PERSON_MAX_TARGETS &&
                          input->radar_age_ms <= PERSON_MAX_AGE_MS;
    uint8_t thermal_fresh = input->thermal_ok && thermal_age <= PERSON_MAX_AGE_MS;
    out->radar = radar_fresh && input->count > 0U;
    if (thermal_fresh) {
        out->hot_columns = hot_columns(input->pixels, &out->background_cc);
        out->heat = out->hot_columns != 0U;
    }
    // evita confirmar con lecturas viejas o tomadas en momentos muy distintos
    if (!radar_fresh || !thermal_fresh || skew > PERSON_MAX_SKEW_MS) {
        fusion->active = fusion->frames = fusion->seen_frame = 0;
        return;
    }

    // conserva la edad del dato mas antiguo para no renovar lecturas viejas
    out->updated_ms = input->now_ms - (thermal_age > input->radar_age_ms ?
                                      thermal_age : input->radar_age_ms);
    int best = -1;
    int8_t best_column = -1, nearest_column = -1;
    int64_t best_distance = INT64_MAX, nearest_distance = INT64_MAX;
    for (uint8_t i = 0; i < input->count; ++i) {
        const PersonTarget_t *target = &input->targets[i];
        if (target->y <= 0) continue;
        // convierte la posicion del objetivo en una columna de la matriz
        float angle = atan2f((float)target->x, (float)target->y) * 57.2957795f -
                      PERSON_THERMAL_YAW_DEG;
        float half_fov = PERSON_THERMAL_FOV_DEG * 0.5f;
        if (angle < -half_fov || angle > half_fov) continue;
        int column = (int)((angle + half_fov) * 8.0f / PERSON_THERMAL_FOV_DEG);
        if (column == 8) column = 7;
        int64_t range = (int64_t)target->x * target->x + (int64_t)target->y * target->y;
        if (range < nearest_distance) {
            nearest_distance = range;
            nearest_column = (int8_t)column;
        }
        uint8_t matches = 0;
        for (int c = 0; c < 8; ++c) {
            if ((out->hot_columns & (1U << c)) && (unsigned)abs(c - column) <= PERSON_COLUMN_MARGIN) {
                matches = 1;
            }
        }
        if (!matches) continue;
        int32_t dx = fusion->active ? (int32_t)target->x - fusion->x : target->x;
        int32_t dy = fusion->active ? (int32_t)target->y - fusion->y : target->y;
        int64_t distance = (int64_t)dx * dx + (int64_t)dy * dy;
        if (distance < best_distance) {
            best = i;
            best_distance = distance;
            best_column = (int8_t)column;
        }
    }

    out->radar_column = best >= 0 ? best_column : nearest_column;
    // una lectura repetida no cuenta como un cuadro nuevo
    uint8_t new_frame = !fusion->seen_frame || input->frame_ms != fusion->last_frame_ms;
    if (best < 0) {
        fusion->active = fusion->frames = 0;
        out->state = out->radar || out->heat ? PERSON_CANDIDATE : PERSON_NO_EVIDENCE;
    } else {
        out->coincidence = 1;
        // sigue la posicion porque el orden de T1 y T2 puede cambiar
        uint8_t same_target = fusion->active &&
            best_distance <= (int64_t)PERSON_TARGET_GATE_MM * PERSON_TARGET_GATE_MM;
        if (!same_target || (new_frame &&
            input->frame_ms - fusion->last_frame_ms > PERSON_MAX_FRAME_GAP_MS)) {
            fusion->since_ms = input->frame_ms;
            fusion->frames = 1;
            fusion->active = 1;
        } else if (new_frame && fusion->frames < UINT8_MAX) fusion->frames++;
        if (new_frame || !same_target) {
            fusion->x = input->targets[best].x;
            fusion->y = input->targets[best].y;
        }
        uint32_t elapsed = input->frame_ms - fusion->since_ms;
        out->confirm_ms = elapsed > UINT16_MAX ? UINT16_MAX : (uint16_t)elapsed;
        // confirma solo cuando la coincidencia se mantiene durante el tiempo requerido
        out->state = elapsed >= PERSON_CONFIRM_MS && fusion->frames >= 3U ?
                     PERSON_PROBABLE : PERSON_CANDIDATE;
    }
    if (new_frame) {
        fusion->last_frame_ms = input->frame_ms;
        fusion->seen_frame = 1;
    }
}

const char *PersonFusion_StateName(PersonState_t state) {
    switch (state) {
        case PERSON_NO_EVIDENCE: return "sin_indicios";
        case PERSON_CANDIDATE: return "candidato";
        case PERSON_PROBABLE: return "persona_probable";
        default: return "datos_insuficientes";
    }
}
