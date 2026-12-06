#ifndef INC_PERSON_FUSION_H_
#define INC_PERSON_FUSION_H_

#include <stdint.h>

#define PERSON_MAX_TARGETS 6U
#define PERSON_PIXEL_COUNT 64U
// exige 3 grados de diferencia respecto al fondo
#define PERSON_HEAT_DELTA_CC 300
// exige pixeles vecinos sin contar diagonales
#define PERSON_MIN_HOT_PIXELS 2U
// pide una coincidencia continua antes de marcar persona probable
#define PERSON_CONFIRM_MS 400U
#define PERSON_MAX_AGE_MS 300U
#define PERSON_MAX_SKEW_MS 150U
#define PERSON_MAX_FRAME_GAP_MS 250U
#define PERSON_TARGET_GATE_MM 600

#define PERSON_THERMAL_FOV_DEG 60.0f
#define PERSON_THERMAL_YAW_DEG 0.0f
// ajusta la orientacion en giros de 90 grados
#define PERSON_THERMAL_ROTATION 0U
// invierte izquierda y derecha al ponerlo en 1
#define PERSON_THERMAL_MIRROR 0U
#define PERSON_COLUMN_MARGIN 1U

typedef enum {
    PERSON_INSUFFICIENT,
    PERSON_NO_EVIDENCE,
    PERSON_CANDIDATE,
    PERSON_PROBABLE
} PersonState_t;

typedef struct { int16_t x, y; } PersonTarget_t;

typedef struct {
    uint32_t now_ms, frame_ms, radar_age_ms;
    uint8_t radar_ok, thermal_ok, count;
    PersonTarget_t targets[PERSON_MAX_TARGETS];
    // recibe las temperaturas en centesimas de grado
    int32_t pixels[PERSON_PIXEL_COUNT];
} PersonFusionInput_t;

typedef struct {
    PersonState_t state;
    uint32_t updated_ms;
    int32_t background_cc;
    uint16_t confirm_ms;
    uint8_t radar, heat, coincidence, hot_columns;
    // usa -1 cuando no hay un objetivo dentro del campo termico
    int8_t radar_column;
} PersonFusionResult_t;

typedef struct {
    PersonFusionResult_t result;
    uint32_t last_frame_ms, since_ms;
    int16_t x, y;
    uint8_t seen_frame, active, frames;
} PersonFusion_t;

void PersonFusion_Init(PersonFusion_t *fusion);
void PersonFusion_Update(PersonFusion_t *fusion, const PersonFusionInput_t *input);
const char *PersonFusion_StateName(PersonState_t state);

#endif
