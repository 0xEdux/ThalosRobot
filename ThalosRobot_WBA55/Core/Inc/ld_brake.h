#ifndef INC_LD_BRAKE_H_
#define INC_LD_BRAKE_H_

#include <stdint.h>

#define LD_BRAKE_RADARS 2U
#define LD_BRAKE_TARGETS 3U
#define LD_BRAKE_DISTANCE_MM 2000U
#define LD_BRAKE_MAX_AGE_MS 300U
#define LD_BRAKE_CLEAR_SAMPLES 2U

typedef struct {
    int16_t x, y;
} LdBrakeTarget_t;

typedef struct {
    uint32_t stamp, age_ms;
    uint8_t received, count;
    LdBrakeTarget_t targets[LD_BRAKE_TARGETS];
} LdBrakeFrame_t;

typedef enum {
    LD_BRAKE_NO_DATA,
    LD_BRAKE_STALE,
    LD_BRAKE_TARGET,
    LD_BRAKE_CONFIRMING,
    LD_BRAKE_CLEAR
} LdBrakeReason_t;

typedef struct {
    uint32_t checked[LD_BRAKE_RADARS];
    uint8_t seen[LD_BRAKE_RADARS], clear[LD_BRAKE_RADARS];
} LdBrake_t;

typedef struct {
    uint8_t blocked;
    LdBrakeReason_t reason;
    int8_t radar;
} LdBrakeResult_t;

// el estado comienza en cero y cada trama conserva la fecha real de recepcion
LdBrakeResult_t LdBrake_Update(LdBrake_t *state, const LdBrakeFrame_t frames[LD_BRAKE_RADARS]);
const char *LdBrake_ReasonName(LdBrakeReason_t reason);

#endif
