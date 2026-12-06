#include "ld_brake.h"

LdBrakeResult_t LdBrake_Update(LdBrake_t *state, const LdBrakeFrame_t frames[LD_BRAKE_RADARS]) {
    LdBrakeResult_t result = {.blocked = 0, .reason = LD_BRAKE_CLEAR, .radar = -1};
    for (uint32_t r = 0; r < LD_BRAKE_RADARS; ++r) {
        const LdBrakeFrame_t *frame = &frames[r];
        LdBrakeReason_t reason = LD_BRAKE_CLEAR;
        if (!frame->received) reason = LD_BRAKE_NO_DATA;
        else if (frame->age_ms > LD_BRAKE_MAX_AGE_MS) reason = LD_BRAKE_STALE;
        else {
            // compara la distancia radial sin esperar la matriz ni el filtro de objetivos
            for (uint32_t i = 0; i < frame->count && i < LD_BRAKE_TARGETS; ++i) {
                int64_t x = frame->targets[i].x, y = frame->targets[i].y;
                if (x * x + y * y < (int64_t)LD_BRAKE_DISTANCE_MM * LD_BRAKE_DISTANCE_MM) {
                    reason = LD_BRAKE_TARGET;
                    break;
                }
            }
        }
        if (reason != LD_BRAKE_CLEAR) state->clear[r] = 0;
        else if (!state->seen[r] || state->checked[r] != frame->stamp) {
            if (state->clear[r] < LD_BRAKE_CLEAR_SAMPLES) ++state->clear[r];
        }
        state->seen[r] = frame->received;
        state->checked[r] = frame->stamp;
        if (reason == LD_BRAKE_CLEAR && state->clear[r] < LD_BRAKE_CLEAR_SAMPLES) {
            reason = LD_BRAKE_CONFIRMING;
        }
        // da prioridad al objetivo cercano y conserva los fallos de cualquiera de los radares
        if (reason != LD_BRAKE_CLEAR &&
            (!result.blocked || reason == LD_BRAKE_TARGET || result.reason == LD_BRAKE_CONFIRMING)) {
            result = (LdBrakeResult_t){.blocked = 1, .reason = reason, .radar = (int8_t)r};
        }
    }
    return result;
}

const char *LdBrake_ReasonName(LdBrakeReason_t reason) {
    switch (reason) {
    case LD_BRAKE_NO_DATA: return "sin_datos";
    case LD_BRAKE_STALE: return "lectura_caducada";
    case LD_BRAKE_TARGET: return "objetivo_cercano";
    case LD_BRAKE_CONFIRMING: return "confirmando_despejado";
    case LD_BRAKE_CLEAR: return "libre";
    default: return "sin_datos";
    }
}
