#include "app_identify.h"
#include "config.h"
#include <math.h>
#include <stddef.h>

#define PERIOD_TICKS 10000U
#define RAMP_TICKS 1000U
#define EDGE_TICKS 10U
#define PULSE_TICKS 120U /* 20 ms up + 200 ms plateau + 20 ms down */
#define REST_TICKS 10000U

static app_identify_snapshot_t state;
#if APP_IDENTIFICATION_ENABLE
static bool recording;
static uint32_t heartbeat_ms, previous_ms, elapsed;
static float anchor, mean, m2, rate_energy;
static float osc_s[10], osc_c[10];
/* sin/cos(2*pi*bin/10000), bins=4,6,9,11,14,18,24,32,44,60. */
static const float step_s[10] = {0.002513271477f,0.003769902255f,0.005654836638f,0.006911448812f,0.008796345989f,0.01130949245f,0.01507907324f,0.02010483833f,0.02764249383f,0.03769018267f};
static const float step_c[10] = {0.9999968417f,0.9999928939f,0.9999840113f,0.9999761157f,0.9999613114f,0.9999360456f,0.9998863043f,0.9997978773f,0.9996178733f,0.9992894726f};
#endif

bool app_identify_active(void)
{
#if !APP_IDENTIFICATION_ENABLE
    return false;
#else
    return state.phase == IDENT_BASELINE || state.phase == IDENT_RUN ||
           state.phase == IDENT_RECOVERY;
#endif
}
app_identify_snapshot_t app_identify_snapshot(void) { return state; }
float app_identify_amplitude(uint8_t profile)
{
#if !APP_IDENTIFICATION_ENABLE
    (void)profile;
    return 0.0f;
#else
    if (profile < 1U || profile > IDENT_PROFILE_MAX) return 0.0f;
    if (profile == 21U || profile == 22U) return 0.018f;
    if (profile >= 17U) return 0.006f;
    if (profile >= 13U) return profile >= 15U ? 0.015f : 0.012f;
    if (profile >= 11U) return 0.018f;
    if (profile >= 9U) return 0.03f;
    return (profile == 3U || profile == 4U || profile >= 7U) ? 0.01f : 0.005f;
#endif
}
void app_identify_init(void)
{
    state = (app_identify_snapshot_t){0};
#if APP_IDENTIFICATION_ENABLE
    recording = false;
    elapsed = heartbeat_ms = previous_ms = 0U;
#endif
}
bool app_identify_configure(uint8_t profile)
{
#if !APP_IDENTIFICATION_ENABLE
    (void)profile;
    return false;
#else
    if (app_identify_active() || profile < 1U || profile > IDENT_PROFILE_MAX) return false;
    state = (app_identify_snapshot_t){.profile=profile, .phase=IDENT_PREPARED};
    return true;
#endif
}
void app_identify_abort(app_identify_reason_t reason)
{
#if !APP_IDENTIFICATION_ENABLE
    (void)reason;
#else
    if (app_identify_active()) {
        state.phase = IDENT_ABORTED;
        state.reason = reason;
        state.applied_nm = 0.0f;
    }
#endif
}
void app_identify_recording(bool healthy)
{
#if !APP_IDENTIFICATION_ENABLE
    (void)healthy;
#else
    recording = healthy;
    if (!healthy) app_identify_abort(IDENT_CAPTURE);
#endif
}
void app_identify_heartbeat(uint32_t now_ms)
{
#if !APP_IDENTIFICATION_ENABLE
    (void)now_ms;
#else
    heartbeat_ms = now_ms;
#endif
}
bool app_identify_start(uint32_t run_id, uint32_t now_ms)
{
#if !APP_IDENTIFICATION_ENABLE
    (void)run_id; (void)now_ms;
    return false;
#else
    if (!recording || !run_id || state.phase != IDENT_PREPARED) return false;
    state.run_id = run_id; state.tick = 0U; state.phase = IDENT_BASELINE;
    state.reason = IDENT_OK;
    state.base_nm = state.requested_nm = state.applied_nm = 0.0f;
    state.baseline_rad = 0.0f;
    mean = m2 = rate_energy = anchor = 0.0f;
    elapsed = 0U; heartbeat_ms = previous_ms = now_ms;
    return true;
#endif
}
#if APP_IDENTIFICATION_ENABLE
static float ramp(uint32_t n, uint32_t length)
{
    /* Smoothstep: exact endpoints, bounded, no sine in ISR. */
    float x = (float)n/(float)length;
    return x*x*(3.0f-2.0f*x);
}
static float pulse(uint32_t n)
{
    if (n >= PULSE_TICKS) return 0.0f;
    if (n < EDGE_TICKS) return ramp(n, EDGE_TICKS);
    if (n >= PULSE_TICKS-EDGE_TICKS) return ramp(PULSE_TICKS-n, EDGE_TICKS);
    return 1.0f;
}
static void oscillator_reset(void)
{
    if (state.profile >= 13U) {
        osc_s[3] = osc_s[7] = osc_s[8] = 0.0f;
        osc_c[3] = osc_c[7] = osc_c[8] = 1.0f;
        return;
    }
    if (state.profile >= 11U) {
        /* Selected bins 11,14,60 retain the existing recurrence constants.
         * Phase A = 0,2*pi/3,4*pi/3; B = pi/2,0,pi.
         * No trig or allocation in the control interrupt. */
        bool phase_b = state.profile == 12U;
        osc_s[3] = phase_b ? 1.0f : 0.0f;
        osc_c[3] = phase_b ? 0.0f : 1.0f;
        osc_s[4] = phase_b ? 0.0f : 0.8660254038f;
        osc_c[4] = phase_b ? 1.0f : -0.5f;
        osc_s[9] = phase_b ? 0.0f : -0.8660254038f;
        osc_c[9] = phase_b ? -1.0f : -0.5f;
        return;
    }
    /* Fixed phases stored as sine/cosine pairs (generated from phi_i below).
     * A: pi*i*(i-1)/10. B: A + 2*pi*((7*i+3)%11)/11.
     * Keeping tables in flash avoids transcendental ISR work. */
    static const float s[2][10] = {
        {0,0,0.5877852523f,0.9510565163f,-0.5877852523f,0,0,0.5877852523f,-0.9510565163f,-0.5877852523f},
        {0.9898214419f,-0.5406408175f,-0.7919022459f,0.1139914099f,0.4917329246f,0.2817325568f,-0.5406408175f,-0.884432931f,0.8563490303f,-0.5877852523f}
    };
    static const float c[2][10] = {
        {1,1,0.8090169944f,-0.3090169944f,-0.8090169944f,1,-1,0.8090169944f,0.3090169944f,-0.8090169944f},
        {-0.1423148383f,0.8412535328f,-0.6106478796f,-0.9934817353f,-0.8707460771f,-0.9594929736f,-0.8412535328f,0.4666673232f,0.5163974616f,-0.8090169944f}
    };
    unsigned p = (state.profile == 6U || state.profile == 8U || state.profile == 10U) ? 1U : 0U;
    for (unsigned i=0; i<10U; ++i) { osc_s[i]=s[p][i]; osc_c[i]=c[p][i]; }
}
static float multisine(uint32_t n)
{
    if (n % PERIOD_TICKS == 0U) oscillator_reset();
    float sum=0.0f;
    if (state.profile >= 13U) {
        unsigned target = (state.profile == 13U || state.profile == 15U) ? 7U : 8U;
        float anchor_weight = state.profile >= 15U ? 0.4f : 0.5f;
        sum = anchor_weight*osc_s[3] + (1.0f-anchor_weight)*osc_s[target];
        const unsigned index[2] = {3U, target};
        for (unsigned j=0; j<2U; ++j) {
            unsigned i=index[j];
            float sn=osc_s[i]*step_c[i]+osc_c[i]*step_s[i];
            osc_c[i]=osc_c[i]*step_c[i]-osc_s[i]*step_s[i];
            osc_s[i]=sn;
        }
        return sum;
    }
    if (state.profile >= 11U) {
        static const unsigned bins_index[3] = {3U, 4U, 9U};
        for (unsigned j=0; j<3U; ++j) {
            unsigned i=bins_index[j];
            sum += osc_s[i];
            float sn=osc_s[i]*step_c[i]+osc_c[i]*step_s[i];
            osc_c[i]=osc_c[i]*step_c[i]-osc_s[i]*step_s[i];
            osc_s[i]=sn;
        }
        /* 18 mNm / 3 = 6 mNm per tone. Full float recurrence peak and
         * spectral leakage are checked by host tests for both phase sets. */
        return sum/3.0f;
    }
    for (unsigned i=0; i<10U; ++i) {
        sum += osc_s[i];
        float sn = osc_s[i]*step_c[i] + osc_c[i]*step_s[i];
        osc_c[i] = osc_c[i]*step_c[i] - osc_s[i]*step_s[i];
        osc_s[i] = sn;
    }
    /* Conservative l1 normalization plus floating-point margin; never clip. */
    return sum/10.01f;
}

static float phase_blocks(uint32_t tick)
{
    const uint32_t first = IDENT_BLOCK_BACKGROUND_TICKS;
    const uint32_t stride = IDENT_BLOCK_TONE_TICKS + IDENT_BLOCK_BACKGROUND_TICKS;
    const bool amplitude_test = state.profile == 21U;
    const uint32_t count = amplitude_test ? 4U : 2U;
    const uint32_t end = amplitude_test ? IDENT_AMPLITUDE_END_TICKS : IDENT_BLOCK_END_TICKS;
    if (tick >= end) {
        state.phase = IDENT_DONE;
        return 0.0f;
    }
    uint32_t block = tick / stride;
    uint32_t start = first + block * stride;
    if (block >= count || tick < start || tick >= start + IDENT_BLOCK_TONE_TICKS) {
        state.phase = IDENT_RECOVERY;
        return 0.0f;
    }
    state.phase = IDENT_RUN;
    uint32_t n = tick - start;
    unsigned i = (amplitude_test || state.profile == 17U || state.profile == 19U) ? 3U : 4U;
    bool reverse = state.profile == 19U || state.profile == 20U;
    bool negative = amplitude_test ? block >= 2U : reverse != (block == 1U);
    if (n % PERIOD_TICKS == 0U) { osc_s[i] = 0.0f; osc_c[i] = 1.0f; }
    /* Unit-circle correction avoids single-tone recurrence growth. A tiny
     * floating-point margin retains the declared peak bound without clipping. */
    float v = osc_s[i] / 1.00001f;
    float sn = osc_s[i]*step_c[i] + osc_c[i]*step_s[i];
    float cn = osc_c[i]*step_c[i] - osc_s[i]*step_s[i];
    float correction = 0.5f*(3.0f - sn*sn - cn*cn);
    osc_s[i] = sn*correction; osc_c[i] = cn*correction;
    if (n < RAMP_TICKS) v *= ramp(n, RAMP_TICKS);
    else if (n >= 3U*PERIOD_TICKS)
        v *= ramp(IDENT_BLOCK_TONE_TICKS-n, RAMP_TICKS);
    /* app_identify_amplitude is the maximum over the whole experiment. */
    if (amplitude_test && (block == 0U || block == 3U)) v /= 3.0f;
    return negative ? -v : v;
}
#endif
float app_identify_update(float roll, float rate, float rpm, float base_nm,
                         float limit, bool ref_clipped, uint32_t now_ms)
{
#if !APP_IDENTIFICATION_ENABLE
    (void)roll; (void)rate; (void)rpm; (void)base_nm;
    (void)limit; (void)ref_clipped; (void)now_ms;
    return 0.0f;
#else
    state.base_nm = base_nm;
    state.requested_nm = state.applied_nm = 0.0f;
    if (!app_identify_active()) return 0.0f;
    state.tick = elapsed;
    if (!isfinite(roll) || !isfinite(rate) || !isfinite(rpm) ||
        !isfinite(base_nm) || !isfinite(limit) || limit <= 0.0f) {
        app_identify_abort(IDENT_NONFINITE); return 0.0f;
    }
    if ((uint32_t)(now_ms-heartbeat_ms) > IDENT_HEARTBEAT_MS) {
        app_identify_abort(IDENT_HEARTBEAT); return 0.0f;
    }
    uint32_t dt = now_ms-previous_ms;
    previous_ms=now_ms;
    if (elapsed && (dt < 1U || dt > 3U)) { app_identify_abort(IDENT_TIMING); return 0.0f; }
    if (!elapsed) anchor=roll;
    float origin = elapsed < IDENT_BASELINE_TICKS ? anchor : state.baseline_rad;
    if (fabsf(roll-origin) >= IDENT_ROLL_LIMIT_RAD) app_identify_abort(IDENT_ANGLE);
    else if (fabsf(rate) >= IDENT_RATE_LIMIT_RAD_S) app_identify_abort(IDENT_RATE);
    else if (fabsf(rpm) >= IDENT_SPEED_LIMIT_RPM) app_identify_abort(IDENT_SPEED);
    else if (fabsf(base_nm) >= IDENT_BASE_TORQUE_LIMIT_NM) app_identify_abort(IDENT_TORQUE);
    else if (ref_clipped) app_identify_abort(IDENT_REFERENCE);
    if (!app_identify_active()) return 0.0f;
    if (elapsed < IDENT_BASELINE_TICKS) {
        float delta=roll-mean;
        mean += delta/(float)(elapsed+1U); m2 += delta*(roll-mean);
        rate_energy += rate*rate;
        state.baseline_rad=mean;
        if (elapsed+1U == IDENT_BASELINE_TICKS &&
            (m2/IDENT_BASELINE_TICKS > IDENT_BASELINE_STD_RAD*IDENT_BASELINE_STD_RAD ||
             rate_energy/IDENT_BASELINE_TICKS > IDENT_BASELINE_RATE_RMS*IDENT_BASELINE_RATE_RMS))
            app_identify_abort(IDENT_UNSTEADY);
    } else {
        uint32_t n=elapsed-IDENT_BASELINE_TICKS;
        float v=0.0f;
        if (state.profile >= 17U) {
            v=phase_blocks(elapsed);
        } else if (state.profile <= 4U) {
            uint32_t second=PULSE_TICKS+REST_TICKS;
            if (n < PULSE_TICKS) { state.phase=IDENT_RUN; v=pulse(n); }
            else if (n < second) state.phase=IDENT_RECOVERY;
            else if (n < second+PULSE_TICKS) { state.phase=IDENT_RUN; v=-pulse(n-second); }
            else if (n < second+PULSE_TICKS+REST_TICKS) state.phase=IDENT_RECOVERY;
            else state.phase=IDENT_DONE;
            if (state.profile == 2U || state.profile == 4U) v=-v;
        } else {
            uint32_t end=(state.profile >= 11U ? IDENT_FOCUSED_CYCLES : 4U)*PERIOD_TICKS;
            if (n < end+RAMP_TICKS) {
                state.phase=IDENT_RUN;
                v=multisine(n);
                if (n < RAMP_TICKS) v*=ramp(n,RAMP_TICKS);
                else if (n >= end) v*=ramp(end+RAMP_TICKS-n,RAMP_TICKS);
            } else if (n < end+RAMP_TICKS+REST_TICKS) state.phase=IDENT_RECOVERY;
            else state.phase=IDENT_DONE;
        }
        state.requested_nm=v*app_identify_amplitude(state.profile);
        if (!isfinite(state.requested_nm) ||
            fabsf(state.requested_nm) > app_identify_amplitude(state.profile))
            app_identify_abort(IDENT_NONFINITE);
        else if (fabsf(base_nm+state.requested_nm) >= limit)
            app_identify_abort(IDENT_TORQUE);
        else state.applied_nm=state.requested_nm;
    }
    ++elapsed;
    return state.applied_nm;
#endif
}
