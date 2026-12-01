#include "vde_droop.h"

// Longest time in band that still matters (S4 is "> 60 s")
#define VDE_BAND_TIME_SAT_MS 60001u

void vde_droop_init(vde_droop_t *d, vde_nominal_t nominal) {
    // Table 7.1 limits (L+ to L-)
    d->band_U1 = 400.0f;
    d->band_U2 = (nominal == VDE_NOMINAL_540V) ? 485.0f : 620.0f;
    d->band_U3 = 750.0f;
    d->band_U4 = 800.0f;
    d->band_U5 = 880.0f;
    d->band_U6 = 2000.0f;

    // Start pre-charging only in the nominal band B3. Table 7.1: in B2 "loads
    // have to be reduced", so a load sector should not be added there.
    d->start_Umin = d->band_U2;
    d->start_Umax = d->band_U3;

    // VDE 10.3.5: no current outside Umin < u < Umax. U1 and U4 are the widest
    // limits Table 10.3 allows; breakers disconnect beyond them (section 7.1.5).
    d->load_Umin = d->band_U1;
    d->load_Umax = d->band_U4;
    d->load_Imax = 0.0f;            // Rating of the connected device: must be set
    d->load_Imin = 0.0f;
    d->load_reduction = false;      // Figure 10.11 unless the device supports reduction
    d->load_US = d->band_U1;        // Fig. 10.12: consumption reduced across B2, where
    d->load_US_full = d->band_U2;   // "loads have to be reduced" (lowest gain, Table 7.1)
    d->load_UQ_full = d->band_U3;   // Fig. 10.12: feed-back reduced across B4, where
    d->load_UQ = d->band_U4;        // "devices may reduce their power" (Table 7.1)
    d->filter_TFZ_s = 0.0f;         // Table 10.4 gives ranges only: no filter by default
    d->filter_TFN_s = 0.0f;

    // Load shedding: off until the site sets a priority
    d->shed_enable = false;
    d->shed_U = d->band_U2;
    d->shed_delay_ms = 1;
    d->shed_hyst_U = 0.0f;
    d->reconnect_delay_ms = 0;
    d->auto_reconnect = false;

    d->started = false;
    d->band_start_ms = 0;
    d->low_active = false;
    d->low_start_ms = 0;
    d->shed_active = false;
    d->high_active = false;
    d->high_start_ms = 0;
    d->auto_start_pending = false;
    d->filter_in = 0.0f;
    d->filter_tick_ms = 0;

    d->band = VDE_BAND_1_BLACKOUT;
    d->opstate = VDE_OPSTATE_A1_BLACKOUT;
    d->precharge_permitted = false;
    d->shed_request = false;
    d->load_release = false;
    d->u_filtered = 0.0f;
    d->i_sink_max = 0.0f;
    d->i_source_max = 0.0f;
    d->p_sink_max = 0.0f;
    d->p_source_max = 0.0f;
}

bool vde_droop_config_valid(const vde_droop_t *d) {
    bool ok;

    // Table 7.1: U1 < U2 < U3 < U4 < U5 < U6
    ok = (d->band_U1 > 0.0f) && (d->band_U1 < d->band_U2) && (d->band_U2 < d->band_U3) &&
         (d->band_U3 < d->band_U4) && (d->band_U4 < d->band_U5) && (d->band_U5 < d->band_U6);

    // Start window inside B2..B4, where smart breakers are active (section 7.1.5)
    ok = ok && (d->start_Umin >= d->band_U1) && (d->start_Umin <= d->start_Umax) &&
         (d->start_Umax <= d->band_U4);

    // Operating range within U1..U4, as Table 10.3 asks of droop curves
    ok = ok && (d->load_Umin >= d->band_U1) && (d->load_Umin < d->load_Umax) &&
         (d->load_Umax <= d->band_U4) && (d->load_Imax >= 0.0f) && (d->load_Imin <= 0.0f);
    if (d->load_reduction) {
        ok = ok && (d->load_US >= d->load_Umin) && (d->load_US < d->load_US_full) &&
             (d->load_US_full <= d->load_Umax);
        ok = ok && (d->load_UQ_full >= d->load_Umin) && (d->load_UQ_full < d->load_UQ) &&
             (d->load_UQ <= d->load_Umax);
    }

    // Table 10.4: TFZ >= 0, TFN >= TFZ
    ok = ok && (d->filter_TFZ_s >= 0.0f) && (d->filter_TFN_s >= d->filter_TFZ_s);

    // Shed only in B2 (Table 7.1). A restarted sector must not be shed at once,
    // and recovery must be reachable inside the start window.
    if (d->shed_enable) {
        ok = ok && (d->shed_U >= d->band_U1) && (d->shed_U <= d->band_U2) &&
             (d->shed_hyst_U >= 0.0f) && (d->start_Umin >= d->shed_U) &&
             ((d->shed_U + d->shed_hyst_U) <= d->start_Umax);
    }
    return ok;
}

vde_band_t vde_droop_band(const vde_droop_t *d, float u) {
    vde_band_t band;

    // Not-a-number fails every comparison and lands in B7 (assume the worst)
    if (u < d->band_U1) {
        band = VDE_BAND_1_BLACKOUT;
    }
    else if (u < d->band_U2) {
        band = VDE_BAND_2_EMERGENCY;
    }
    else if (u <= d->band_U3) {
        band = VDE_BAND_3_NOMINAL;
    }
    else if (u <= d->band_U4) {
        band = VDE_BAND_4_OVERVOLTAGE;
    }
    else if (u <= d->band_U5) {
        band = VDE_BAND_5_TEMP_OVERVOLT;
    }
    else if (u <= d->band_U6) {
        band = VDE_BAND_6_OVP;
    }
    else {
        band = VDE_BAND_7_FORBIDDEN;
    }
    return band;
}

vde_opstate_t vde_droop_opstate(vde_band_t band, uint32_t time_in_band_ms) {
    // =========================================================================
    // VDE SPEC 90037 TABLE 7.2: operating state by voltage band (rows B1..B7)
    // and time spent in that band (columns S1 < 50us, S2 50us..1ms,
    // S3a 1ms..5s, S3b 5s..60s, S4 > 60s). Cells the table colours but does
    // not label continue the state to their left (B1/S4 = A1, B6 and B7 = A7).
    // =========================================================================
    static const vde_opstate_t table[7][5] = {
        /* B1 */ { VDE_OPSTATE_A4_ABNORMAL,   VDE_OPSTATE_A2_UNDERVOLTAGE, VDE_OPSTATE_A1_BLACKOUT,
                   VDE_OPSTATE_A1_BLACKOUT,   VDE_OPSTATE_A1_BLACKOUT },
        /* B2 */ { VDE_OPSTATE_A4_ABNORMAL,   VDE_OPSTATE_A4_ABNORMAL,     VDE_OPSTATE_A2_UNDERVOLTAGE,
                   VDE_OPSTATE_A2_UNDERVOLTAGE, VDE_OPSTATE_A2_UNDERVOLTAGE },
        /* B3 */ { VDE_OPSTATE_A3_NORMAL,     VDE_OPSTATE_A3_NORMAL,       VDE_OPSTATE_A3_NORMAL,
                   VDE_OPSTATE_A3_NORMAL,     VDE_OPSTATE_A3_NORMAL },
        /* B4 */ { VDE_OPSTATE_A3_NORMAL,     VDE_OPSTATE_A3_NORMAL,       VDE_OPSTATE_A3_NORMAL,
                   VDE_OPSTATE_A4_ABNORMAL,   VDE_OPSTATE_A5_OVERVOLTAGE },
        /* B5 */ { VDE_OPSTATE_A4_ABNORMAL,   VDE_OPSTATE_A5_OVERVOLTAGE,  VDE_OPSTATE_A5_OVERVOLTAGE,
                   VDE_OPSTATE_A7_PROHIBITED, VDE_OPSTATE_A7_PROHIBITED },
        /* B6 */ { VDE_OPSTATE_A6_OVP_ACTIVE, VDE_OPSTATE_A7_PROHIBITED,   VDE_OPSTATE_A7_PROHIBITED,
                   VDE_OPSTATE_A7_PROHIBITED, VDE_OPSTATE_A7_PROHIBITED },
        /* B7 */ { VDE_OPSTATE_A7_PROHIBITED, VDE_OPSTATE_A7_PROHIBITED,   VDE_OPSTATE_A7_PROHIBITED,
                   VDE_OPSTATE_A7_PROHIBITED, VDE_OPSTATE_A7_PROHIBITED }
    };
    vde_opstate_t state;
    uint32_t col;

    // A millisecond tick cannot show t < 50us (S1): a sampled band starts in
    // S2, which is never milder than S1. Where two ranges share a limit (1 ms,
    // 5 s), the later range applies.
    if (time_in_band_ms < 1u) {
        col = 1u;                   // S2
    }
    else if (time_in_band_ms < 5000u) {
        col = 2u;                   // S3a
    }
    else if (time_in_band_ms <= 60000u) {
        col = 3u;                   // S3b
    }
    else {
        col = 4u;                   // S4
    }

    if ((band >= VDE_BAND_1_BLACKOUT) && (band <= VDE_BAND_7_FORBIDDEN)) {
        state = table[(uint32_t)band - 1u][col];
    }
    else {
        state = VDE_OPSTATE_A7_PROHIBITED; // Unknown band: assume the worst
    }
    return state;
}

void vde_droop_load_limits(const vde_droop_t *d, float u, float *i_sink_max, float *i_source_max) {
    float sink = 0.0f;
    float source = 0.0f;

    // VDE 10.3.5 / Figure 10.11: no current at all outside Umin < u < Umax
    if ((u > d->load_Umin) && (u < d->load_Umax)) {
        sink = d->load_Imax;
        source = d->load_Imin;

        if (d->load_reduction) {
            // Figure 10.12: consumption limit rises with slope GS from 0 at US to Imax
            if (u <= d->load_US) {
                sink = 0.0f;
            }
            else if (u < d->load_US_full) {
                sink = d->load_Imax * (u - d->load_US) / (d->load_US_full - d->load_US);
            }
            else {
                // Full consumption limit
            }

            // Figure 10.12: feed-back limit falls with slope GQ from Imin to 0 at UQ
            if (u >= d->load_UQ) {
                source = 0.0f;
            }
            else if (u > d->load_UQ_full) {
                source = d->load_Imin * (d->load_UQ - u) / (d->load_UQ - d->load_UQ_full);
            }
            else {
                // Full feed-back limit
            }
        }
    }

    *i_sink_max = sink;
    *i_source_max = source;
}

// Figure 10.8 input filter (1 + s*TFZ) / (1 + s*TFN), backward Euler
static float vde_droop_filter(vde_droop_t *d, float u, uint32_t now_ms) {
    float y = u;

    if (d->filter_TFN_s > 0.0f) {
        uint32_t dt_ms = now_ms - d->filter_tick_ms;
        float dt_s = (float)dt_ms * 0.001f;
        y = ((d->filter_TFN_s * d->u_filtered) + (d->filter_TFZ_s * (u - d->filter_in)) + (dt_s * u)) /
            (d->filter_TFN_s + dt_s);
    }
    d->filter_in = u;
    d->filter_tick_ms = now_ms;
    return y;
}

void vde_droop_tick(vde_droop_t *d, vde_context_t *fsm) {
    uint32_t now = fsm->current_tick_ms;
    float u = fsm->Ua;
    vde_band_t band = vde_droop_band(d, u);
    bool connected = (fsm->state == VDE_STATE_2_PRECHARGING) ||
                     (fsm->state == VDE_STATE_3_MAIN_CHARGING) ||
                     (fsm->state == VDE_STATE_4_NORMAL_OP);
    bool faulted = (fsm->state >= VDE_STATE_5_ERR_VOLTAGE);
    float sink = 0.0f;
    float source = 0.0f;

    // =========================================================================
    // BAND AND OPERATING STATE (Table 7.1, Table 7.2)
    // =========================================================================
    if ((!d->started) || (band != d->band)) {
        d->band = band;
        d->band_start_ms = now;
    }
    else if ((now - d->band_start_ms) > VDE_BAND_TIME_SAT_MS) {
        d->band_start_ms = now - VDE_BAND_TIME_SAT_MS; // Saturate so the timer never wraps
    }
    else {
        // Same band: time keeps running
    }
    d->opstate = vde_droop_opstate(band, now - d->band_start_ms);

    if (!d->started) {
        d->started = true;
        d->filter_in = u;
        d->filter_tick_ms = now;
        d->u_filtered = u;
    }
    else {
        d->u_filtered = vde_droop_filter(d, u, now);
    }

    // =========================================================================
    // LOAD SHEDDING AND RECOVERY (Table 7.1 B2, Section 7.4.3 A2, Section 9.8)
    // =========================================================================
    d->shed_request = false;

    if (u < d->shed_U) {
        if (!d->low_active) {
            d->low_active = true;
            d->low_start_ms = now;
        }
    }
    else {
        d->low_active = false;
    }

    if (connected) {
        d->auto_start_pending = false;       // Start consumed by the FSM
    }

    if (faulted) {
        // Fault recovery stays manual (reset, then start command): withdraw
        // a start this module issued that the FSM has not consumed yet
        if (d->auto_start_pending) {
            fsm->cmd_start_precharge = false;
            d->auto_start_pending = false;
        }
        d->shed_active = false;
        d->high_active = false;
    }
    else if (d->shed_enable && connected && d->low_active &&
             (now - d->low_start_ms) >= d->shed_delay_ms) {
        fsm->cmd_disconnect = true;
        d->shed_request = true;
        d->shed_active = true;
        d->high_active = false;
    }
    else if (d->shed_active && !connected) {
        // Recovered: above the hysteresis and inside the start window
        if ((u >= (d->shed_U + d->shed_hyst_U)) && (u >= d->start_Umin) && (u <= d->start_Umax)) {
            if (!d->high_active) {
                d->high_active = true;
                d->high_start_ms = now;
            }
            if ((now - d->high_start_ms) >= d->reconnect_delay_ms) {
                d->shed_active = false;
                d->high_active = false;
                if (d->auto_reconnect) {
                    fsm->cmd_start_precharge = true; // Section 9.7: voltage-triggered start
                    d->auto_start_pending = true;
                }
            }
        }
        else {
            d->high_active = false;
        }
    }
    else {
        // Nothing to do this tick
    }

    // =========================================================================
    // PRE-CHARGE START WINDOW (default B3)
    // =========================================================================
    d->precharge_permitted = (u >= d->start_Umin) && (u <= d->start_Umax) && !d->shed_active;
    fsm->inhibit_precharge = !d->precharge_permitted;

    // =========================================================================
    // OPERATING RANGE OF THE CONNECTED DEVICE (Section 10.3.5)
    // Released only in normal operation: 9.4 (RF = 1 after pre-charging) and
    // 9.7 (load during pre-charging must be limited).
    // =========================================================================
    d->load_release = (fsm->state == VDE_STATE_4_NORMAL_OP) && !d->shed_request;
    if (d->load_release) {
        vde_droop_load_limits(d, d->u_filtered, &sink, &source);
    }
    d->i_sink_max = sink;
    d->i_source_max = source;
    d->p_sink_max = d->u_filtered * sink;
    d->p_source_max = d->u_filtered * source;
}
