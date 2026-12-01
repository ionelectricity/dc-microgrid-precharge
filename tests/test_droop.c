#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "vde_precharge_fsm.h"
#include "vde_droop.h"
#include "check.h"

/* Host tests for vde_droop: Table 7.1 bands, Table 7.2 operating states, the
 * Figure 10.11 / 10.12 operating range, the Table 10.4 filter, the pre-charge
 * start window, priority shedding and reconnection through pre-charge. */

#define STEP_MS    10u
#define TRACE_LEN  64

// =============================================================================
// PURE FUNCTIONS
// =============================================================================

static void test_defaults_valid(void) {
    vde_droop_t d;
    vde_droop_init(&d, VDE_NOMINAL_650V);
    CHECK(vde_droop_config_valid(&d));
    CHECK_NEAR(d.band_U1, 400.0f, 0.0f);
    CHECK_NEAR(d.band_U2, 620.0f, 0.0f);
    CHECK_NEAR(d.band_U3, 750.0f, 0.0f);
    CHECK_NEAR(d.band_U4, 800.0f, 0.0f);
    CHECK_NEAR(d.band_U5, 880.0f, 0.0f);
    CHECK_NEAR(d.band_U6, 2000.0f, 0.0f);
    CHECK(d.shed_enable == false);
    CHECK(d.auto_reconnect == false);
    CHECK(d.load_reduction == false);

    d.shed_enable = true;                       // Shedding defaults are valid too
    d.load_reduction = true;
    CHECK(vde_droop_config_valid(&d));

    vde_droop_init(&d, VDE_NOMINAL_540V);
    CHECK_NEAR(d.band_U2, 485.0f, 0.0f);
    CHECK_NEAR(d.start_Umin, 485.0f, 0.0f);
    CHECK(vde_droop_config_valid(&d));
}

static void test_config_rejects(void) {
    vde_droop_t d;

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.band_U2 = 760.0f;                         // U2 > U3
    CHECK(!vde_droop_config_valid(&d));

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.start_Umax = 850.0f;                      // Start above U4
    CHECK(!vde_droop_config_valid(&d));

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.load_Umin = 350.0f;                       // Below U1 (Table 10.3: U1 <= Umin)
    CHECK(!vde_droop_config_valid(&d));

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.load_Imin = 5.0f;                         // Feed-back limit must be <= 0
    CHECK(!vde_droop_config_valid(&d));

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.load_reduction = true;
    d.load_US_full = d.load_US;                 // No slope
    CHECK(!vde_droop_config_valid(&d));

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.filter_TFZ_s = 0.2f;                      // Table 10.4: TFN >= TFZ
    d.filter_TFN_s = 0.1f;
    CHECK(!vde_droop_config_valid(&d));

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.shed_enable = true;
    d.shed_U = 640.0f;                          // Shedding inside B3
    CHECK(!vde_droop_config_valid(&d));

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.shed_enable = true;
    d.start_Umin = 520.0f;                      // Could start below the shed threshold
    CHECK(!vde_droop_config_valid(&d));
    d.shed_enable = false;                      // Fine without shedding (supply sector)
    CHECK(vde_droop_config_valid(&d));
}

static void test_bands(void) {
    vde_droop_t d;
    vde_droop_init(&d, VDE_NOMINAL_650V);
    CHECK(vde_droop_band(&d, 0.0f) == VDE_BAND_1_BLACKOUT);
    CHECK(vde_droop_band(&d, 399.9f) == VDE_BAND_1_BLACKOUT);
    CHECK(vde_droop_band(&d, 400.0f) == VDE_BAND_2_EMERGENCY);
    CHECK(vde_droop_band(&d, 619.9f) == VDE_BAND_2_EMERGENCY);
    CHECK(vde_droop_band(&d, 620.0f) == VDE_BAND_3_NOMINAL);
    CHECK(vde_droop_band(&d, 750.0f) == VDE_BAND_3_NOMINAL);
    CHECK(vde_droop_band(&d, 750.1f) == VDE_BAND_4_OVERVOLTAGE);
    CHECK(vde_droop_band(&d, 800.0f) == VDE_BAND_4_OVERVOLTAGE);
    CHECK(vde_droop_band(&d, 800.1f) == VDE_BAND_5_TEMP_OVERVOLT);
    CHECK(vde_droop_band(&d, 880.0f) == VDE_BAND_5_TEMP_OVERVOLT);
    CHECK(vde_droop_band(&d, 880.1f) == VDE_BAND_6_OVP);
    CHECK(vde_droop_band(&d, 2000.0f) == VDE_BAND_6_OVP);
    CHECK(vde_droop_band(&d, 2000.1f) == VDE_BAND_7_FORBIDDEN);
    CHECK(vde_droop_band(&d, (float)NAN) == VDE_BAND_7_FORBIDDEN);

    vde_droop_init(&d, VDE_NOMINAL_540V);
    CHECK(vde_droop_band(&d, 484.9f) == VDE_BAND_2_EMERGENCY);
    CHECK(vde_droop_band(&d, 485.0f) == VDE_BAND_3_NOMINAL);
    CHECK(vde_droop_band(&d, 540.0f) == VDE_BAND_3_NOMINAL);
}

static void test_opstate_table(void) {
    // Table 7.2, read at the column limits
    CHECK(vde_droop_opstate(VDE_BAND_3_NOMINAL, 0) == VDE_OPSTATE_A3_NORMAL);
    CHECK(vde_droop_opstate(VDE_BAND_3_NOMINAL, 3600000u) == VDE_OPSTATE_A3_NORMAL);

    CHECK(vde_droop_opstate(VDE_BAND_2_EMERGENCY, 0) == VDE_OPSTATE_A4_ABNORMAL);
    CHECK(vde_droop_opstate(VDE_BAND_2_EMERGENCY, 1) == VDE_OPSTATE_A2_UNDERVOLTAGE);
    CHECK(vde_droop_opstate(VDE_BAND_2_EMERGENCY, 120000u) == VDE_OPSTATE_A2_UNDERVOLTAGE);

    CHECK(vde_droop_opstate(VDE_BAND_1_BLACKOUT, 0) == VDE_OPSTATE_A2_UNDERVOLTAGE);
    CHECK(vde_droop_opstate(VDE_BAND_1_BLACKOUT, 1) == VDE_OPSTATE_A1_BLACKOUT);
    CHECK(vde_droop_opstate(VDE_BAND_1_BLACKOUT, 120000u) == VDE_OPSTATE_A1_BLACKOUT);

    CHECK(vde_droop_opstate(VDE_BAND_4_OVERVOLTAGE, 4999) == VDE_OPSTATE_A3_NORMAL);
    CHECK(vde_droop_opstate(VDE_BAND_4_OVERVOLTAGE, 5000) == VDE_OPSTATE_A4_ABNORMAL);
    CHECK(vde_droop_opstate(VDE_BAND_4_OVERVOLTAGE, 60000) == VDE_OPSTATE_A4_ABNORMAL);
    CHECK(vde_droop_opstate(VDE_BAND_4_OVERVOLTAGE, 60001) == VDE_OPSTATE_A5_OVERVOLTAGE);

    CHECK(vde_droop_opstate(VDE_BAND_5_TEMP_OVERVOLT, 0) == VDE_OPSTATE_A5_OVERVOLTAGE);
    CHECK(vde_droop_opstate(VDE_BAND_5_TEMP_OVERVOLT, 4999) == VDE_OPSTATE_A5_OVERVOLTAGE);
    CHECK(vde_droop_opstate(VDE_BAND_5_TEMP_OVERVOLT, 5000) == VDE_OPSTATE_A7_PROHIBITED);

    CHECK(vde_droop_opstate(VDE_BAND_6_OVP, 0) == VDE_OPSTATE_A7_PROHIBITED);
    CHECK(vde_droop_opstate(VDE_BAND_7_FORBIDDEN, 0) == VDE_OPSTATE_A7_PROHIBITED);
}

static void test_limits_without_reduction(void) {
    vde_droop_t d;
    float s;
    float q;
    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.load_Imax = 50.0f;
    d.load_Imin = -40.0f;

    // Figure 10.11: full range strictly inside Umin < u < Umax, nothing outside
    vde_droop_load_limits(&d, 400.0f, &s, &q);
    CHECK_NEAR(s, 0.0f, 0.0f);
    CHECK_NEAR(q, 0.0f, 0.0f);
    vde_droop_load_limits(&d, 400.5f, &s, &q);
    CHECK_NEAR(s, 50.0f, 0.0f);
    CHECK_NEAR(q, -40.0f, 0.0f);
    vde_droop_load_limits(&d, 799.5f, &s, &q);
    CHECK_NEAR(s, 50.0f, 0.0f);
    CHECK_NEAR(q, -40.0f, 0.0f);
    vde_droop_load_limits(&d, 800.0f, &s, &q);
    CHECK_NEAR(s, 0.0f, 0.0f);
    CHECK_NEAR(q, 0.0f, 0.0f);
    vde_droop_load_limits(&d, (float)NAN, &s, &q);
    CHECK_NEAR(s, 0.0f, 0.0f);
    CHECK_NEAR(q, 0.0f, 0.0f);
}

static void test_limits_with_reduction(void) {
    vde_droop_t d;
    float s;
    float q;
    float s_prev = 0.0f;
    float q_prev = -40.0f;
    float u;
    bool monotonic = true;
    bool bounded = true;

    vde_droop_init(&d, VDE_NOMINAL_650V);
    d.load_Imax = 50.0f;
    d.load_Imin = -40.0f;
    d.load_reduction = true;

    // Figure 10.12 with the defaults: consumption 0 A at 400 V to 50 A at 620 V
    // (GS = 50 / 220 A/V), feed-back -40 A at 750 V to 0 A at 800 V (GQ = 0.8 A/V)
    vde_droop_load_limits(&d, 450.0f, &s, &q);
    CHECK_NEAR(s, 50.0f * 50.0f / 220.0f, 1e-3f);
    CHECK_NEAR(q, -40.0f, 0.0f);
    vde_droop_load_limits(&d, 510.0f, &s, &q);
    CHECK_NEAR(s, 25.0f, 1e-3f);
    vde_droop_load_limits(&d, 620.0f, &s, &q);
    CHECK_NEAR(s, 50.0f, 0.0f);
    vde_droop_load_limits(&d, 700.0f, &s, &q);
    CHECK_NEAR(s, 50.0f, 0.0f);
    CHECK_NEAR(q, -40.0f, 0.0f);
    vde_droop_load_limits(&d, 775.0f, &s, &q);
    CHECK_NEAR(s, 50.0f, 0.0f);
    CHECK_NEAR(q, -20.0f, 1e-3f);
    vde_droop_load_limits(&d, 790.0f, &s, &q);
    CHECK_NEAR(q, -8.0f, 1e-3f);

    // Sweep 400..800 V: consumption limit never falls, feed-back limit never grows,
    // both stay within [0, Imax] and [Imin, 0]
    for (u = 395.0f; u <= 805.0f; u += 0.25f) {
        vde_droop_load_limits(&d, u, &s, &q);
        if (s < 0.0f || s > 50.0f || q > 0.0f || q < -40.0f) {
            bounded = false;
        }
        if (u > 400.0f && u < 800.0f) {
            if (s < s_prev - 1e-4f || q < q_prev - 1e-4f) {
                monotonic = false;
            }
            s_prev = s;
            q_prev = q;
        }
    }
    CHECK(bounded);
    CHECK(monotonic);
}

// =============================================================================
// CLOSED LOOP: FSM + DROOP ON A SIMULATED BUS
// =============================================================================

typedef struct {
    vde_context_t f;
    vde_droop_t d;
    vde_state_t trace[TRACE_LEN];   // States entered, in order
    uint32_t trace_ms[TRACE_LEN];
    int n;
    int sheds;                      // shed_request events
    int se_closings;                // SE closed
    int se_hard_closings;           // SE closed with |Ua - Ub| > dU (must stay 0)
} node_t;

// VDE SPEC 90037 section 9 suggested values on a 650 V grid; Umin/Umax at the
// Table 7.1 limits U1 = 400 V and U4 = 800 V (section 7.1.5).
static void node_init(node_t *n) {
    memset(n, 0, sizeof(*n));
    vde_fsm_init(&n->f);
    n->f.thresh_U1      = 520.0f;
    n->f.thresh_Umin    = 400.0f;
    n->f.thresh_Umax    = 800.0f;
    n->f.thresh_Imax    = 100.0f;
    n->f.thresh_IVmax   = 10.0f;
    n->f.thresh_Tmax    = 85.0f;
    n->f.thresh_delta_U = 15.0f;
    n->f.timeout_T1_ms  = 5000;
    n->f.timeout_T2_ms  = 4000;
    n->f.timeout_T3_ms  = 1000;
    n->f.Temp_Rv = 25.0f;
    vde_droop_init(&n->d, VDE_NOMINAL_650V);
    n->d.load_Imax = 50.0f;
    n->d.load_Imin = -40.0f;
}

// One loop iteration at time t with bus voltage ua. The sector is a textbook RC
// model (tau = 106 ms while charging through RV, VDE 9.1 example).
static void node_tick(node_t *n, uint32_t t, float ua) {
    vde_state_t before = n->f.state;
    bool se_before = n->f.se_breaker_closed;
    float diff;

    n->f.Ua = ua;
    if (n->f.se_breaker_closed) {
        n->f.Ub = n->f.Ua;
    }
    else if (n->f.sv_breaker_closed) {
        n->f.Ub += (n->f.Ua - n->f.Ub) * ((float)STEP_MS / 106.0f);
    }
    else if (n->f.active_discharge_on) {
        n->f.Ub -= n->f.Ub * ((float)STEP_MS / 500.0f);
    }
    n->f.current_tick_ms = t;

    vde_droop_tick(&n->d, &n->f);
    vde_fsm_tick(&n->f);

    if (n->d.shed_request) {
        n->sheds++;
    }
    if (!se_before && n->f.se_breaker_closed) {
        n->se_closings++;
        diff = n->f.Ua - n->f.Ub;
        if (diff > n->f.thresh_delta_U || diff < -n->f.thresh_delta_U) {
            n->se_hard_closings++;
        }
    }
    if (n->f.state != before && n->n < TRACE_LEN) {
        n->trace[n->n] = n->f.state;
        n->trace_ms[n->n] = t;
        n->n++;
    }
}

// Runs one node from t0 to t1 (inclusive) at a fixed bus voltage; returns the next time.
static uint32_t node_run(node_t *n, uint32_t t0, uint32_t t1, float ua) {
    uint32_t t = t0;
    while (t <= t1) {
        node_tick(n, t, ua);
        t += STEP_MS;
    }
    return t;
}

// True if the trace from index 'from' contains 2, then 3, then 4.
static bool trace_has_precharge(const node_t *n, int from) {
    int i;
    int step = 0;
    for (i = from; i < n->n; i++) {
        if (step == 0 && n->trace[i] == VDE_STATE_2_PRECHARGING) {
            step = 1;
        }
        else if (step == 1 && n->trace[i] == VDE_STATE_3_MAIN_CHARGING) {
            step = 2;
        }
        else if (step == 2 && n->trace[i] == VDE_STATE_4_NORMAL_OP) {
            step = 3;
        }
        else {
            // Other states between the steps are allowed
        }
    }
    return step == 3;
}

static void test_start_window(void) {
    node_t n;
    uint32_t t;
    node_init(&n);
    n.f.cmd_start_precharge = true;

    // 600 V is B2: the start command stays latched, no pre-charge
    t = node_run(&n, 0, 20000, 600.0f);
    CHECK(n.f.state == VDE_STATE_1_WAITING);
    CHECK(n.d.precharge_permitted == false);
    CHECK(n.f.inhibit_precharge == true);
    CHECK(n.d.band == VDE_BAND_2_EMERGENCY);
    CHECK(n.d.opstate == VDE_OPSTATE_A2_UNDERVOLTAGE);

    // 760 V is B4: still no pre-charge
    t = node_run(&n, t, 30000, 760.0f);
    CHECK(n.f.state == VDE_STATE_1_WAITING);
    CHECK(n.d.opstate == VDE_OPSTATE_A4_ABNORMAL);  // > 5 s in B4

    // Back in B3: T1 runs in full, then the normal sequence
    t = node_run(&n, t, 34990, 650.0f);
    CHECK(n.f.state == VDE_STATE_1_WAITING);    // Last inhibited tick at 30000
    t = node_run(&n, t, 35000, 650.0f);
    CHECK(n.f.state == VDE_STATE_2_PRECHARGING);
    (void)node_run(&n, t, 50000, 650.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    CHECK(trace_has_precharge(&n, 0));
    CHECK(n.se_hard_closings == 0);
}

static void test_release_and_power_limits(void) {
    node_t n;
    uint32_t t;
    bool released_early = false;
    node_init(&n);
    n.d.load_reduction = true;
    n.f.cmd_start_precharge = true;

    for (t = 0; t <= 20000; t += STEP_MS) {
        node_tick(&n, t, 650.0f);
        if (n.d.load_release && n.f.state != VDE_STATE_4_NORMAL_OP) {
            released_early = true;
        }
        if (!n.d.load_release && (n.d.i_sink_max != 0.0f || n.d.i_source_max != 0.0f)) {
            released_early = true;
        }
    }
    CHECK(!released_early);                     // Zero limits until state 4 (VDE 9.4, 9.7)
    CHECK(n.d.load_release);
    CHECK_NEAR(n.d.i_sink_max, 50.0f, 0.0f);
    CHECK_NEAR(n.d.p_sink_max, 650.0f * 50.0f, 1e-2f);
    CHECK_NEAR(n.d.p_source_max, 650.0f * -40.0f, 1e-2f);

    // A dip into B2 (no shedding configured) reduces the consumption limit
    node_tick(&n, t, 510.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    CHECK_NEAR(n.d.i_sink_max, 25.0f, 1e-3f);
    CHECK_NEAR(n.d.p_sink_max, 510.0f * 25.0f, 1e-1f);
}

static void test_filter(void) {
    node_t n;
    uint32_t t;
    float y = 650.0f;
    float err = 0.0f;
    float e;
    const float tfn = 0.1f;
    const float dt = (float)STEP_MS * 0.001f;

    node_init(&n);
    (void)node_run(&n, 0, 100, 650.0f);
    CHECK_NEAR(n.d.u_filtered, 650.0f, 0.0f);   // No filter by default
    node_tick(&n, 110, 600.0f);
    CHECK_NEAR(n.d.u_filtered, 600.0f, 0.0f);

    // TFZ = 0, TFN = 0.1 s: first-order lag, backward Euler
    node_init(&n);
    n.d.filter_TFN_s = tfn;
    CHECK(vde_droop_config_valid(&n.d));
    (void)node_run(&n, 0, 100, 650.0f);
    CHECK_NEAR(n.d.u_filtered, 650.0f, 1e-3f);
    for (t = 110; t <= 1110; t += STEP_MS) {
        node_tick(&n, t, 600.0f);
        y = (tfn * y + dt * 600.0f) / (tfn + dt);
        e = n.d.u_filtered - y;
        if (e < 0.0f) {
            e = -e;
        }
        if (e > err) {
            err = e;
        }
    }
    CHECK(err < 1e-3f);
    CHECK_NEAR(n.d.u_filtered, 600.0f, 0.01f * 50.0f);  // Settled after 10 tau

    // TFZ = TFN: the zero cancels the pole, the output follows the input
    node_init(&n);
    n.d.filter_TFZ_s = 0.1f;
    n.d.filter_TFN_s = 0.1f;
    (void)node_run(&n, 0, 100, 650.0f);
    node_tick(&n, 110, 600.0f);
    CHECK_NEAR(n.d.u_filtered, 600.0f, 1e-3f);
}

static void test_no_shed_by_default(void) {
    node_t n;
    uint32_t t;
    node_init(&n);
    n.f.cmd_start_precharge = true;
    t = node_run(&n, 0, 15000, 650.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    (void)node_run(&n, t, 45000, 600.0f);       // 30 s in B2
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    CHECK(n.sheds == 0);
    CHECK(n.d.opstate == VDE_OPSTATE_A2_UNDERVOLTAGE);
}

static void test_shed_delay_and_timer_reset(void) {
    node_t n;
    uint32_t t;
    int k;
    node_init(&n);
    n.d.shed_enable = true;
    n.d.shed_delay_ms = 200;
    CHECK(vde_droop_config_valid(&n.d));
    n.f.cmd_start_precharge = true;
    t = node_run(&n, 0, 15000, 650.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);

    // Five dips of 150 ms separated by 50 ms in B3: the timer restarts every time
    for (k = 0; k < 5; k++) {
        t = node_run(&n, t, t + 140, 600.0f);
        t = node_run(&n, t, t + 40, 650.0f);
    }
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    CHECK(n.sheds == 0);

    // A dip that lasts: shed when 200 ms have elapsed since the first sample below
    t = node_run(&n, t, t + 190, 600.0f);       // samples at 0..190 ms of the dip
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    node_tick(&n, t, 600.0f);                   // 200 ms
    CHECK(n.sheds == 1);
    CHECK(n.d.shed_request == true);
    CHECK(n.d.load_release == false);
    CHECK_NEAR(n.d.i_sink_max, 0.0f, 0.0f);
    CHECK(n.f.state == VDE_STATE_1_WAITING);
    CHECK(n.f.se_breaker_closed == false && n.f.sv_breaker_closed == false);
    CHECK(n.f.active_discharge_on == true);
}

// Recovery: hysteresis, reconnect delay, T1, then the full pre-charge sequence.
static void test_reconnect_through_precharge(void) {
    node_t n;
    uint32_t t;
    uint32_t t_rec;
    int mark;
    node_init(&n);
    n.d.shed_enable = true;
    n.d.shed_delay_ms = 100;
    n.d.shed_hyst_U = 20.0f;                    // Recover at 640 V
    n.d.reconnect_delay_ms = 2000;
    n.d.auto_reconnect = true;
    CHECK(vde_droop_config_valid(&n.d));
    n.f.cmd_start_precharge = true;
    t = node_run(&n, 0, 15000, 650.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);

    t = node_run(&n, t, t + 500, 590.0f);
    CHECK(n.sheds == 1);
    CHECK(n.f.state == VDE_STATE_1_WAITING);
    mark = n.n;

    // 630 V is B3 but below shed_U + hyst: the sector stays off
    t = node_run(&n, t, t + 20000, 630.0f);
    CHECK(n.f.state == VDE_STATE_1_WAITING);
    CHECK(n.d.precharge_permitted == false);
    CHECK(n.f.cmd_start_precharge == false);

    // 660 V: recovered after reconnect_delay, then T1, then pre-charge
    t_rec = t;
    t = node_run(&n, t, t_rec + 1990, 660.0f);
    CHECK(n.d.precharge_permitted == false);    // reconnect delay still running
    t = node_run(&n, t, t_rec + 2000, 660.0f);
    CHECK(n.d.precharge_permitted == true);
    CHECK(n.f.cmd_start_precharge == true);     // auto_reconnect
    t = node_run(&n, t, t_rec + 1990 + 4990, 660.0f);
    CHECK(n.f.state == VDE_STATE_1_WAITING);    // T1 counts from the last inhibited tick
    t = node_run(&n, t, t_rec + 1990 + 5000, 660.0f);
    CHECK(n.f.state == VDE_STATE_2_PRECHARGING);
    (void)node_run(&n, t, t_rec + 20000, 660.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    CHECK(trace_has_precharge(&n, mark));
    CHECK(n.se_closings == 2);
    CHECK(n.se_hard_closings == 0);             // SE never closed on a discharged sector
    CHECK(n.sheds == 1);
}

static void test_no_auto_reconnect_by_default(void) {
    node_t n;
    uint32_t t;
    int mark;
    node_init(&n);
    n.d.shed_enable = true;
    n.f.cmd_start_precharge = true;
    t = node_run(&n, 0, 15000, 650.0f);
    t = node_run(&n, t, t + 100, 600.0f);
    CHECK(n.sheds == 1);
    mark = n.n;

    t = node_run(&n, t, t + 30000, 650.0f);     // Recovered, but nobody asked to start
    CHECK(n.f.state == VDE_STATE_1_WAITING);
    CHECK(n.d.precharge_permitted == true);

    n.f.cmd_start_precharge = true;             // Master (Modbus) start
    (void)node_run(&n, t, t + 15000, 650.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    CHECK(trace_has_precharge(&n, mark));
}

static void test_fault_clears_shed(void) {
    node_t n;
    uint32_t t;
    node_init(&n);
    n.d.shed_enable = true;
    n.d.auto_reconnect = true;
    n.d.shed_hyst_U = 20.0f;
    n.f.cmd_start_precharge = true;
    t = node_run(&n, 0, 15000, 650.0f);
    t = node_run(&n, t, t + 100, 600.0f);
    CHECK(n.sheds == 1);
    CHECK(n.d.shed_active == true);

    t = node_run(&n, t, t + 100, 850.0f);       // Overvoltage while waiting: state 8
    CHECK(n.f.state == VDE_STATE_8_ERR_OVERVOLT);
    CHECK(n.d.shed_active == false);

    t = node_run(&n, t, t + 1000, 650.0f);
    n.f.cmd_reset_fault = true;
    t = node_run(&n, t, t + 20000, 650.0f);
    CHECK(n.f.state == VDE_STATE_1_WAITING);    // No automatic start after a fault
    CHECK(n.f.cmd_start_precharge == false);

    // Shed, recover (auto start issued, T1 running), then a fault: the pending
    // start is withdrawn, so the reset does not lead to a pre-charge on its own
    n.f.cmd_start_precharge = true;
    t = node_run(&n, t, t + 15000, 650.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    t = node_run(&n, t, t + 100, 600.0f);
    CHECK(n.sheds == 2);
    t = node_run(&n, t, t + 1000, 660.0f);
    CHECK(n.f.cmd_start_precharge == true);     // auto start latched, T1 running
    CHECK(n.f.state == VDE_STATE_1_WAITING);
    n.f.Temp_Rv = 90.0f;                        // Overtemperature of RV: state 10
    t = node_run(&n, t, t + 100, 660.0f);
    CHECK(n.f.state == VDE_STATE_10_ERR_OVERTEMP);
    CHECK(n.f.cmd_start_precharge == false);
    n.f.Temp_Rv = 25.0f;
    n.f.cmd_reset_fault = true;
    (void)node_run(&n, t, t + 20000, 660.0f);
    CHECK(n.f.state == VDE_STATE_1_WAITING);
}

// Three sectors on one bus. Textbook droop source: Ua = U0 - 16 V per connected
// sector. Priorities are set by the shed delay; C (highest) never sheds.
static void bus_run(node_t *nodes, uint32_t *t, uint32_t t_end, float u0, int *min_connected) {
    int i;
    int connected;
    float ua;
    while (*t <= t_end) {
        connected = 0;
        for (i = 0; i < 3; i++) {
            if (nodes[i].f.state == VDE_STATE_4_NORMAL_OP) {
                connected++;
            }
        }
        ua = u0 - 16.0f * (float)connected;
        for (i = 0; i < 3; i++) {
            node_tick(&nodes[i], *t, ua);
        }
        if (min_connected != NULL && connected < *min_connected) {
            *min_connected = connected;
        }
        *t += STEP_MS;
    }
}

static void test_priority_shedding(void) {
    node_t nodes[3];
    uint32_t t = 0;
    int i;
    int min_connected = 3;
    int marks[3];

    for (i = 0; i < 3; i++) {
        node_init(&nodes[i]);
        nodes[i].d.shed_hyst_U = 20.0f;
        nodes[i].d.auto_reconnect = true;
        nodes[i].f.cmd_start_precharge = true;
    }
    nodes[0].d.shed_enable = true;              // A: lowest priority
    nodes[0].d.shed_delay_ms = 100;
    nodes[0].d.reconnect_delay_ms = 3000;
    nodes[1].d.shed_enable = true;              // B
    nodes[1].d.shed_delay_ms = 500;
    nodes[1].d.reconnect_delay_ms = 1000;
    for (i = 0; i < 3; i++) {
        CHECK(vde_droop_config_valid(&nodes[i].d));
    }

    // U0 = 680 V: all three connect, bus at 632 V (B3)
    bus_run(nodes, &t, 20000, 680.0f, NULL);
    for (i = 0; i < 3; i++) {
        CHECK(nodes[i].f.state == VDE_STATE_4_NORMAL_OP);
        marks[i] = nodes[i].n;
    }

    // Supply drops to U0 = 640 V: bus at 592 V (B2). A sheds after 100 ms
    // (608 V, still B2), B after 500 ms (624 V, B3), C stays.
    bus_run(nodes, &t, 40000, 640.0f, &min_connected);
    CHECK(nodes[0].sheds == 1);
    CHECK(nodes[1].sheds == 1);
    CHECK(nodes[2].sheds == 0);
    CHECK(nodes[0].f.state == VDE_STATE_1_WAITING);
    CHECK(nodes[1].f.state == VDE_STATE_1_WAITING);
    CHECK(nodes[2].f.state == VDE_STATE_4_NORMAL_OP);
    CHECK(min_connected == 1);
    CHECK(nodes[2].d.band == VDE_BAND_3_NOMINAL);   // 624 V
    CHECK(nodes[0].d.precharge_permitted == false); // 624 V < 620 V + 20 V: no cycling

    // Supply back to U0 = 680 V: B (shorter reconnect delay) returns first, then A
    bus_run(nodes, &t, 70000, 680.0f, NULL);
    for (i = 0; i < 3; i++) {
        CHECK(nodes[i].f.state == VDE_STATE_4_NORMAL_OP);
        CHECK(trace_has_precharge(&nodes[i], marks[i]) || i == 2);
        CHECK(nodes[i].se_hard_closings == 0);
    }
    CHECK(nodes[1].trace_ms[nodes[1].n - 1] < nodes[0].trace_ms[nodes[0].n - 1]);
    CHECK(nodes[0].sheds == 1 && nodes[1].sheds == 1);
}

// Without hysteresis the same bus cycles: shedding A lifts the bus back into
// B3, A reconnects and pulls it into B2 again. This is why shed_hyst_U has to
// be set per site (larger than the voltage step the sector itself causes).
static void test_zero_hysteresis_cycles(void) {
    node_t nodes[3];
    uint32_t t = 0;
    int i;

    for (i = 0; i < 3; i++) {
        node_init(&nodes[i]);
        nodes[i].d.auto_reconnect = true;
        nodes[i].f.cmd_start_precharge = true;
    }
    nodes[0].d.shed_enable = true;
    nodes[0].d.shed_delay_ms = 100;
    bus_run(nodes, &t, 20000, 670.0f, NULL);    // 622 V with three sectors
    bus_run(nodes, &t, 80000, 660.0f, NULL);    // 612 V with three, 628 V with two
    CHECK(nodes[0].sheds >= 3);
    CHECK(nodes[0].se_hard_closings == 0);      // Even then, every return is pre-charged
}

// Tick counter wrap-around (uint32_t ms rolls over after 49.7 days).
static void test_tick_wraparound(void) {
    node_t n;
    uint32_t t0 = 0xFFFFFFFFu - 20000u + 1u;    // 20 s before the wrap
    uint32_t t;
    uint32_t k;
    node_init(&n);
    n.d.shed_enable = true;
    n.d.shed_delay_ms = 300;
    n.f.cmd_start_precharge = true;

    t = t0;
    for (k = 0; k < 1500u; k++) {               // 15 s at 650 V
        node_tick(&n, t, 650.0f);
        t += STEP_MS;
    }
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    for (k = 0; k < 400u; k++) {                // 4 s at 760 V, crossing the wrap
        node_tick(&n, t, 760.0f);
        t += STEP_MS;
    }
    CHECK(n.d.opstate == VDE_OPSTATE_A3_NORMAL);
    for (k = 0; k < 200u; k++) {                // 2 s more: 6 s in B4
        node_tick(&n, t, 760.0f);
        t += STEP_MS;
    }
    CHECK(t < t0);                              // wrapped
    CHECK(n.d.opstate == VDE_OPSTATE_A4_ABNORMAL);
    for (k = 0; k < 30u; k++) {                 // samples at 0..290 ms in B2
        node_tick(&n, t, 600.0f);
        t += STEP_MS;
    }
    CHECK(n.sheds == 0);
    node_tick(&n, t, 600.0f);                   // 300 ms
    CHECK(n.sheds == 1);
}

// The band timer saturates, so a long stay never wraps and S4 is kept.
static void test_band_timer_saturation(void) {
    node_t n;
    uint32_t t;
    node_init(&n);
    t = node_run(&n, 0, 120000, 650.0f);
    CHECK(n.d.opstate == VDE_OPSTATE_A3_NORMAL);
    CHECK(n.f.current_tick_ms - n.d.band_start_ms <= 60001u);
    t = node_run(&n, t, t + 60000, 760.0f);
    CHECK(n.d.opstate == VDE_OPSTATE_A4_ABNORMAL);
    (void)node_run(&n, t, t + 100, 760.0f);
    CHECK(n.d.opstate == VDE_OPSTATE_A5_OVERVOLTAGE);
}

// A broken measurement (NaN) gives the safe answer everywhere.
static void test_nan_input(void) {
    node_t n;
    uint32_t t;
    node_init(&n);
    n.d.shed_enable = true;
    n.f.cmd_start_precharge = true;
    t = node_run(&n, 0, 15000, 650.0f);
    CHECK(n.f.state == VDE_STATE_4_NORMAL_OP);
    node_tick(&n, t, (float)NAN);
    CHECK(n.d.band == VDE_BAND_7_FORBIDDEN);
    CHECK(n.d.opstate == VDE_OPSTATE_A7_PROHIBITED);
    CHECK(n.d.precharge_permitted == false);
    CHECK_NEAR(n.d.i_sink_max, 0.0f, 0.0f);
    CHECK_NEAR(n.d.i_source_max, 0.0f, 0.0f);
    CHECK(n.sheds == 0);
}

int main(void) {
    test_defaults_valid();
    test_config_rejects();
    test_bands();
    test_opstate_table();
    test_limits_without_reduction();
    test_limits_with_reduction();
    test_start_window();
    test_release_and_power_limits();
    test_filter();
    test_no_shed_by_default();
    test_shed_delay_and_timer_reset();
    test_reconnect_through_precharge();
    test_no_auto_reconnect_by_default();
    test_fault_clears_shed();
    test_priority_shedding();
    test_zero_hysteresis_cycles();
    test_tick_wraparound();
    test_band_timer_saturation();
    test_nan_input();
    return check_report("test_droop");
}
