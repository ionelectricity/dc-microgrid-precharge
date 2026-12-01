#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "vde_precharge_fsm.h"
#include "check.h"

/* Host tests for the Table 9.1 FSM: the original sequence (regression) and the
 * two hooks used by vde_droop (cmd_disconnect, inhibit_precharge). */

#define STEP_MS    10u
#define TRACE_LEN  32

typedef struct {
    vde_context_t f;
    uint32_t t;                     // Time of the next tick (ms)
    vde_state_t trace[TRACE_LEN];   // States entered, in order
    uint32_t trace_ms[TRACE_LEN];   // ... and when
    int n;
} sim_t;

// VDE SPEC 90037 section 9 suggested values (U1, dU, T1, T2, T3) on a 650 V grid,
// Umin/Umax at the Table 7.1 limits U1 = 400 V and U4 = 800 V (section 7.1.5).
static void sim_init(sim_t *s) {
    memset(s, 0, sizeof(*s));
    vde_fsm_init(&s->f);
    s->f.thresh_U1      = 520.0f;
    s->f.thresh_Umin    = 400.0f;
    s->f.thresh_Umax    = 800.0f;
    s->f.thresh_Imax    = 100.0f;
    s->f.thresh_IVmax   = 10.0f;
    s->f.thresh_Tmax    = 85.0f;
    s->f.thresh_delta_U = 15.0f;
    s->f.timeout_T1_ms  = 5000;
    s->f.timeout_T2_ms  = 4000;
    s->f.timeout_T3_ms  = 1000;
    s->f.Ua = 650.0f;
    s->f.Temp_Rv = 25.0f;
}

// One loop iteration. The sector is a textbook RC model: it charges through RV
// with tau = 106 ms (the VDE 9.1 example) while only SV is closed, follows Ua
// once SE is closed, and decays through the active discharge otherwise.
static void sim_tick(sim_t *s) {
    vde_state_t before = s->f.state;

    if (s->f.se_breaker_closed) {
        s->f.Ub = s->f.Ua;
    }
    else if (s->f.sv_breaker_closed) {
        s->f.Ub += (s->f.Ua - s->f.Ub) * ((float)STEP_MS / 106.0f);
    }
    else if (s->f.active_discharge_on) {
        s->f.Ub -= s->f.Ub * ((float)STEP_MS / 500.0f);
    }

    s->f.current_tick_ms = s->t;
    vde_fsm_tick(&s->f);

    if (s->f.state != before && s->n < TRACE_LEN) {
        s->trace[s->n] = s->f.state;
        s->trace_ms[s->n] = s->t;
        s->n++;
    }
    s->t += STEP_MS;
}

static void sim_run(sim_t *s, uint32_t until_ms) {
    while (s->t <= until_ms) {
        sim_tick(s);
    }
}

// Index of the first trace entry at or after 'from' equal to 'state', or -1.
static int trace_find(const sim_t *s, int from, vde_state_t state) {
    int i;
    for (i = from; i < s->n; i++) {
        if (s->trace[i] == state) {
            return i;
        }
    }
    return -1;
}

static void test_init_defaults(void) {
    vde_context_t f;
    memset(&f, 0xFF, sizeof(f));
    vde_fsm_init(&f);
    CHECK(f.state == VDE_STATE_0_NOT_READY);
    CHECK(f.cmd_start_precharge == false);
    CHECK(f.cmd_reset_fault == false);
    CHECK(f.cmd_disconnect == false);
    CHECK(f.inhibit_precharge == false);
    CHECK(f.sv_breaker_closed == false);
    CHECK(f.se_breaker_closed == false);
    CHECK(f.active_discharge_on == true);
}

// Regression: with the new hooks left at their defaults the Table 9.1 sequence is unchanged.
static void test_nominal_sequence(void) {
    sim_t s;
    int i2;
    int i3;
    int i4;
    sim_init(&s);
    s.f.cmd_start_precharge = true;
    sim_run(&s, 15000);

    CHECK(s.n == 4);
    CHECK(s.trace[0] == VDE_STATE_1_WAITING && s.trace_ms[0] == 0);
    i2 = trace_find(&s, 0, VDE_STATE_2_PRECHARGING);
    i3 = trace_find(&s, 0, VDE_STATE_3_MAIN_CHARGING);
    i4 = trace_find(&s, 0, VDE_STATE_4_NORMAL_OP);
    CHECK(i2 == 1 && i3 == 2 && i4 == 3);
    if (i2 == 1 && i3 == 2 && i4 == 3) {
        CHECK(s.trace_ms[1] == 5000);                       // T1
        CHECK(s.trace_ms[2] - s.trace_ms[1] <= 4000);       // within T2
        CHECK(s.trace_ms[3] - s.trace_ms[2] == 1000);       // T3 overlap
    }
    CHECK(s.f.cmd_start_precharge == false);                // consumed
    CHECK(s.f.sv_breaker_closed == false);
    CHECK(s.f.se_breaker_closed == true);
    CHECK(s.f.active_discharge_on == false);
}

// inhibit_precharge holds state 1 with a latched start command; T1 then runs in full.
static void test_inhibit_holds_waiting(void) {
    sim_t s;
    sim_init(&s);
    s.f.cmd_start_precharge = true;
    s.f.inhibit_precharge = true;
    sim_run(&s, 19990);
    CHECK(s.f.state == VDE_STATE_1_WAITING);
    CHECK(s.n == 1);
    CHECK(s.f.sv_breaker_closed == false && s.f.se_breaker_closed == false);
    CHECK(s.f.cmd_start_precharge == true);                 // still latched

    s.f.inhibit_precharge = false;                          // released at t = 20000
    sim_run(&s, 24980);
    CHECK(s.f.state == VDE_STATE_1_WAITING);                // T1 restarted at t = 19990
    sim_run(&s, 24990);
    CHECK(s.f.state == VDE_STATE_2_PRECHARGING);
    CHECK(s.f.cmd_start_precharge == false);
}

// inhibit_precharge does not touch a sector that is already connected.
static void test_inhibit_ignored_when_connected(void) {
    sim_t s;
    sim_init(&s);
    s.f.cmd_start_precharge = true;
    sim_run(&s, 15000);
    CHECK(s.f.state == VDE_STATE_4_NORMAL_OP);
    s.f.inhibit_precharge = true;
    sim_run(&s, 20000);
    CHECK(s.f.state == VDE_STATE_4_NORMAL_OP);
    CHECK(s.f.se_breaker_closed == true);
}

// cmd_disconnect from normal operation opens SV/SE in the same tick, and the
// sector only returns through the full pre-charge sequence after a new start.
static void test_disconnect_from_normal(void) {
    sim_t s;
    int mark;
    int i2;
    int i3;
    int i4;
    sim_init(&s);
    s.f.cmd_start_precharge = true;
    sim_run(&s, 15000);
    CHECK(s.f.state == VDE_STATE_4_NORMAL_OP);

    s.f.cmd_disconnect = true;
    sim_tick(&s);                                           // t = 15010
    CHECK(s.f.cmd_disconnect == false);                     // consumed
    CHECK(s.f.state == VDE_STATE_1_WAITING);                // 4 -> 0 -> 1 (Ua >= U1)
    CHECK(s.f.sv_breaker_closed == false);
    CHECK(s.f.se_breaker_closed == false);
    CHECK(s.f.active_discharge_on == true);

    sim_run(&s, 40000);                                     // no new start: stays open
    CHECK(s.f.state == VDE_STATE_1_WAITING);
    CHECK(s.f.se_breaker_closed == false);

    mark = s.n;
    s.f.cmd_start_precharge = true;
    sim_run(&s, 52000);
    i2 = trace_find(&s, mark, VDE_STATE_2_PRECHARGING);
    i3 = trace_find(&s, mark, VDE_STATE_3_MAIN_CHARGING);
    i4 = trace_find(&s, mark, VDE_STATE_4_NORMAL_OP);
    CHECK(i2 >= 0 && i3 > i2 && i4 > i3);
    CHECK(s.f.state == VDE_STATE_4_NORMAL_OP);
}

// cmd_disconnect during pre-charging aborts it without a fault.
static void test_disconnect_during_precharge(void) {
    sim_t s;
    sim_init(&s);
    s.f.cmd_start_precharge = true;
    sim_run(&s, 5020);
    CHECK(s.f.state == VDE_STATE_2_PRECHARGING);
    CHECK(s.f.sv_breaker_closed == true);
    s.f.cmd_disconnect = true;
    sim_tick(&s);
    CHECK(s.f.state == VDE_STATE_1_WAITING);
    CHECK(s.f.sv_breaker_closed == false);
    CHECK(s.f.se_breaker_closed == false);
}

// In states 0, 1 and in faults the command is consumed and has no effect.
static void test_disconnect_ignored_elsewhere(void) {
    sim_t s;
    sim_init(&s);
    sim_run(&s, 1000);
    CHECK(s.f.state == VDE_STATE_1_WAITING);
    s.f.cmd_disconnect = true;
    sim_tick(&s);
    CHECK(s.f.state == VDE_STATE_1_WAITING);
    CHECK(s.f.cmd_disconnect == false);

    s.f.Ua = 850.0f;                                        // overvoltage while waiting
    sim_tick(&s);
    CHECK(s.f.state == VDE_STATE_8_ERR_OVERVOLT);
    s.f.cmd_disconnect = true;
    sim_tick(&s);
    CHECK(s.f.state == VDE_STATE_8_ERR_OVERVOLT);           // fault stays latched
    CHECK(s.f.cmd_disconnect == false);
}

// A fault in the same tick wins over the disconnect.
static void test_fault_precedence(void) {
    sim_t s;
    sim_init(&s);
    s.f.cmd_start_precharge = true;
    sim_run(&s, 15000);
    CHECK(s.f.state == VDE_STATE_4_NORMAL_OP);
    s.f.Ua = 850.0f;
    s.f.cmd_disconnect = true;
    sim_tick(&s);
    CHECK(s.f.state == VDE_STATE_8_ERR_OVERVOLT);
    CHECK(s.f.cmd_disconnect == false);
    CHECK(s.f.se_breaker_closed == false);
}

int main(void) {
    test_init_defaults();
    test_nominal_sequence();
    test_inhibit_holds_waiting();
    test_inhibit_ignored_when_connected();
    test_disconnect_from_normal();
    test_disconnect_during_precharge();
    test_disconnect_ignored_elsewhere();
    test_fault_precedence();
    return check_report("test_fsm");
}
