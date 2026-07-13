#include <stdio.h>
#include <stdbool.h>
#include "vde_precharge_fsm.h"

int main() {
    vde_context_t ctx;
    vde_fsm_init(&ctx);

    // 1. Setup VDE Thresholds
    ctx.thresh_U1      = 350.0f;
    ctx.thresh_Umin    = 350.0f;
    ctx.thresh_Umax    = 800.0f;
    ctx.thresh_Imax    = 100.0f;
    ctx.thresh_IVmax   = 10.0f;
    ctx.thresh_Tmax    = 85.0f;
    ctx.thresh_delta_U = 15.0f;

    ctx.timeout_T1_ms  = 5000;
    ctx.timeout_T2_ms  = 4000;
    ctx.timeout_T3_ms  = 1000;

    printf("Starting VDE 90037 Simulation...\n");

    bool prev_sv = false;
    bool prev_se = false;
    vde_state_t prev_state = ctx.state;

    // Simulate Time Loop (10ms steps)
    for (uint32_t t = 0; t <= 15000; t += 10) {
        
        ctx.current_tick_ms = t;

        // 1. Simulate reading ADCs
        ctx.Ua = 400.0f; // Grid is active
        ctx.I = 2.0f;    // Nominal current
        ctx.Temp_Rv = 30.0f; // Normal temp

        // Simulate capacitor charging physics
        if (ctx.state == VDE_STATE_2_PRECHARGING) {
            ctx.Ub += 1.0f; // Voltage rises as it charges
        }

        // 2. Simulate ESP32 Modbus command arriving at t=6000ms
        // (Must be after T1=5000ms to be valid)
        if (t == 6000) {
            printf("\n[t=%dms] --- ESP32 Modbus sent START command ---\n", t);
            ctx.cmd_start_precharge = true;
        }

        // 3. Tick FSM
        vde_fsm_tick(&ctx);
        
        // 4. Print State Changes
        if (ctx.state != prev_state) {
            printf("[t=%dms] State changed from %d to %d\n", t, prev_state, ctx.state);
            prev_state = ctx.state;
        }

        // 5. Print Hardware Output Changes
        if (ctx.sv_breaker_closed != prev_sv) {
            printf("[t=%dms] HARDWARE: Pre-charge Relay (SV) -> %s\n", t, ctx.sv_breaker_closed ? "CLOSED" : "OPEN");
            prev_sv = ctx.sv_breaker_closed;
        }
        if (ctx.se_breaker_closed != prev_se) {
            printf("[t=%dms] HARDWARE: Main Contactor (SE) -> %s\n", t, ctx.se_breaker_closed ? "CLOSED" : "OPEN");
            prev_se = ctx.se_breaker_closed;
        }
    }

    return 0;
}
