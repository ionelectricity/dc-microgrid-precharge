#include <stdio.h>
#include <stdbool.h>
#include "vde_precharge_fsm.h"

int main(void) {
    vde_context_t ctx;
    vde_fsm_init(&ctx);

    // 1. Setup VDE Thresholds
    ctx.thresh_U1      = 350.0f;
    ctx.thresh_Umin    = 350.0f;
    ctx.thresh_Umax    = 800.0f;
    ctx.thresh_Imax    = 100.0f;
    ctx.thresh_IVmax   = 10.0f;
    ctx.thresh_Tmax    = 85.0f;
    ctx.thresh_delta_U = 5.0f;

    ctx.timeout_T1_ms  = 5000;
    ctx.timeout_T2_ms  = 3500;
    ctx.timeout_T3_ms  = 1000;

    printf("Starting VDE 90037 Simulation...\n");

    bool prev_sv = ctx.sv_breaker_closed;
    bool prev_se = ctx.se_breaker_closed;
    bool prev_dis = ctx.active_discharge_on;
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
            ctx.Ub += 1.5f; // Voltage rises as it charges (reaches within dU of Ua in ~2.7 s, inside T2)
        }

        // --- Event Triggers ---
        // ESP32 sends Start command
        if (t == 6000) {
            printf("\n[t=%dms] --- MODBUS: Sent START command ---\n", t);
            ctx.cmd_start_precharge = true;
        }

        // Simulate a physical Overvoltage fault at 11000ms
        if (t >= 11000 && t < 13000) {
            ctx.Ua = 850.0f; 
        }

        // Try to reset the fault EARLY (at 12000ms) while voltage is still high
        if (t == 12000) {
            printf("\n[t=%dms] --- MODBUS: Sent RESET command (Voltage still HIGH) ---\n", t);
            ctx.cmd_reset_fault = true;
        }

        // Try to reset the fault CORRECTLY (at 14000ms) after voltage normalizes
        if (t == 14000) {
            printf("\n[t=%dms] --- MODBUS: Sent RESET command (Voltage normalized) ---\n", t);
            ctx.cmd_reset_fault = true;
        }


        // 2. Tick FSM
        vde_fsm_tick(&ctx);
        
        // 3. Print State Changes
        if (ctx.state != prev_state) {
            printf("[t=%dms] State changed from %d to %d\n", t, prev_state, ctx.state);
            prev_state = ctx.state;
        }

        // 4. Print Hardware Output Changes
        if (ctx.sv_breaker_closed != prev_sv) {
            printf("[t=%dms] HARDWARE: Pre-charge Relay (SV) -> %s\n", t, ctx.sv_breaker_closed ? "CLOSED" : "OPEN");
            prev_sv = ctx.sv_breaker_closed;
        }
        if (ctx.se_breaker_closed != prev_se) {
            printf("[t=%dms] HARDWARE: Main Contactor (SE) -> %s\n", t, ctx.se_breaker_closed ? "CLOSED" : "OPEN");
            prev_se = ctx.se_breaker_closed;
        }
        if (ctx.active_discharge_on != prev_dis) {
            printf("[t=%dms] HARDWARE: Active Discharge -> %s\n", t, ctx.active_discharge_on ? "ON" : "OFF");
            prev_dis = ctx.active_discharge_on;
        }
    }

    return 0;
}
