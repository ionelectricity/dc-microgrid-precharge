#include "vde_precharge_fsm.h"
#include <math.h> // Uses fabsf() for 32-bit float efficiency on Cortex-M0+

void vde_fsm_init(vde_context_t *ctx) {
    ctx->state = VDE_STATE_0_NOT_READY;
    ctx->timer_start_ms = 0;
    
    ctx->cmd_start_precharge = false;
    ctx->cmd_reset_fault = false;
    ctx->cmd_disconnect = false;
    ctx->inhibit_precharge = false;
    
    ctx->sv_breaker_closed = false;
    ctx->se_breaker_closed = false;
    ctx->active_discharge_on = true; // Default to safe (discharging) when off
}

void vde_fsm_tick(vde_context_t *ctx) {
    uint32_t elapsed_ms = ctx->current_tick_ms - ctx->timer_start_ms;
    float current_abs = fabsf(ctx->I);

    // =========================================================================
    // GLOBAL FAULT CHECKS (Takes precedence over normal flow)
    // =========================================================================
    if (ctx->state != VDE_STATE_0_NOT_READY) {
        
        // 1. Overtemperature
        if (ctx->Temp_Rv >= ctx->thresh_Tmax && ctx->state != VDE_STATE_10_ERR_OVERTEMP) {
            ctx->state = VDE_STATE_10_ERR_OVERTEMP;
        }
        // 2. Overvoltage
        else if (ctx->Ua >= ctx->thresh_Umax && ctx->state != VDE_STATE_8_ERR_OVERVOLT) {
            ctx->state = VDE_STATE_8_ERR_OVERVOLT;
        }
        // 3. Undervoltage (Checked during overlap and normal operation)
        else if (ctx->state >= VDE_STATE_3_MAIN_CHARGING && ctx->Ua <= ctx->thresh_Umin) {
            ctx->state = VDE_STATE_7_ERR_UNDERVOLT;
        }
        // 4. Overcurrent (Checked during overlap and normal operation)
        else if (ctx->state >= VDE_STATE_3_MAIN_CHARGING && current_abs >= ctx->thresh_Imax) {
            ctx->state = VDE_STATE_9_ERR_OVERCURR;
        }
        // 5. Overcurrent (Pre-Charging phase only)
        else if (ctx->state == VDE_STATE_2_PRECHARGING && current_abs >= ctx->thresh_IVmax) {
            ctx->state = VDE_STATE_6_ERR_CURRENT_PRE;
        }
    }

    // =========================================================================
    // OPERATIONAL DISCONNECT (e.g., load shedding, see vde_droop.h)
    // Faults above take precedence. The sector only comes back through the
    // full Table 9.1 sequence: state 0 -> 1 (T1) -> 2 (pre-charge) -> 3 -> 4.
    // =========================================================================
    if (ctx->cmd_disconnect) {
        ctx->cmd_disconnect = false; // Consume command in every state
        if ((ctx->state == VDE_STATE_2_PRECHARGING) ||
            (ctx->state == VDE_STATE_3_MAIN_CHARGING) ||
            (ctx->state == VDE_STATE_4_NORMAL_OP)) {
            ctx->state = VDE_STATE_0_NOT_READY;
        }
    }

    // =========================================================================
    // VDE SPEC 90037 TABLE 9.1 STATE MACHINE
    // =========================================================================
    switch (ctx->state) {
        
        case VDE_STATE_0_NOT_READY:
            ctx->sv_breaker_closed = false;
            ctx->se_breaker_closed = false;
            ctx->active_discharge_on = true; // Dump energy when disconnected
            
            if (ctx->Ua >= ctx->thresh_U1) {
                ctx->state = VDE_STATE_1_WAITING;
                ctx->timer_start_ms = ctx->current_tick_ms; 
            }
            break;

        case VDE_STATE_1_WAITING:
            ctx->sv_breaker_closed = false;
            ctx->se_breaker_closed = false;
            ctx->active_discharge_on = true;

            if (ctx->Ua < ctx->thresh_Umin) {
                ctx->state = VDE_STATE_0_NOT_READY;
            } 
            else if (ctx->inhibit_precharge) {
                ctx->timer_start_ms = ctx->current_tick_ms; // T1 runs in full once the inhibit clears
            }
            else if (ctx->cmd_start_precharge && elapsed_ms >= ctx->timeout_T1_ms) {
                ctx->state = VDE_STATE_2_PRECHARGING;
                ctx->timer_start_ms = ctx->current_tick_ms; 
                ctx->cmd_start_precharge = false; // Consume command
            }
            break;

        case VDE_STATE_2_PRECHARGING:
            ctx->sv_breaker_closed = true;  
            ctx->se_breaker_closed = false; 
            ctx->active_discharge_on = false; // Stop dumping energy!
            
            if (fabsf(ctx->Ua - ctx->Ub) <= ctx->thresh_delta_U) {
                ctx->state = VDE_STATE_3_MAIN_CHARGING;
                ctx->timer_start_ms = ctx->current_tick_ms; 
            } 
            else if (elapsed_ms > ctx->timeout_T2_ms) {
                ctx->state = VDE_STATE_5_ERR_VOLTAGE; // Failed to charge
            }
            break;

        case VDE_STATE_3_MAIN_CHARGING:
            ctx->sv_breaker_closed = true;  
            ctx->se_breaker_closed = true;  
            ctx->active_discharge_on = false;
            
            if (elapsed_ms >= ctx->timeout_T3_ms) {
                ctx->state = VDE_STATE_4_NORMAL_OP;
            }
            break;

        case VDE_STATE_4_NORMAL_OP:
            ctx->sv_breaker_closed = false; // OPEN SV (Current flows through SE)
            ctx->se_breaker_closed = true;  
            ctx->active_discharge_on = false;
            break;

        // =====================================================================
        // FAULT STATES & CLEARANCE VALIDATION
        // =====================================================================
        case VDE_STATE_5_ERR_VOLTAGE:
        case VDE_STATE_6_ERR_CURRENT_PRE:
        case VDE_STATE_9_ERR_OVERCURR:
            ctx->sv_breaker_closed = false; 
            ctx->se_breaker_closed = false; 
            ctx->active_discharge_on = true;
            
            if (ctx->cmd_reset_fault) {
                ctx->cmd_reset_fault = false;   
                ctx->state = VDE_STATE_0_NOT_READY;
            }
            break;

        case VDE_STATE_7_ERR_UNDERVOLT:
            ctx->sv_breaker_closed = false; 
            ctx->se_breaker_closed = false; 
            ctx->active_discharge_on = true;

            // Only allow reset if grid voltage has recovered
            if (ctx->cmd_reset_fault) {
                ctx->cmd_reset_fault = false;
                if (ctx->Ua >= ctx->thresh_Umin) {
                    ctx->state = VDE_STATE_0_NOT_READY;
                }
            }
            break;

        case VDE_STATE_8_ERR_OVERVOLT:
            ctx->sv_breaker_closed = false; 
            ctx->se_breaker_closed = false; 
            ctx->active_discharge_on = true;

            // Only allow reset if overvoltage condition has passed
            if (ctx->cmd_reset_fault) {
                ctx->cmd_reset_fault = false;
                if (ctx->Ua < ctx->thresh_Umax) {
                    ctx->state = VDE_STATE_0_NOT_READY;
                }
            }
            break;

        case VDE_STATE_10_ERR_OVERTEMP:
            ctx->sv_breaker_closed = false; 
            // Note: VDE Table 9.1 specifies SE remains unchanged ('*').
            // ctx->se_breaker_closed retains its previous state.
            
            // Only allow reset if resistor has cooled down
            if (ctx->cmd_reset_fault) {
                ctx->cmd_reset_fault = false;
                if (ctx->Temp_Rv < ctx->thresh_Tmax) {
                    ctx->state = VDE_STATE_0_NOT_READY;
                }
            }
            break;
    }
}
