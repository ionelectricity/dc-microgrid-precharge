#include "vde_precharge_fsm.h"
#include <math.h> // Requires standard math library. Uses fabsf() for M0+ efficiency.

void vde_fsm_init(vde_context_t *ctx) {
    ctx->state = VDE_STATE_0_NOT_READY;
    ctx->timer_start_ms = 0;
    
    ctx->cmd_start_precharge = false;
    ctx->cmd_reset_fault = false;
    
    ctx->sv_breaker_closed = false;
    ctx->se_breaker_closed = false;
}

void vde_fsm_tick(vde_context_t *ctx) {
    uint32_t elapsed_ms = ctx->current_tick_ms - ctx->timer_start_ms;
    float current_abs = fabsf(ctx->I);

    // =========================================================================
    // GLOBAL FAULT CHECKS (Overrides normal state flow)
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
        // 3. Undervoltage (Only checked during/after normal operation)
        else if (ctx->state >= VDE_STATE_4_NORMAL_OP && ctx->Ua <= ctx->thresh_Umin) {
            ctx->state = VDE_STATE_7_ERR_UNDERVOLT;
        }
        // 4. Overcurrent (Normal Op)
        else if (ctx->state == VDE_STATE_4_NORMAL_OP && current_abs >= ctx->thresh_Imax) {
            ctx->state = VDE_STATE_9_ERR_OVERCURR;
        }
        // 5. Overcurrent (Pre-Charging)
        else if (ctx->state == VDE_STATE_2_PRECHARGING && current_abs >= ctx->thresh_IVmax) {
            ctx->state = VDE_STATE_6_ERR_CURRENT_PRE;
        }
    }

    // =========================================================================
    // VDE SPEC 90037 TABLE 9.1 STATE MACHINE
    // =========================================================================
    switch (ctx->state) {
        
        case VDE_STATE_0_NOT_READY:
            ctx->sv_breaker_closed = false;
            ctx->se_breaker_closed = false;
            
            if (ctx->Ua >= ctx->thresh_U1) {
                ctx->state = VDE_STATE_1_WAITING;
                ctx->timer_start_ms = ctx->current_tick_ms; // Start T1
            }
            break;

        case VDE_STATE_1_WAITING:
            ctx->sv_breaker_closed = false;
            ctx->se_breaker_closed = false;

            if (ctx->Ua < ctx->thresh_Umin) {
                ctx->state = VDE_STATE_0_NOT_READY;
            } 
            else if (ctx->cmd_start_precharge && elapsed_ms >= ctx->timeout_T1_ms) {
                ctx->state = VDE_STATE_2_PRECHARGING;
                ctx->timer_start_ms = ctx->current_tick_ms; // Start T2
                ctx->cmd_start_precharge = false;           // Consume command
            }
            break;

        case VDE_STATE_2_PRECHARGING:
            ctx->sv_breaker_closed = true;  // CLOSE PRE-CHARGE RELAY
            ctx->se_breaker_closed = false; 
            
            if (fabsf(ctx->Ua - ctx->Ub) <= ctx->thresh_delta_U) {
                ctx->state = VDE_STATE_3_MAIN_CHARGING;
                ctx->timer_start_ms = ctx->current_tick_ms; // Start T3
            } 
            else if (elapsed_ms > ctx->timeout_T2_ms) {
                ctx->state = VDE_STATE_5_ERR_VOLTAGE;       // Failed to charge in time
            }
            break;

        case VDE_STATE_3_MAIN_CHARGING:
            ctx->sv_breaker_closed = true;  
            ctx->se_breaker_closed = true;  // CLOSE MAIN CONTACTOR
            
            if (elapsed_ms >= ctx->timeout_T3_ms) {
                ctx->state = VDE_STATE_4_NORMAL_OP;
            }
            break;

        case VDE_STATE_4_NORMAL_OP:
            ctx->sv_breaker_closed = false; // OPEN PRE-CHARGE (Energy saving)
            ctx->se_breaker_closed = true;  // MAIN REMAINS CLOSED
            break;

        // =====================================================================
        // FAULT STATES
        // =====================================================================
        case VDE_STATE_5_ERR_VOLTAGE:
        case VDE_STATE_6_ERR_CURRENT_PRE:
        case VDE_STATE_7_ERR_UNDERVOLT:
        case VDE_STATE_8_ERR_OVERVOLT:
        case VDE_STATE_9_ERR_OVERCURR:
            ctx->sv_breaker_closed = false; // OPEN ALL
            ctx->se_breaker_closed = false; // OPEN ALL
            
            if (ctx->cmd_reset_fault) {
                ctx->cmd_reset_fault = false;   // Consume command
                ctx->state = VDE_STATE_0_NOT_READY;
            }
            break;

        case VDE_STATE_10_ERR_OVERTEMP:
            ctx->sv_breaker_closed = false; // MUST OPEN PRE-CHARGE
            // NOTE: VDE Table 9.1 specifies SE remains unchanged ('*').
            // ctx->se_breaker_closed retains its previous state.
            
            // Allow reset only if cooled down (10% hysteresis recommended in app)
            if (ctx->cmd_reset_fault && ctx->Temp_Rv < ctx->thresh_Tmax) {
                ctx->cmd_reset_fault = false;
                ctx->state = VDE_STATE_0_NOT_READY;
            }
            break;
    }
}