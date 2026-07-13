/**
 * @file vde_precharge_fsm.h
 * @brief VDE SPEC 90037 Table 9.1 Pre-Charge State Machine
 * 
 * Hardware-agnostic implementation for DC-INDUSTRIE / ODCA smart breakers.
 * Optimized for Cortex-M0+ (e.g., TI MSPM0+) using single-precision math
 * and context-driven output states.
 */

#ifndef VDE_PRECHARGE_FSM_H
#define VDE_PRECHARGE_FSM_H

#include <stdint.h>
#include <stdbool.h>

/* VDE SPEC 90037 Table 9.1 FSM States */
typedef enum {
    VDE_STATE_0_NOT_READY       = 0,
    VDE_STATE_1_WAITING         = 1,
    VDE_STATE_2_PRECHARGING     = 2,
    VDE_STATE_3_MAIN_CHARGING   = 3,
    VDE_STATE_4_NORMAL_OP       = 4,
    VDE_STATE_5_ERR_VOLTAGE     = 5,
    VDE_STATE_6_ERR_CURRENT_PRE = 6,
    VDE_STATE_7_ERR_UNDERVOLT   = 7,
    VDE_STATE_8_ERR_OVERVOLT    = 8,
    VDE_STATE_9_ERR_OVERCURR    = 9,
    VDE_STATE_10_ERR_OVERTEMP   = 10
} vde_state_t;

/* State Machine Context */
typedef struct {
    // ---------------------------------------------------------
    // 1. INPUTS (Updated by the main loop from ADCs/Timers)
    // ---------------------------------------------------------
    float Ua;                   // Grid Voltage (Source)
    float Ub;                   // Sector Voltage (Load)
    float I;                    // Measured Current
    float Temp_Rv;              // Precharge Resistor Temperature
    uint32_t current_tick_ms;   // Absolute system time in milliseconds

    // ---------------------------------------------------------
    // 2. COMMANDS (Set by local buttons or ESP32 Modbus/UART)
    // ---------------------------------------------------------
    bool cmd_start_precharge;   // Command to initiate pre-charge
    bool cmd_reset_fault;       // Command to clear fault states

    // ---------------------------------------------------------
    // 3. CONFIGURATION (VDE Thresholds)
    // ---------------------------------------------------------
    float thresh_U1;            // Voltage to enter WAITING state
    float thresh_Umin;          // Minimum normal operating voltage
    float thresh_Umax;          // Maximum normal operating voltage
    float thresh_Imax;          // Max current in normal operation
    float thresh_IVmax;         // Max current during pre-charging
    float thresh_Tmax;          // Max temperature of pre-charge resistor
    float thresh_delta_U;       // Acceptable |Ua - Ub| to close main contactor
    
    uint32_t timeout_T1_ms;     // Wait time before pre-charging allowed
    uint32_t timeout_T2_ms;     // Max duration allowed for pre-charging
    uint32_t timeout_T3_ms;     // Main charging overlap time

    // ---------------------------------------------------------
    // 4. INTERNAL STATE (Managed by the FSM)
    // ---------------------------------------------------------
    vde_state_t state;
    uint32_t timer_start_ms;

    // ---------------------------------------------------------
    // 5. OUTPUTS (Read by the main loop to drive GPIOs)
    // ---------------------------------------------------------
    bool sv_breaker_closed;     // Pre-charge relay state
    bool se_breaker_closed;     // Main contactor state

} vde_context_t;

/**
 * @brief Initializes the FSM state and opens all breakers.
 * @note User must configure the thresh_* and timeout_* variables after calling this.
 */
void vde_fsm_init(vde_context_t *ctx);

/**
 * @brief Evaluates inputs, updates state, and sets output flags.
 * @note Must be called periodically in the main loop or a timer interrupt.
 */
void vde_fsm_tick(vde_context_t *ctx);

#endif // VDE_PRECHARGE_FSM_H