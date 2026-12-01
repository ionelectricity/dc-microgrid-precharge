#ifndef VDE_DROOP_H
#define VDE_DROOP_H

#include <stdint.h>
#include <stdbool.h>
#include "vde_precharge_fsm.h"

/*
 * Droop response of a pre-charge / connection device (VDE SPEC 90037 V1.0).
 *
 * The device has no power electronics, so it cannot follow a droop curve
 * itself. It reads the bus voltage Ua (the "communication medium" of
 * decentral group control, section 10.1.2) and:
 *   - classifies it into the voltage bands of Table 7.1 and the operating
 *     states of Table 7.2,
 *   - computes the operating range of the connected device (section 10.3.5,
 *     Figures 10.11 and 10.12) as current and power limits, to be passed to
 *     the device's own controller (Modbus register, analog output, ...),
 *   - lets pre-charging start only inside a voltage window (default: B3),
 *   - optionally sheds the sector when the bus stays below a threshold
 *     (default: B2, Table 7.1 "loads have to be reduced"), and reconnects it
 *     only through the full Table 9.1 pre-charge sequence.
 *
 * Voltages are between L+ and L- (chapter 7). Currents use the passive sign
 * convention of section 10.3.1: positive into the device, negative out of it.
 *
 * Call vde_droop_tick() before vde_fsm_tick() in the same loop. It writes
 * fsm->inhibit_precharge every tick, fsm->cmd_disconnect when it sheds, and
 * fsm->cmd_start_precharge only with auto_reconnect, after its own shed.
 */

/* VDE SPEC 90037 Table 7.1 Voltage Bands. A limit belongs to the band nearer
 * B3: B1 is U < U1 (section 7.3.1), B5 starts above U4 and B6 above U5
 * (section 7.1.5, "exceeds"). */
typedef enum {
    VDE_BAND_1_BLACKOUT        = 1,   // U < U1
    VDE_BAND_2_EMERGENCY       = 2,   // U1 <= U < U2
    VDE_BAND_3_NOMINAL         = 3,   // U2 <= U <= U3
    VDE_BAND_4_OVERVOLTAGE     = 4,   // U3 < U <= U4
    VDE_BAND_5_TEMP_OVERVOLT   = 5,   // U4 < U <= U5
    VDE_BAND_6_OVP             = 6,   // U5 < U <= U6 (overvoltage protection band)
    VDE_BAND_7_FORBIDDEN       = 7    // U > U6
} vde_band_t;

/* VDE SPEC 90037 Table 7.2 / Section 7.4.3 Operating States */
typedef enum {
    VDE_OPSTATE_A1_BLACKOUT     = 1,  // Shutoff of equipment, possibly restart of pre-charging
    VDE_OPSTATE_A2_UNDERVOLTAGE = 2,  // Acute undervoltage: may reduce power, loads may be shed
    VDE_OPSTATE_A3_NORMAL       = 3,  // Equipment must provide its rated power
    VDE_OPSTATE_A4_ABNORMAL     = 4,  // Must continue operating, may reduce performance
    VDE_OPSTATE_A5_OVERVOLTAGE  = 5,  // OVP inactive, equipment may switch off
    VDE_OPSTATE_A6_OVP_ACTIVE   = 6,  // Overvoltage protection systems active
    VDE_OPSTATE_A7_PROHIBITED   = 7   // Damage to equipment is very likely
} vde_opstate_t;

/* Nominal voltage of the DC grid, VDE SPEC 90037 Section 7.2 (sets U2) */
typedef enum {
    VDE_NOMINAL_650V = 0,             // AIC on 400 V AC: U2 = 620 V
    VDE_NOMINAL_540V = 1              // Uncontrolled rectifier on 400 V AC: U2 = 485 V
} vde_nominal_t;

/* Droop Response Context */
typedef struct {
    // --- 1. CONFIGURATION (VDE Table 7.1 band limits, L+ to L-) ---
    float band_U1;              // Blackout / emergency limit (400V). Not the Table 9.1 U1 (thresh_U1)!
    float band_U2;              // Emergency / nominal limit (620V, or 485V on 540V grids)
    float band_U3;              // Nominal / overvoltage limit (750V)
    float band_U4;              // Overvoltage / temporary overvoltage limit (800V)
    float band_U5;              // Temporary overvoltage / OVP limit (880V)
    float band_U6;              // OVP / forbidden limit (2000V)

    // --- 2. CONFIGURATION (Pre-charge start window) ---
    float start_Umin;           // Pre-charge may start at Ua >= start_Umin (default U2)
    float start_Umax;           // ... and Ua <= start_Umax (default U3), i.e. in B3

    // --- 3. CONFIGURATION (Operating range of the connected device, VDE 10.3.5) ---
    float load_Umin;            // No current at or below (default U1)
    float load_Umax;            // No current at or above (default U4)
    float load_Imax;            // Max consumption current, A >= 0 (default 0: set the device rating)
    float load_Imin;            // Max feed-back current, A <= 0 (default 0: set the device rating)
    bool  load_reduction;       // false: Figure 10.11 (default), true: Figure 10.12
    float load_US;              // Fig. 10.12: consumption limit is 0 at or below US (default U1) ...
    float load_US_full;         // ... and Imax from US_full (default U2). GS = Imax / (US_full - US)
    float load_UQ_full;         // Fig. 10.12: feed-back limit is Imin up to UQ_full (default U3) ...
    float load_UQ;              // ... and 0 from UQ (default U4). GQ = -Imin / (UQ - UQ_full)
    float filter_TFZ_s;         // Table 10.4 filter zero time constant (default 0 s)
    float filter_TFN_s;         // Table 10.4 filter pole time constant (default 0 s = no filter)

    // --- 4. CONFIGURATION (Load shedding) ---
    bool     shed_enable;       // Default false: VDE 7.4.3 A2 says loads *may* be shed
    float    shed_U;            // Shed when Ua < shed_U ... (default U2)
    uint32_t shed_delay_ms;     // ... for this long (default 1ms: B2 becomes A2, Table 7.2). Sets the priority
    float    shed_hyst_U;       // Recover at Ua >= shed_U + shed_hyst_U in the start window ... (default 0V)
    uint32_t reconnect_delay_ms;// ... held this long (default 0ms; T1 then runs in full)
    bool     auto_reconnect;    // Issue cmd_start_precharge after recovery (default false)

    // --- 5. INTERNAL STATE ---
    bool     started;           // First tick seen
    uint32_t band_start_ms;     // Entry time of the current band
    bool     low_active;        // Ua < shed_U
    uint32_t low_start_ms;
    bool     shed_active;       // Sector was shed and waits for recovery
    bool     high_active;       // Ua recovered (hysteresis and start window) while shed
    uint32_t high_start_ms;
    bool     auto_start_pending;// cmd_start_precharge issued here, not yet consumed
    float    filter_in;         // Previous filter input (V)
    uint32_t filter_tick_ms;    // Previous filter update

    // --- 6. OUTPUTS ---
    vde_band_t    band;         // Table 7.1 band of Ua
    vde_opstate_t opstate;      // Table 7.2 operating state
    bool  precharge_permitted;  // Ua in the start window and no shed pending
    bool  shed_request;         // A disconnect was requested this tick
    bool  load_release;         // Connected device may draw/feed power (state 4, VDE 9.4 / 9.7)
    float u_filtered;           // Ua after the Table 10.4 filter (V)
    float i_sink_max;           // Max consumption current now, A >= 0 (0 unless released)
    float i_source_max;         // Max feed-back current now, A <= 0 (0 unless released)
    float p_sink_max;           // u_filtered * i_sink_max, W >= 0
    float p_source_max;         // u_filtered * i_source_max, W <= 0
} vde_droop_t;

void vde_droop_init(vde_droop_t *d, vde_nominal_t nominal);
bool vde_droop_config_valid(const vde_droop_t *d);
void vde_droop_tick(vde_droop_t *d, vde_context_t *fsm);

vde_band_t vde_droop_band(const vde_droop_t *d, float u);
vde_opstate_t vde_droop_opstate(vde_band_t band, uint32_t time_in_band_ms);
void vde_droop_load_limits(const vde_droop_t *d, float u, float *i_sink_max, float *i_source_max);

#endif // VDE_DROOP_H
