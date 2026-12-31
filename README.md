# VDE 90037 DC Microgrid Pre-Charge Controller

![License: AGPL v3](https://img.shields.io/badge/License-AGPL%20v3-blue.svg)
![Standard](https://img.shields.io/badge/C-C99%2F11-orange.svg)
![Status](https://img.shields.io/badge/Status-Active-brightgreen.svg)

A hardware-agnostic, ANSI C implementation of the **VDE SPEC 90037 V1.0** (Table 9.1) Pre-Charge State Machine for DC Microgrids. 

This library provides the core logic required to safely connect capacitive DC loads to an active DC microgrid, mitigating inrush currents while protecting equipment against overvoltage, undervoltage, and overcurrent conditions.

## 🚀 Features
* **100% Hardware Agnostic:** Uses an Input/Output Context Struct pattern. It contains zero hardware-specific code (no direct register access, no timers).
* **Safe Resets:** Rejects Modbus reset commands if physical grid fault conditions (e.g., overvoltage) are still present, preventing rapid bounce-loops.
* **Active Discharging:** Implements VDE Section 9.9 requirements, automatically engaging an active dump resistor when breakers are open.
* **Universal Portability:** Drop the `.c` and `.h` files into any MCU project (TI MSPM0, STM32, ESP32, NXP, Arduino) and compile.
* **Droop Response:** Reads the bus voltage the way VDE SPEC 90037 uses it, as the signal of the grid's power balance: voltage bands (Table 7.1), operating states (Table 7.2), power limits for the connected drive (Section 10.3.5), and priority load shedding with reconnection through pre-charge. See [Droop Response](#-droop-response).

## 📊 State Machine Diagram

```mermaid
stateDiagram-v2
    [*] --> State0_NotReady : Power On

    State0_NotReady --> State1_Waiting : Ua >= U1
    
    State1_Waiting --> State2_PreCharging : Start Cmd & t >= T1 & no inhibit
    State1_Waiting --> State0_NotReady : Ua < Umin
    
    State2_PreCharging --> State3_MainCharging : |Ua - Ub| <= dU
    State2_PreCharging --> State5_ErrorVoltage : t > T2 & |Ua - Ub| > dU
    State2_PreCharging --> State6_ErrorCurrentPre : I >= IVmax
    
    State3_MainCharging --> State4_NormalOp : t >= T3
    
    State4_NormalOp --> State7_ErrorUnderVolt : Ua < Umin
    State4_NormalOp --> State8_ErrorOverVolt : Ua > Umax
    State4_NormalOp --> State9_ErrorOverCurr : I > Imax
    State4_NormalOp --> State10_ErrorOverTemp : Temp > Tmax

    State2_PreCharging --> State0_NotReady : Disconnect Cmd
    State3_MainCharging --> State0_NotReady : Disconnect Cmd
    State4_NormalOp --> State0_NotReady : Disconnect Cmd (e.g. load shedding)

    State5_ErrorVoltage --> State0_NotReady : Reset Cmd
    State6_ErrorCurrentPre --> State0_NotReady : Reset Cmd
    State7_ErrorUnderVolt --> State0_NotReady : Reset Cmd (if Ua >= Umin)
    State8_ErrorOverVolt --> State0_NotReady : Reset Cmd (if Ua < Umax)
    State9_ErrorOverCurr --> State0_NotReady : Reset Cmd
    State10_ErrorOverTemp --> State0_NotReady : Reset Cmd (if Temp < Tmax)
```

## 🛠 How to Use (Integration Guide)

This library uses a **Context Struct** pattern. You instantiate the state machine, pass your hardware ADCs to the inputs, run the tick, and apply the outputs to your GPIOs.

### Example: Texas Instruments MSPM0+ (or STM32 / ESP32)
```c
#include "vde_precharge_fsm.h"

vde_context_t fsm;

int main(void) {
    // 1. Init FSM and configure VDE thresholds (e.g., 650V nominal grid)
    vde_fsm_init(&fsm);
    fsm.thresh_U1      = 400.0f;  // V
    fsm.thresh_Umin    = 400.0f;  // V
    fsm.thresh_Umax    = 800.0f;  // V
    fsm.thresh_Imax    = 100.0f;  // A
    fsm.thresh_IVmax   = 10.0f;   // A
    fsm.thresh_Tmax    = 85.0f;   // C
    fsm.thresh_delta_U = 5.0f;    // V, see the note below

    fsm.timeout_T1_ms  = 5000;    // Wait 5s before allowing precharge
    fsm.timeout_T2_ms  = 3500;    // Max 3.5s to precharge, see the note below
    fsm.timeout_T3_ms  = 1000;    // Overlap SV and SE for 1s
    
    while(1) {
        // 2. Gather Inputs (From MCU ADCs & SysTick)
        fsm.Ua = Get_Grid_Voltage();
        fsm.Ub = Get_Load_Voltage();
        fsm.I  = Get_Current();
        fsm.Temp_Rv = Get_Thermistor_Temp();
        fsm.current_tick_ms = Get_System_Millis();

        // 3. Map commands (e.g., received via Modbus)
        if (Modbus_Requested_Start()) fsm.cmd_start_precharge = true;
        if (Modbus_Requested_Reset()) fsm.cmd_reset_fault = true;

        // 4. Process Logic
        vde_fsm_tick(&fsm);

        // 5. Drive Hardware Outputs (Relays/Contactors)
        Set_Precharge_Relay_GPIO(fsm.sv_breaker_closed);
        Set_Main_Contactor_GPIO(fsm.se_breaker_closed);
        Set_Active_Discharge_GPIO(fsm.active_discharge_on);
        
        delay_ms(10); 
    }
}
```

**Choosing ΔU and T2.** The suggested values in VDE SPEC 90037 Table 9.1 are ΔU = 15 V and T2 = 4 s. This example uses ΔU = 5 V and T2 = 3.5 s instead, for two reasons:

* The timing condition T1 > T2 + T3 does not hold with the suggested values: with T1 = 5 s and T3 = 1 s, T2 = 4 s gives 5 s > 5 s, which is false. T2 = 3.5 s gives 5 s > 4.5 s.
* ΔU is the voltage difference left across the main contact when it closes. A larger ΔU lets it close onto a larger inrush current, so 5 V is a safer margin than 15 V.

Check both values against your own sector (capacitance, resistor and grid voltage) before use. The unit tests in `tests/test_fsm.c` deliberately run with the values suggested by the VDE, so they stay comparable with the specification.

## 📉 Droop Response

In a DC microgrid run by droop control, the bus voltage is the message: it drops when the sources cannot keep up with demand and rises when there is more power than needed (VDE SPEC 90037, Sections 5.6 and 10.1.2). A pre-charge device has no power electronics, so it cannot follow a droop curve itself. What it can do is read that message and act on it. `vde_droop.h` adds this on top of the FSM:

* **Voltage bands and operating states:** Classifies `Ua` into bands B1 to B7 (Table 7.1) and, from the time spent in a band, into operating states A1 to A7 (Table 7.2). Both are outputs you can expose over Modbus (Section 7.4 makes monitoring the duration mandatory).
* **Power limits for the connected drive:** Computes the operating range of the connected device (Section 10.3.5): no current outside `Umin < u < Umax` (Figure 10.11), and, for devices that support load reduction, a consumption limit that falls across B2 and a feed-back (braking) limit that falls across B4 (Figure 10.12). The limits are given in A and in W (`p = u * i`) for the drive's own controller to apply, and stay at zero until the sector is in normal operation (Sections 9.4 and 9.7).
* **Pre-charge start window:** Lets pre-charging start only while `Ua` is in the nominal band B3 (Table 7.1: in B2 "loads have to be reduced").
* **Priority load shedding:** Optionally disconnects the sector when `Ua` stays below U2 (band B2) for a set time (Section 7.4.3, state A2: "it may be possible to shed loads"). Each device gets its own delay, so the least important sectors go first and the voltage itself tells every device when to act.
* **Reconnection through pre-charge:** A shed sector comes back only after the bus has recovered, through the full Table 9.1 sequence (T1, pre-charge, main charging), never by closing SE onto a discharged sector (Section 9.8).

The device does not regulate current: the drive or converter behind it applies the limits. Droop curves for active supply and storage converters (Table 10.3) live in those converters.

### Operating Range of the Connected Device

Figure 10.12 shape with the defaults on a 650 V grid (`load_reduction = true`):

```text
 i_DC |
Imax  |                               +--------------------+
      |                           /                        |
      |                      /                             |  consumption limit
      |                 /                                  |  (i > 0, sink)
      |             /                                      |
      |         /                                          |
   0  +----+-----------------------------------------------+-----> u_DC
      |    |                                             /    feed-back limit
      |    |                                           /      (i < 0, source)
Imin  |    +-----------------------------------------+
          400                        620            750   800 V
          U1                         U2             U3    U4
       B1  |           B2             |     B3       | B4  | B5 ...
```

Full power across B3. The consumption limit falls linearly to zero across B2 and the feed-back limit across B4. Outside U1 to U4 the device may neither draw nor feed power. Currents use the passive sign convention of Section 10.3.1 (positive into the device).

### Example: Adding the Droop Response
```c
#include "vde_precharge_fsm.h"
#include "vde_droop.h"

vde_context_t fsm;
vde_droop_t droop;

int main(void) {
    // 1. Init the FSM as above (thresh_Umin = 400V and thresh_Umax = 800V match Table 7.1)
    vde_fsm_init(&fsm);
    // ...

    // 2. Init the droop response with the Table 7.1 limits of a 650 V grid
    vde_droop_init(&droop, VDE_NOMINAL_650V);   // or VDE_NOMINAL_540V
    droop.load_Imax      = 50.0f;   // A, e.g., drive rating (motoring)
    droop.load_Imin      = -40.0f;  // A, e.g., drive rating (braking energy fed back)
    droop.load_reduction = true;    // Drive accepts a power limit (Figure 10.12)

    droop.shed_enable    = true;    // Sheddable sector. Priority = delay:
    droop.shed_delay_ms  = 500;     //   shorter delays are shed first
    droop.shed_hyst_U    = 20.0f;   // V, recover at 640V or more ...
    droop.auto_reconnect = true;    // ... then T1, pre-charge and main charging again

    if (!vde_droop_config_valid(&droop)) {
        // Refuse to run with inconsistent limits
    }

    while(1) {
        // 3. Gather Inputs as above, then tick the droop response BEFORE the FSM
        vde_droop_tick(&droop, &fsm);
        vde_fsm_tick(&fsm);

        // 4. Drive Hardware Outputs as above, and pass the limits on
        Modbus_Set_Drive_Power_Limit_W(droop.p_sink_max);
        Modbus_Set_Drive_Regen_Limit_W(-droop.p_source_max);
        Modbus_Publish_Grid_State(droop.band, droop.opstate);
    }
}
```

`vde_droop_tick()` writes three FSM fields: `inhibit_precharge` (every tick), `cmd_disconnect` (when it sheds) and `cmd_start_precharge` (only with `auto_reconnect`, after its own shed). Both new FSM inputs can also be used without the droop response: `cmd_disconnect` opens SV and SE from states 2 to 4 and restarts at state 0, `inhibit_precharge` holds state 1 and restarts T1.

### Defaults and Where They Come From

| Setting | Default | Source |
|---|---|---|
| `band_U1` ... `band_U6` | 400, 620 (485 on 540 V grids), 750, 800, 880, 2000 V | Table 7.1 |
| `start_Umin`, `start_Umax` | U2, U3 (band B3) | Table 7.1: in B2 "loads have to be reduced", so no new load there |
| `load_Umin`, `load_Umax` | U1, U4 | Section 10.3.5; widest range Table 10.3 allows; breakers disconnect beyond (7.1.5) |
| `load_Imax`, `load_Imin` | 0 A | Rating of the connected device: must be set |
| `load_reduction` | off (Figure 10.11) | Section 10.3.5: only for devices that support it |
| `load_US`, `load_US_full` | U1, U2 | Reduce consumption across B2, the lowest gain (Table 7.1) |
| `load_UQ_full`, `load_UQ` | U3, U4 | Reduce feed-back across B4, zero at the U4 trip threshold (7.3.4, 7.6) |
| `filter_TFZ_s`, `filter_TFN_s` | 0 s (no filter) | Figure 10.8 and Table 10.4 give the filter, not its values |
| `shed_enable` | off | Section 7.4.3: loads *may* be shed |
| `shed_U` | U2 | Table 7.1: below U2 is the emergency band B2 |
| `shed_delay_ms` | 1 ms | Table 7.2: B2 becomes A2 after 1 ms. Set longer delays for more important sectors |
| `shed_hyst_U` | 0 V | Not in the spec: set it per site, larger than the voltage rise your own sector causes when it sheds |
| `reconnect_delay_ms` | 0 ms | Not in the spec: T1 (Table 9.1) runs in full afterwards anyway |
| `auto_reconnect` | off | The FSM starts on command; Section 9.7 describes a voltage-triggered start |

Voltages are between L+ and L- (VDE Chapter 7). Note that VDE uses U1 twice: 400 V in Table 7.1 (`band_U1`) and the pre-charge start threshold of Table 9.1, suggested at 520 V (`thresh_U1`). The sub-millisecond disconnections of Section 7.1.5 (below U1, above U5) depend on how often you tick: with a 10 ms loop they need a hardware comparator.

## 🧪 Tests

Host unit tests (no external framework) cover the FSM paths and the droop response: bands, operating states, limits, filter, start window, shedding delays, hysteresis, priority shedding of three sectors on one bus, reconnection through pre-charge and tick counter wrap-around.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
```

## 📜 License
This project is licensed under the GNU Affero General Public License v3.0 (AGPL-3.0) - see the [LICENSE](LICENSE) file for details.

## 🇪🇺 Acknowledgements
This open-source component was developed as part of research into modular DC Microgrids for Small and Medium Enterprises (SMEs), funded by Norte 2030.