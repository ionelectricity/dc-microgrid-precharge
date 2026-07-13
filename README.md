# VDE 90037 DC Microgrid Pre-Charge Controller

![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)
![Standard](https://img.shields.io/badge/C-C99%2F11-orange.svg)
![Status](https://img.shields.io/badge/Status-Active-brightgreen.svg)

An industrial-grade, hardware-agnostic, ANSI C implementation of the **VDE SPEC 90037 V1.0** (Table 9.1) Pre-Charge State Machine for DC Microgrids. 

This library provides the core logic required to safely connect capacitive DC loads to an active DC microgrid, mitigating inrush currents while protecting equipment against overvoltage, undervoltage, and overcurrent conditions.

## 🚀 Features
* **100% Hardware Agnostic:** Uses an Input/Output Context Struct pattern. It contains zero hardware-specific code (no direct register access, no timers).
* **Industrial Safe-Resets:** Rejects Modbus reset commands if physical grid fault conditions (e.g., overvoltage) are still present, preventing rapid bounce-loops.
* **Active Discharging:** Implements VDE Section 9.9 requirements, automatically engaging an active dump resistor when breakers are open.
* **Universal Portability:** Drop the `.c` and `.h` files into any MCU project (TI MSPM0, STM32, ESP32, NXP, Arduino) and compile.

## 📊 State Machine Diagram

```mermaid
stateDiagram-v2
    [*] --> State0_NotReady : Power On

    State0_NotReady --> State1_Waiting : Ua >= U1
    
    State1_Waiting --> State2_PreCharging : Start Cmd & t <= T1
    State1_Waiting --> State0_NotReady : Ua < Umin
    
    State2_PreCharging --> State3_MainCharging : |Ua - Ub| <= dU
    State2_PreCharging --> State5_ErrorVoltage : t > T2 & |Ua - Ub| > dU
    State2_PreCharging --> State6_ErrorCurrentPre : I >= IVmax
    
    State3_MainCharging --> State4_NormalOp : t >= T3
    
    State4_NormalOp --> State7_ErrorUnderVolt : Ua < Umin
    State4_NormalOp --> State8_ErrorOverVolt : Ua > Umax
    State4_NormalOp --> State9_ErrorOverCurr : I > Imax
    State4_NormalOp --> State10_ErrorOverTemp : Temp > Tmax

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
    fsm.thresh_delta_U = 15.0f;   // V

    fsm.timeout_T1_ms  = 5000;    // Wait 5s before allowing precharge
    fsm.timeout_T2_ms  = 4000;    // Max 4s to precharge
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

## 📜 License
This project is licensed under the GNU General Public License v3.0 (GPLv3) - see the [LICENSE](LICENSE) file for details.

## 🇪🇺 Acknowledgements
This open-source component was developed as part of research into modular DC Microgrids for Small and Medium Enterprises (SMEs), funded by Norte 2030.