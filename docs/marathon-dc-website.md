# Marathon (November): droop response in C

Stream S4 of the "dc website" topic. Branch `marathon/dc-website`.

## Why

Gustavo on the DC website: "You say the project plans an open source controller that responds to droop control, so you'll have to implement all that in the ANSI C project for soft charge." The Core Topology page says that each converter on the bus reads the bus voltage and adjusts its power (droop control, as VDE SPEC 90037 describes it), and that the pre-charge logic is public on GitHub. The funded plan (Anexo) lists droop control among the control algorithms to evaluate (A4) and an open-source controller with pre-charge, control and monitoring.

## What changed

- `include/vde_droop.h`, `src/vde_droop.c` (new): the droop response of a pre-charge device.
- `vde_precharge_fsm.h/.c`: two new commands, both `false` after `vde_fsm_init()`, so existing code behaves as before.
  - `cmd_disconnect`: in states 2, 3 and 4, opens SV and SE and restarts at state 0. Faults take precedence; it is consumed in every state.
  - `inhibit_precharge`: while true, state 1 holds and restarts T1, so T1 runs in full once it clears.
- `tests/` (new): `test_fsm.c`, `test_droop.c` and a 30-line harness (`check.h`), run by CTest. No external framework.
- `CMakeLists.txt`: strict ISO C99 (`-std=c99`, no GNU extensions), `-Wall -Wextra -pedantic` on GCC/Clang, CTest.
- `examples/example_main.c`: `int main()` became `int main(void)` (clang `-Wstrict-prototypes`). Its output is byte-identical to `main`.
- `README.md`: Droop Response section (what, configuration, defaults and their sources, diagram of the characteristic), Tests section, state diagram (disconnect transitions; the 1 -> 2 label now reads `t >= T1`, as the code does).

## What a device without power electronics can do, from the spec

VDE SPEC 90037 V1.0 (en), 27.11.2024. Text from `ion-intelligent-electricity/Standards/ODCA/vde-spec-90037-v1-0--en--data.pdf.txt`; Table 7.2 and Figures 10.5, 10.8, 10.11, 10.12 are images, read from the PDF in the same folder.

| Spec | What it says | In the code |
|---|---|---|
| 5.6, 10.1.2, footnote 41 | The grid voltage is the communication medium of decentral group control | `vde_droop_tick()` reads only `Ua` |
| Table 7.1 | U1 400, U2 485 / 620, U3 750, U4 800, U5 880, U6 2000 V (L+ to L-); B2 "loads have to be reduced"; B3 "devices perform with their rated power"; B4 "devices may reduce their power" | `vde_band_t`, `band_U1`..`band_U6`, `vde_droop_init(.., VDE_NOMINAL_650V / 540V)` |
| 7.3.1, 7.1.5 | B1 is "< 400 V"; breakers disconnect when the voltage "exceeds" U4 (5 s at the latest) or U5 (1 ms), or drops below U1 (< 1 ms) | Limits belong to the band nearer B3; the FSM's `thresh_Umin`/`thresh_Umax` trips stay as they are |
| 7.4, Table 7.2, 7.4.3 | Monitoring the duration is mandatory; operating state from band and time (S1 < 50 us ... S4 > 60 s); A2: "it may be possible to shed loads"; A1: "possibly restart of precharging" | `vde_droop_opstate()`, output `opstate` |
| 6.1.2, 6.2.7, 9.8 | Isolate the sector below the permissible range so pre-charging can be reinitiated; switchable loads shut off on reduced DC voltage; recharging after a voltage drop as in 9.6 | Shedding through `cmd_disconnect`, return only through the Table 9.1 sequence |
| Table 10.1 | "Prioritization of consumers" and "continued operation if communication fails" (extended group control); 10.1.4: priorities can change at runtime | Priority = per-device `shed_delay_ms` / `shed_U`, settable over Modbus; the decision itself is local |
| 10.3.5, Figures 10.11, 10.12 | All devices draw or supply current only within Umin < u < Umax; devices with load reduction: consumption limit 0 at US rising with GS to Imax, feed-back limit Imin falling with GQ to 0 at UQ; "very steep slopes" for shutdown | `vde_droop_load_limits()`, outputs `i_sink_max`, `i_source_max`, `p_sink_max`, `p_source_max` |
| 10.3.1, Figure 10.8, Table 10.4 | p = u * i; input filter (1 + s TFZ)/(1 + s TFN), TFZ >= 0, TFN >= TFZ | Optional filter on the voltage used for the limits (backward Euler) |
| 9.4, 9.7 | Infeed controller released only after pre-charging (RF = 1); load during pre-charging must be limited | Limits are zero unless the FSM is in state 4 (`load_release`) |
| 9, Table 9.1 | U1 = 520 V suggested, may be lower for supply devices; T1 5 s; sequence 0 -> 1 -> 2 -> 3 -> 4 | Start window (default B3) via `inhibit_precharge`; T1 restarts after it |

Not implemented on purpose: the Table 10.3 droop curve (Figure 10.5). Section 10.3 asks for it in active supply and storage devices, which are current-controlled; this device is not one of them (Section 3.16). The website sentence about converters adjusting their power describes those converters.

## Conservative readings and defaults without a spec value

- Start window B3 only: Table 7.1 asks to reduce load in B2, so a load sector is not added there; the spec says nothing about connecting in B4, so the default also waits. Sectors with a supply or storage device behind them may need a lower `start_Umin` (Section 9 on U1) and no shedding; `vde_droop_config_valid()` rejects a start window below the shed threshold.
- Table 7.2 with a millisecond tick: S1 (< 50 us) cannot be seen, so a sampled band starts in S2, which is never milder than S1. At the shared limits (1 ms, 5 s) the later column applies. The unlabelled red cell B1/S4 is read as A1.
- Figure 10.12 defaults: consumption reduced across all of B2 (U1 to U2), feed-back across all of B4 (U3 to U4). B3 keeps full power (Table 7.1), and spreading the reduction over the whole band gives the lowest gain (Annex D.2.2 chose a low gain for stability margin). `load_reduction` is off by default (Figure 10.11), because the spec reserves Figure 10.12 for devices that support it.
- Shedding is off by default (7.4.3 says "may"). When on, it defaults to the earliest point the spec allows: below U2 for 1 ms (A2). Hysteresis and reconnect delay default to 0 because the spec gives none; T1 still runs after recovery. Recovery also requires the start window.
- `auto_reconnect` is off by default: the existing FSM starts on command only. With it on, the module issues the start command only after its own shed, and withdraws it if a fault occurs before the FSM uses it. Fault recovery stays manual, as before.
- A NaN measurement lands in B7 / A7, blocks pre-charging, gives zero limits and never sheds.

## Tests

Command: `cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug && cmake --build build && ctest --test-dir build --output-on-failure`

| Build | Result |
|---|---|
| GCC 11.5.0, Debug, `-std=c99 -Wall -Wextra -pedantic` | 0 warnings; `test_fsm` 53 checks, `test_droop` 201 checks, 0 failed |
| GCC 11.5.0, Release (`-O3`) | 2/2 tests passed |
| Clang 15.0.7, Debug | 0 warnings, 2/2 tests passed |
| GCC with `-fsanitize=address,undefined -fno-sanitize-recover=all` | 2/2 tests passed, no reports (runtimes checked with `ldd`) |
| GCC extra: `-Wconversion -Wsign-conversion -Wdouble-promotion -Wfloat-equal -Wshadow` on both sources | 0 warnings |
| cppcheck 2.22 (`warning,style,performance,portability`) | No findings |
| cppcheck 2.22 MISRA C:2012 addon, without the licensed rule texts | `vde_droop.c`: none. `vde_precharge_fsm.c`: the same rules as on `main` (12.1, 15.7, 16.4) |

The MISRA run is an indication, not a compliance claim.

What the tests cover: FSM regression (original sequence and timings), inhibit (holds state 1, restarts T1, ignored when connected), disconnect (from states 2 and 4, ignored in 0, 1 and faults, faults take precedence); band limits for 650 V and 540 V grids; every Table 7.2 column limit; Figure 10.11 and 10.12 values, slopes, bounds and monotonicity over 395 to 805 V; the filter against the closed-form backward Euler; start window in B2 and B4; zero limits until state 4; shedding delay and timer reset on short dips; hysteresis, reconnect delay and T1 before reconnection; three sectors on one bus with a textbook droop source (16 V per connected sector), where the two lowest priorities shed in order and the highest stays; the same bus cycling without hysteresis (why `shed_hyst_U` must be set per site); no auto start by default, and none after a fault; every SE closing happens with |Ua - Ub| <= dU; tick counter wrap-around; band timer saturation; NaN input.

Not tested: real hardware, ADC noise, Modbus or analog output wiring (firmware), and the response time of a real drive to the limits.

## Open for Gustavo

1. **Licence.** `LICENSE` is the GNU Affero GPL v3.0 text (GitHub also reports `agpl-3.0`). The README badge and License section say GPLv3, and so does the Anexo ("Código aberto (licença GPLv3)"). The website copy names no licence yet ("Open-Source Controller (planned)"), but the marathon checklist (`docs/marathon/dc-website/NOTES.md` in sampaio96/dc) plans to name the Anexo's GPLv3. AGPL-3.0 adds Section 13 (remote network interaction) to GPL-3.0. Only you can choose which one applies; then either `LICENSE` or the README (and the website) need to change. Nothing here changes either, and the new README section names no licence.
2. **Shedding priorities per site.** Which sectors may be shed, their delays and thresholds, and the hysteresis (larger than the voltage rise a sector causes when it drops out). The spec gives none of these values.
3. **Automatic reconnection.** Section 9.7 describes a voltage-triggered pre-charge start; the FSM starts on command. Should shed sectors return on their own (`auto_reconnect`)?
4. **Undervoltage trips still latch.** State 7 needs a reset command, as before. Sections 6.1.2, 7.4.3 (A1) and 9.8 allow pre-charging again after a voltage drop. Should state 7 recover on its own once the bus is back in B3?
5. **±350 V bipolar.** Table 7.1 is for L+ to L-, so `Ua` must be measured across both poles (700 V lies in B3 of the 650 V column). The Anexo gives the device a 350 to 750 V range; a sector fed pole to midpoint (350 V) is outside what Tables 7.1 and 7.2 describe, and its limits would have to be set by hand.
6. **Sub-millisecond trips.** Section 7.1.5 asks for disconnection within 1 ms below U1 and above U5. The library acts once per tick, so with a 10 ms loop this needs a hardware comparator. That is a hardware decision.
7. **Pre-existing FSM points, not changed.**
   - `cmd_reset_fault` stays latched outside the fault states. A reset sent during normal operation clears the next fault of type 5, 6 or 9 in the tick it occurs.
   - Table 9.1 row 9 lists |I| >= IVmax for the overcurrent error, but the code uses Imax for states 3 and up. That matches row 4 and looks like a typo in the table.
   - The README calls the code ANSI C, but it is C99 (`//`, `stdbool.h`, `stdint.h`). The build now checks strict ISO C99.
8. **Website wording (for the copy stream, not changed here).** The code backs this up: the pre-charge logic responds to the bus voltage. It reports bands and operating states, passes power limits to the drive, and can shed and reconnect its sector by priority. The device itself does not adjust power; the converters do. Modbus and OPC UA are still not in this repository, so "planned" remains accurate for the full controller.
