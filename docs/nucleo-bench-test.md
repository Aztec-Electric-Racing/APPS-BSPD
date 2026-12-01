# APPS and brake interlock bench guide

This guide describes the current firmware logic on the custom board. It is a low-voltage logic test; it does not prove motor torque removal or vehicle-level rule compliance. On a Nucleo-F446RE, PA3 is also USART2 RX for the ST-LINK serial console, so that default console setup conflicts with using PA3 as the brake ADC input.

## Read the serial output

`STATUS` reports three distinct things:

- **ADC pin counts and mV** are the current measured values at the MCU pins. APPS inputs are PC4/APPS1 and PC5/APPS2; brake is PA3.
- **Travel estimate** is each channel normalized against its own saved `SAVE LOWER` / `SAVE UPPER` calibration and clamped to 0–100%. `Throttle estimate` is the higher normalized channel. It is diagnostic telemetry, not a motor torque command. It is 0 on range faults, while a mismatch fault retains the measured estimate. Use ADC counts/mV to see the actual input.
- **Mismatch** is the absolute difference between the two calibrated travel percentages, in percentage points, followed by `OK`, `PENDING`, `FAULT`, or `N/A`. It is the APPS plausibility comparison. `PENDING` means the difference exceeds 10 percentage points but has not yet lasted over 100 ms. The separate sensor-voltage delta is diagnostic only; its normal value is nonzero even when the travel percentages agree.
- **Latch** is the firmware shutdown latch state. `Inhibit PA7` is the logic level the firmware reads/drives at PA7: HIGH releases the inhibit and LOW asserts it. Measure PA7 with a high-impedance meter to confirm the electrical level. A measured 1.3 V is not a valid logic HIGH and points to the output circuit, loading, wiring, or measurement point even if the serial field says HIGH.
- **Brake ADC %FS** is the brake ADC reading as a percentage of full ADC scale. It is not brake pedal travel. `PRESSED` is determined by the configured threshold.

The `Unknown command` response means the firmware received a non-empty line that is not a supported command. Send one command followed by Enter; use `HELP` for the list. USB CDC is a byte stream, so a host may split or combine receive chunks; line endings delimit commands and output records.

## Input scaling and endpoint values

The APPS input divider is configured as 51/100. With a 3.300 V ADC reference and 12-bit counts:

| Signal-side voltage | MCU pin voltage after 51% divider | Approx. ADC counts |
| --- | ---: | ---: |
| APPS1 lower: 1.543 V | 0.787 V | 976 |
| APPS2 lower: 0.870 V | 0.444 V | 551 |
| APPS1 upper: 2.216 V | 1.130 V | 1,402 |
| APPS2 upper: 1.543 V | 0.787 V | 976 |

Counts are calculated as `pin_voltage / 3.300 V * 4095`; actual readings vary with source, divider tolerance, ADC reference, and rounding. `STATUS` compensates ADC readings by 100/51 and compares those values against saved calibration endpoints. The upper endpoints are therefore not safe to assume from nominal voltages alone: read the actual values, then save each endpoint while the source is set to it.

The brake divider is configured as 72/100. Brake is considered pressed at the midpoint between 0.490 V released and 1.240 V engaged on the signal side, converted through that divider to ADC counts. Brake input validity ranges are not independently checked by the present firmware; the analog input is only classified as released/pressed by this threshold.

## Calibration and clear state

1. Keep motor/inverter and vehicle wiring disconnected. Connect source grounds to board ground. Apply only 0–3.3 V to MCU ADC pins; if injecting signal-side voltage before a divider, confirm the divider wiring and resulting MCU voltage first.
2. Set APPS1/APPS2 to the intended released endpoints and send `SAVE LOWER`.
3. Set APPS1/APPS2 to the intended full-travel endpoints and send `SAVE UPPER`.
4. Send `GETSAVED`; make sure both lower values are below their upper values. Send `STATUS` and compare actual ADC pin mV and compensated endpoint mV with the intended values.
5. To clear a startup/fault latch, both inputs must be valid, there must be no active APPS mismatch, and demand must be **below 5%**. Exactly 5% does not clear it.

Saving writes calibration to flash. Do not repeatedly save during functional tests.

## Test matrix

Start tests from a known clear state unless the row says otherwise. Keep APPS channels at the same normalized percentage by interpolating between each channel's own saved endpoints. `INHIBIT HIGH` means PA7 is commanded high (nominally near 3.3 V with a light measurement load); `LOW` means nominally near 0 V.

| Case | Inputs | Expected firmware result |
| --- | --- | --- |
| Released | APPS1 0%, APPS2 0%, brake released | APPS OK; travel/demand near 0%; latch clear; PA7 HIGH |
| 25% acceleration | APPS1 25%, APPS2 25%, brake released | APPS OK; demand near 25%; no brake/APPS trip; PA7 HIGH if latch was clear |
| Full travel | APPS1 100%, APPS2 100%, brake released | APPS OK; demand near 100%; PA7 follows existing latch state (a prior trip stays latched above 5%) |
| APPS1 below/above saved range | APPS1 outside its own endpoints; APPS2 valid | APPS FAULT; travel estimate shows the clamped endpoint; throttle estimate 0%; latch set; PA7 LOW |
| APPS2 below/above saved range | APPS2 outside its own endpoints; APPS1 valid | APPS FAULT; travel estimate shows the clamped endpoint; throttle estimate 0%; latch set; PA7 LOW |
| Sensors agree | Both normalized channels at 40% / 45% | No mismatch fault (5 percentage-point difference); latch otherwise unchanged |
| Sustained mismatch | APPS1 40%, APPS2 55%, brake released | Difference is 15 percentage points; after it persists for over 100 ms, APPS FAULT and latch set; PA7 LOW |
| Short mismatch | Difference over 10 percentage points for less than 100 ms, then agreement | No sustained mismatch fault; it must not set a new mismatch latch |
| Brake, low throttle | Both APPS 10%, brake pressed | No APPS/brake trip; PA7 remains HIGH if previously clear |
| Brake at 24% | Both APPS 24%, brake pressed | No APPS/brake trip; PA7 remains HIGH if previously clear |
| Brake at exactly 25% | Both APPS 25%, brake pressed | Current code trips only above 25%; equality does not trip |
| Brake above 25% | Both APPS above 25%, brake pressed | Latch sets; PA7 LOW |
| Brake release after trip | Brake released; APPS remains above 5% | Latch remains set; PA7 LOW |
| Clear after trip | Both APPS below 5%, valid and agreeing; brake either state | Latch clears; PA7 HIGH |
| Brake threshold | Sweep PA3 around computed midpoint | `released` below threshold; `PRESSED` at or above threshold |

`APPS: OK` describes current sensor range/mismatch health; it does not mean the latch is clear. A prior APPS or brake trip can leave `Latch: SET` and `Inhibit PA7: LOW` after the APPS fault has recovered. The latch clears only below 5% with valid, agreeing sensors.

## Reading the supplied log/table

At the start of the supplied log, counts 1410 and 992 correspond to about 1.136 V and 0.799 V at the MCU pins, or about 2.23 V and 1.57 V after nominal divider compensation. The saved highs shown there were 2.208 V and 1.554 V, so both readings are just above the saved upper endpoints; `APPS: FAULT` is expected until calibration endpoints match the actual input values. The later counts around 1155 and 796 are within the saved ranges and produce about 41.5% and 56.2%. Those estimates differ by about 14.7 percentage points, so `Mismatch` should progress from `PENDING` to `FAULT` after 100 ms in the current code. If a log continues to say `APPS: OK` and `Mismatch: ... (OK)` for that stable input, confirm the flashed build; the newly added mismatch field exposes the inconsistency.

The table says the released-state inhibit measured about 1.3 V despite expecting HIGH. A 1.3 V measurement at PA7 is not a valid logic HIGH. If `STATUS` reports `Inhibit PA7: HIGH`, measure directly at PA7 with the downstream load disconnected and a high-impedance meter. A mismatch between the serial logic level and pin voltage is an electrical output/path issue, separate from APPS calculations.

The normal released sensor voltages in the supplied table differ by about 673 mV (1.543 V vs 0.870 V). That is not by itself a fault: the plausibility test compares normalized travel, not millivolts. The logged `APPS_DIFF` was that voltage difference and was easy to confuse with the actual rule comparison; the updated status labels distinguish them.

The table's nominal expected ADC counts should be corrected to approximately 976, 551, 1402, and 976 for APPS1 lower, APPS2 lower, APPS1 upper, and APPS2 upper respectively, using the configured 51% divider. The older counts 985/555/1415/985 correspond to slightly different scaling/rounding assumptions.

## 2027 Formula SAE scope

Formula SAE 2027 V1.0 T.4.2 requires redundant APPS fault detection and stopping EV motor power for a sustained implausibility; EV.4.7 requires a brake/APPS plausibility shutdown when mechanical brakes are engaged with APPS above 25%, held until APPS is below 5%. This firmware implements a programmable bench interlock with related thresholds. It is not by itself proof of vehicle compliance: validate actual APPS sensor transfer functions, open/short detection and return-to-zero behavior, signal validity, timing under worst-case load, and the motor shutdown path with the vehicle system owners.

Also, EV.8.7 requires a **standalone nonprogrammable BSPD** in addition to EV.4.7. It monitors hard braking together with tractive-system current corresponding to 5 kW for more than 0.5 s, and opens the Shutdown Circuit for an open/short sensor input. The firmware in this repository does not measure tractive current or implement that standalone BSPD function. Do not treat the MCU APPS/brake interlock as a replacement for the BSPD.

Official rules are published on the [Formula SAE Rules resources page](https://www.fsaeonline.com/cdsweb/gen/DocumentResources.aspx); SAE identifies the 2027 rules as published [here](https://www.fsaeonline.com/cdsweb/app/NewsItem.aspx?NewsItemID=219f84d4-72a6-4672-9125-7f69d790ae3a). Confirm rule wording against the official 2027 Rules V1 PDF and current official interpretations before design sign-off.
