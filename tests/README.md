# APPS-BSPD Software Testing

Automated tests for the APPS/BSPD firmware logic. They run a development computer and not on the microcontroller.
This project utilizes the Unity C test framework, as well as CMake/CTest.


**145 tests in 10 suites**: 111 unit tests and 34 integration tests. This should cover the whole main-loop pass.

## Tests:
|           | **Unit Tests** | **Integration Tests** |
|-----------|---------------------------|---------------------------|
|What they run|One function with hand-picked inputs|`AppsProcess()`: raw ADC readings and a clock go in, DAC values and the inhibit signal come out|
|What they catch|Error on math logic or wrong boundaries within a function|Wrong wiring between functions and a state that must survive from one loop pass to the next|
|Location|[tests/unit/](tests/unit/)|[tests/integration/](tests/integration/)|

A failing unit tests points at one function while a failing integration tests ays something in the chain is wrong. Utilize unit tests to find where.

## Running the Tests:

### Prerequisites:

- CMake 3.20 or newer
- Native C Compiler
  - _MinGW-w64 recommended_
- [Unity C Testing Framework](https://github.com/ThrowTheSwitch/Unity)
  - _Included in the test directory._

#### From a terminal:

```sh
cmake -S tests -B tests/build -G Ninja
cmake --build tests/build
ctest --test-dir tests/build --output-on-failure
```

> Use -G "MinGW Makefiles" instead of -G Ninja if Ninja is not installed.

#### From CLion (Personal Preference):

1. Open `tests` as a CMake Project
2. Reload CMake Project
3. Pick **All CTest** in run configeration. Press Run. Each suite should show as one result.
4. To run a single suite, pick its program, Press Build, then run.

### Test Suites:

Every suite is its own program with its own `main()`. 

| CTest name | Test file | Function under test | Tests | What it covers |
|---|---|---|---|---|
| `ADC_Conversion` | [`unit/test_adc_conversion.c`](unit/test_adc_conversion.c) | `AdcToSensorCounts()` | 7 | Divider compensation, rounding, saturation at 4095 |
| `Sensor_Permille` | [`unit/test_sensor_permille.c`](unit/test_sensor_permille.c) | `GetSensorPermille()` | 18 | Pedal position 0 to 1000 from one sensor, boundaries, zero range, real calibration values |
| `Clampdac` | [`unit/test_clampdac.c`](unit/test_clampdac.c) | `ClampDac()` | 11 | Clamping to the 12-bit DAC range 0 to 4095 |
| `Throttle_Permille` | [`unit/test_throttle_permille.c`](unit/test_throttle_permille.c) | `GetThrottlePermille()` | 12 | Higher of the two sensors wins, capped at 1000 |
| `Sensors_Valid` | [`unit/test_sensors_valid.c`](unit/test_sensors_valid.c) | `AreSensorsValid()` | 14 | Each reading inside its own limits, limits inclusive, inverted limits |
| `Calibration_Valid` | [`unit/test_calibration_valid.c`](unit/test_calibration_valid.c) | `CalibrationIsValid()` | 12 | Lower below upper, upper at most 4095, erased flash |
| `Mismatch_Timer` | [`unit/test_mismatch_timer.c`](unit/test_mismatch_timer.c) | `UpdateMismatchFault()`, `MismatchTimerReset()` | 15 | Fault only after more than 100 ms, restart after a glitch, clock wraparound |
| `Throttle_Brake_Latch` | [`unit/test_throttle_brake_latch.c`](unit/test_throttle_brake_latch.c) | `NextThrottleBrakeLatch()` | 17 | Trip and clear thresholds, hysteresis, fault and invalid-sensor handling |
| `Brake_Pressed` | [`unit/test_brake_pressed.c`](unit/test_brake_pressed.c) | `BrakeIsPressed()` | 5 | Brake threshold boundary: 1072 released, 1073 pressed |
| `Apps_Pipeline_Integration` | [`integration/test_apps_pipeline.c`](integration/test_apps_pipeline.c) | `AppsProcess()` | 34 | Whole loop pass, see below |

> The functions live in [`Core/Src/apps_logic.c`](../Core/Src/apps_logic.c), [`Core/Src/apps_conversion.c`](../Core/Src/apps_conversion.c) and [`Core/Src/apps_pipeline.c`](../Core/Src/apps_pipeline.c).

### Integration Tests:


| Scenario group | Tests | What it proves |
|---|---|---|
| Power-up | 3 | Starts latched; a released pedal enables the output; a pressed pedal at power-up keeps it inhibited |
| Pedal sweep | 7 | 0, 10, 25, 50, 75 and 100% give the right permilles from raw ADC; DAC values are 918 and 752 |
| Unplugged or shorted sensors | 5 | Output is shut down, DACs go to 0, fault is raised; reconnecting works only with the pedal released |
| Sensor mismatch | 6 | No fault at exactly 100 ms, fault at 101 ms; recovery; a short glitch restarts the timer; a dropout cancels the timer; clock wraparound |
| Brake plus throttle | 7 | Brake with throttle at or above 25% latches; releasing the brake alone does not unlatch; unlatching needs 5.0% or less |
| Bad calibration | 3 | Erased and inverted limits pass nothing through; the default calibration is accepted |
| Different sensor ranges | 2 | Each sensor is scaled by its own range; the DAC tolerance comes from sensor 1's range |
| Safety sweep | 1 | About 650,000 combinations of sensor and brake readings, checking that the output is never enabled when it should not be |

The tests use fixed raw ADC readings for each pedal position, worked out by hand, instead of computing them. For example, 50% pedal is raw 1678 on sensor 1: (1678 x 100 + 36) / 72 = 2331 sensor counts, which is 417 above the lower limit of 1914, and 417 x 1000 / 835 = 499 permille.

## Reference values

The tests keep their own copies of these numbers on purpose. If someone changes a threshold in the firmware by accident, a test fails.

| Value | Number | Where it comes from |
|---|---|---|
| Input divider | 72% | `SensorCounts = min(4095, round(ADCCounts x 100 / 72))` |
| Default calibration, sensor 1 | 1914 to 2749 | `LoadDefaultCalibration()` in `main.c` |
| Default calibration, sensor 2 | 1079 to 1914 | Same; both ranges are 835 counts |
| Brake threshold | 1073 counts | Midpoint of 0.49 V released and 1.24 V engaged: 865 mV |
| APPS mismatch | More than 10.0% for more than 100 ms | `APPS_MISMATCH_PERMILLE`, `APPS_MISMATCH_TIME_MS` |
| Latch trips | Brake pressed and throttle at or above 25.0% | `APPS_TRIP_PERMILLE` |
| Latch clears | Throttle at or below 5.0% | `APPS_CLEAR_PERMILLE` |
| DAC outputs | Lower-limit offset plus or minus 10% of sensor 1's range | 918 and 752 with the default calibration |

## Warning: What tests do not verify:

Current tests only run as software on a development computer. They do not verify any hardware behavior.

