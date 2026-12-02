# Changes Made to Main for the Integration Test (APPS-BSPD) 

> just personal notes - not very important
## Summary

The decision making in `main.c`'s main loop was moved to a hardware-free function, `AppsProcess()`, 34 tests now run that function with fake readings and a fake clock.

### Reason:
The loop in `main.c` mixes hardware with decisions. Tests running locally can't touch hardware parts
so all hardware components stay in `main.c`. Every decision now lives in `apps_pipeline.c. Both the firmware and tests call the same functin

New integration test calls in the same order the loop did.

## Adjustments to `main.c`

### Removed
- The block in the while (1) loop from AdcToSensorCounts(rawS1) down to the two HAL_DAC_SetValue calls: the validity check, the if/else with the permille, timer and DAC math, and the call to UpdateThrottleBrakeLatch().
- The function UpdateThrottleBrakeLatch() and its prototype. Its brake and latch logic is now inside AppsProcess(); its GPIO write moved into the loop.
- static MismatchTimer_t appsMismatchTimer. The timer now lives inside appsState.
### Added
- #include "apps_pipeline.h"
- static AppsState_t appsState;
- AppsStateInit(&appsState); just before the loop. It resets the timer and starts the latch at 1, which matches the old throttleBrakeLatched = 1 power-up value.
- In the loop: build AppsCalibration_t from ee, build AppsInputs_t from the raw readings, brakeAdc and HAL_GetTick(), call AppsProcess(), then copy the outputs into the globals.

## The test file: how it is built

`test_apps_pipeline.c` has 34 tests in eight groups. Every test is a short story told in `Step(...)` calls, one per loop pass, followed by checks on the outputs.

TBC