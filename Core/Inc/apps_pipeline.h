//
// One full pass of the APPS/BSPD main loop, with no hardware access.
//
// main.c fills in AppsInputs_t from the hardware, calls AppsProcess(), then
// writes AppsOutputs_t to the DACs and the inhibit pin. The integration tests
// call exactly the same function with made-up inputs.
//

#ifndef APPS_BSPD_APPS_PIPELINE_H
#define APPS_BSPD_APPS_PIPELINE_H

#include <stdint.h>
#include "apps_logic.h"

/* Calibration limits, in sensor-side counts (same values as ee.sens1Lower, ...). */
typedef struct
{
    uint32_t sens1Lower;
    uint32_t sens1Upper;
    uint32_t sens2Lower;
    uint32_t sens2Upper;
} AppsCalibration_t;

/* Everything the loop reads from the outside world. */
typedef struct
{
    uint16_t apps1Adc;   /* raw ADC counts, APPS sensor 1 */
    uint16_t apps2Adc;   /* raw ADC counts, APPS sensor 2 */
    uint16_t brakeAdc;   /* raw ADC counts, brake reference */
    uint32_t nowMs;      /* current time in ms (HAL_GetTick() on the board) */
} AppsInputs_t;

/* What the loop remembers from one pass to the next. */
typedef struct
{
    MismatchTimer_t mismatchTimer;
    uint8_t         throttleBrakeLatched;
} AppsState_t;

/* Everything the loop wants the outside world to do. */
typedef struct
{
    uint8_t  sensorsValid;
    uint16_t apps1Permille;
    uint16_t apps2Permille;
    uint16_t throttlePermille;
    uint8_t  appsFault;
    uint8_t  brakesPressed;
    uint16_t brakePermille;
    uint8_t  throttleBrakeLatched;
    uint32_t dac1Out;
    uint32_t dac2Out;
    uint8_t  inhibitHigh;   /* 1 = drive the inhibit pin high (running), 0 = low (inhibited) */
} AppsOutputs_t;

/* Power-up state: latched (inhibited) until the throttle is seen released. */
void AppsStateInit(AppsState_t *state);

/* Runs one loop pass: raw ADC -> sensor counts -> validity -> permille ->
 * mismatch timer -> brake/throttle latch -> DAC values and inhibit signal. */
void AppsProcess(const AppsCalibration_t *cal,
                 AppsState_t *state,
                 const AppsInputs_t *in,
                 AppsOutputs_t *out);

#endif //APPS_BSPD_APPS_PIPELINE_H
