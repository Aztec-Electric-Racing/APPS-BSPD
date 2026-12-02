//
// One full pass of the APPS/BSPD main loop. See apps_pipeline.h.
//

#include "apps_pipeline.h"
#include "apps_conversion.h"

#define ADC_MAX_COUNTS          4095U
/* The two DAC outputs sit this far (as a fraction of sensor 1's range) either
 * side of the sensor offset. Same 10% as SENS_ACCEPTABLE_DIFF in main.c. */
#define DAC_TOLERANCE_FRACTION  0.10f

static uint32_t AbsDiff(uint32_t a, uint32_t b)
{
    return (a > b) ? (a - b) : (b - a);
}

void AppsStateInit(AppsState_t *state)
{
    MismatchTimerReset(&state->mismatchTimer);
    state->throttleBrakeLatched = 1U;
}

void AppsProcess(const AppsCalibration_t *cal,
                 AppsState_t *state,
                 const AppsInputs_t *in,
                 AppsOutputs_t *out)
{
    uint16_t s1 = AdcToSensorCounts(in->apps1Adc);
    uint16_t s2 = AdcToSensorCounts(in->apps2Adc);
    uint16_t range1 = (uint16_t)AbsDiff(cal->sens1Upper, cal->sens1Lower);
    uint16_t range2 = (uint16_t)AbsDiff(cal->sens2Upper, cal->sens2Lower);

    out->sensorsValid = AreSensorsValid(s1, s2,
                                        cal->sens1Lower, cal->sens1Upper,
                                        cal->sens2Lower, cal->sens2Upper);
    if (out->sensorsValid)
    {
        out->apps1Permille = GetSensorPermille(s1, cal->sens1Lower, range1);
        out->apps2Permille = GetSensorPermille(s2, cal->sens2Lower, range2);
        out->throttlePermille = GetThrottlePermille(s1, s2,
                                                    cal->sens1Lower, range1,
                                                    cal->sens2Lower, range2);
        out->appsFault = UpdateMismatchFault(&state->mismatchTimer,
                                             out->apps1Permille, out->apps2Permille,
                                             in->nowMs);
        int32_t offset = (int32_t)AbsDiff(cal->sens1Lower, cal->sens2Lower);
        int32_t tolerance = (int32_t)(range1 * DAC_TOLERANCE_FRACTION);
        out->dac1Out = ClampDac(offset + tolerance);
        out->dac2Out = ClampDac(offset - tolerance);
    }
    else
    {
        /* Out of range: everything to zero, outputs at 0 V, fault raised. */
        out->throttlePermille = 0U;
        out->apps1Permille = 0U;
        out->apps2Permille = 0U;
        MismatchTimerReset(&state->mismatchTimer);
        out->dac1Out = 0U;
        out->dac2Out = 0U;
        out->appsFault = 1U;
    }

    out->brakesPressed = BrakeIsPressed(in->brakeAdc);
    out->brakePermille = (uint16_t)(((uint32_t)in->brakeAdc * 1000U) / ADC_MAX_COUNTS);

    state->throttleBrakeLatched = NextThrottleBrakeLatch(state->throttleBrakeLatched,
                                                         out->sensorsValid,
                                                         out->appsFault,
                                                         out->brakesPressed,
                                                         out->throttlePermille);
    out->throttleBrakeLatched = state->throttleBrakeLatched;
    out->inhibitHigh = (uint8_t)(out->sensorsValid && !state->throttleBrakeLatched);
}
