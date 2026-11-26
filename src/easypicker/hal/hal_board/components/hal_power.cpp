#include <Arduino.h>
#include <math.h>
#include "../hal_board.h"
#include "../hal_config.h"
#include "../../adc_cal.h"

namespace
{
    constexpr float kAdcReferenceMv = 3300.0f;
    constexpr float kAdcFullScale = 4095.0f;
    constexpr float kAdcSaturationMillivolts = 3200.0f;
    constexpr uint16_t kAdcTimeout = 0xFFFFu;

    ADC_CAL::Curve vinCurve;
    ADC_CAL::Curve tempCurve;

    uint16_t lastVinRaw = 0;
    uint16_t lastTempRaw = 0;

    float rawToMillivolts(uint16_t raw, const ADC_CAL::Curve& curve)
    {
        if (curve.isCalibrated())
        {
            return curve.toMillivolts(raw);
        }
        return static_cast<float>(raw) * kAdcReferenceMv / kAdcFullScale;
    }

    float ntcToCelsius(float ntcOhm)
    {
        if (ntcOhm <= 0.0f)
        {
            return NAN;
        }

        const float nominalKelvin = HAL_NTC_NOMINAL_C + 273.15f;
        const float inverseKelvin = (1.0f / nominalKelvin) + (logf(ntcOhm / HAL_NTC_NOMINAL_OHM) / HAL_NTC_BETA);
        return (1.0f / inverseKelvin) - 273.15f;
    }

    void describeCurve(const char *name, const ADC_CAL::Curve &curve)
    {
        if (!curve.isCalibrated())
        {
            Serial.printf("%s cal: not calibrated, using raw/4095*3300mV\n", name);
            return;
        }

        Serial.printf("%s cal: %u points", name, curve.pointCount());
        for (uint8_t index = 0; index < curve.pointCount(); index++)
        {
            Serial.printf(" [%u->%.1fmV]", curve.point(index).raw, curve.point(index).millivolts);
        }
        Serial.printf("\n");
    }
} // namespace

void HAL_Board::powerInit()
{
    power.vinVolts = 0.0f;
    power.vinMillivolts = 0.0f;
    power.temperatureC = 0.0f;
    power.ntcOhm = 0.0f;
    power.valid = false;

    describeCurve("vin", vinCurve);
    describeCurve("temp", tempCurve);
}

void HAL_Board::powerPoll() {}

void HAL_Board::powerAdoptRaw(uint16_t vinRaw, uint16_t tempRaw)
{
    if (vinRaw != kAdcTimeout && vinRaw != 0)
    {
        lastVinRaw = vinRaw;
        const float vinMillivolts = rawToMillivolts(vinRaw, vinCurve);
        power.vinMillivolts = vinMillivolts;
        power.vinVolts = vinMillivolts * HAL_VBUS_DIVIDER_RATIO / 1000.0f;
    }

    if (tempRaw != kAdcTimeout && tempRaw != 0)
    {
        lastTempRaw = tempRaw;
        const float fixedMillivolts = rawToMillivolts(tempRaw, tempCurve);
        const bool inRange = fixedMillivolts > 0.0f && fixedMillivolts < kAdcSaturationMillivolts;

#if HAL_NTC_ON_LOW_SIDE
        power.ntcOhm = inRange ? HAL_NTC_FIXED_OHM * fixedMillivolts / (HAL_NTC_SUPPLY_MV - fixedMillivolts) : 0.0f;
#else
        power.ntcOhm = inRange ? HAL_NTC_FIXED_OHM * (HAL_NTC_SUPPLY_MV - fixedMillivolts) / fixedMillivolts : 0.0f;
#endif
        power.temperatureC = ntcToCelsius(power.ntcOhm);
    }

    power.valid = lastVinRaw != 0;
}

bool HAL_Board::powerCalibrateVin(float realVolts)
{
    if (realVolts <= 0.0f || lastVinRaw == 0)
    {
        return false;
    }

    const float targetMillivolts = realVolts * 1000.0f / HAL_VBUS_DIVIDER_RATIO;
    const float measuredBefore = rawToMillivolts(lastVinRaw, vinCurve) * HAL_VBUS_DIVIDER_RATIO / 1000.0f;

    vinCurve.clear();
    vinCurve.addPoint(0, 0.0f);
    if (!vinCurve.addPoint(lastVinRaw, targetMillivolts))
    {
        return false;
    }

    power.vinMillivolts = vinCurve.toMillivolts(lastVinRaw);
    power.vinVolts = power.vinMillivolts * HAL_VBUS_DIVIDER_RATIO / 1000.0f;

    Serial.printf("vin cal: raw=%u, was %.2fV, now %.2fV (target %.2fV), scale x%.4f\n",
                  lastVinRaw,
                  measuredBefore,
                  power.vinVolts,
                  realVolts,
                  measuredBefore > 0.0f ? realVolts / measuredBefore : 0.0f);
    return true;
}

bool HAL_Board::powerCalibrateTemp(float realCelsius)
{
    if (lastTempRaw == 0)
    {
        return false;
    }

    const float ntcOhm = HAL_NTC_NOMINAL_OHM * expf(HAL_NTC_BETA * ((1.0f / (realCelsius + 273.15f)) - (1.0f / (HAL_NTC_NOMINAL_C + 273.15f))));
#if HAL_NTC_ON_LOW_SIDE
    const float millivolts = HAL_NTC_SUPPLY_MV * ntcOhm / (HAL_NTC_FIXED_OHM + ntcOhm);
#else
    const float millivolts = HAL_NTC_SUPPLY_MV * HAL_NTC_FIXED_OHM / (ntcOhm + HAL_NTC_FIXED_OHM);
#endif

    if (!tempCurve.addPoint(lastTempRaw, millivolts))
    {
        return false;
    }

    Serial.printf("temp cal: raw=%u -> %.1fC (%.0fohm, %.1fmV), %u point(s)\n",
                  lastTempRaw,
                  realCelsius,
                  ntcOhm,
                  millivolts,
                  tempCurve.pointCount());
    return true;
}

void HAL_Board::powerResetCalibration()
{
    vinCurve.clear();
    tempCurve.clear();
    Serial.printf("cal: cleared, back to raw/4095*3300mV\n");
}

uint16_t HAL_Board::powerVinRaw() { return lastVinRaw; }

uint16_t HAL_Board::powerTempRaw() { return lastTempRaw; }
