#include <Arduino.h>
#include <math.h>
#include "../hal_board.h"
#include "../hal_config.h"
#include "../../adc_cal.h"

namespace
{
    constexpr uint8_t kAdcSamples = 16;
    constexpr float kAdcSaturationMillivolts = 3200.0f;

    ADC_CAL::Curve vinCurve;
    ADC_CAL::Curve tempCurve;

    uint16_t averageRaw(uint8_t pin)
    {
        uint32_t sum = 0;
        for (uint8_t index = 0; index < kAdcSamples; index++)
        {
            sum += analogRead(pin);
            delay(2);
        }
        return static_cast<uint16_t>(sum / kAdcSamples);
    }

    float readMillivolts(uint8_t pin, const ADC_CAL::Curve& curve)
    {
        const uint16_t raw = averageRaw(pin);
        if (curve.isCalibrated())
        {
            return curve.toMillivolts(raw);
        }

        uint32_t sum = 0;
        for (uint8_t index = 0; index < kAdcSamples; index++)
        {
            sum += analogReadMilliVolts(pin);
            delay(2);
        }
        return sum / static_cast<float>(kAdcSamples);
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

    void describeCurve(const char* name, const ADC_CAL::Curve& curve)
    {
        if (!curve.isCalibrated())
        {
            printf("%s cal: not calibrated, using esp_adc_cal (efuse two-point)\n", name);
            return;
        }

        printf("%s cal: %u points", name, curve.pointCount());
        for (uint8_t index = 0; index < curve.pointCount(); index++)
        {
            printf(" [%u->%.1fmV]", curve.point(index).raw, curve.point(index).millivolts);
        }
        printf("\n");
    }
} // namespace

void HAL_Board::powerInit()
{
    analogReadResolution(12);
    analogSetPinAttenuation(HAL_PIN_VBUS_ADC, ADC_11db);
    analogSetPinAttenuation(HAL_PIN_TEMP_ADC, ADC_11db);

    powerUpdate();

    if (power.vinVolts >= HAL_VIN_CAL_MIN_VOLTS)
    {
        powerCalibrateVin(HAL_VIN_CAL_REFERENCE);
        powerUpdate();
    }
    else
    {
        printf("vin cal: skipped, only %.2fV present (need >= %.1fV)\n",
               power.vinVolts,
               HAL_VIN_CAL_MIN_VOLTS);
    }

    describeCurve("vin", vinCurve);
    describeCurve("temp", tempCurve);
}

void HAL_Board::powerUpdate()
{
    const float vinMillivolts = readMillivolts(HAL_PIN_VBUS_ADC, vinCurve);
    power.vinMillivolts = vinMillivolts;
    power.vinVolts = vinMillivolts * HAL_VBUS_DIVIDER_RATIO / 1000.0f;

    const float fixedMillivolts = readMillivolts(HAL_PIN_TEMP_ADC, tempCurve);
    const bool inRange = fixedMillivolts > 0.0f && fixedMillivolts < kAdcSaturationMillivolts;

    power.ntcOhm = inRange ? HAL_NTC_FIXED_OHM * (HAL_NTC_SUPPLY_MV - fixedMillivolts) / fixedMillivolts : 0.0f;
    power.temperatureC = ntcToCelsius(power.ntcOhm);
    power.valid = true;
}

uint16_t HAL_Board::powerVinRaw() { return averageRaw(HAL_PIN_VBUS_ADC); }

uint16_t HAL_Board::powerTempRaw() { return averageRaw(HAL_PIN_TEMP_ADC); }

bool HAL_Board::powerCalibrateVin(float realVolts)
{
    if (realVolts <= 0.0f)
    {
        return false;
    }

    const uint16_t raw = averageRaw(HAL_PIN_VBUS_ADC);
    const float targetMillivolts = realVolts * 1000.0f / HAL_VBUS_DIVIDER_RATIO;

    const float measuredBefore = readMillivolts(HAL_PIN_VBUS_ADC, vinCurve) * HAL_VBUS_DIVIDER_RATIO / 1000.0f;

    vinCurve.clear();
    vinCurve.addPoint(0, 0.0f);
    if (!vinCurve.addPoint(raw, targetMillivolts))
    {
        return false;
    }

    const float measuredAfter = readMillivolts(HAL_PIN_VBUS_ADC, vinCurve) * HAL_VBUS_DIVIDER_RATIO / 1000.0f;
    const float scale = realVolts / measuredBefore;

    printf("vin cal: raw=%u, was %.2fV, now %.2fV (target %.2fV), scale x%.4f\n",
           raw,
           measuredBefore,
           measuredAfter,
           realVolts,
           scale);
    return true;
}

bool HAL_Board::powerCalibrateTemp(float realCelsius)
{
    const float ntcOhm = HAL_NTC_NOMINAL_OHM * expf(HAL_NTC_BETA * ((1.0f / (realCelsius + 273.15f)) - (1.0f / (HAL_NTC_NOMINAL_C + 273.15f))));
    const float millivolts = HAL_NTC_SUPPLY_MV * HAL_NTC_FIXED_OHM / (ntcOhm + HAL_NTC_FIXED_OHM);

    const uint16_t raw = averageRaw(HAL_PIN_TEMP_ADC);
    if (!tempCurve.addPoint(raw, millivolts))
    {
        return false;
    }

    printf("temp cal: raw=%u -> %.1fC (%.0fohm, %.1fmV), %u point(s)\n",
           raw,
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
    printf("cal: cleared, back to esp_adc_cal\n");
}
