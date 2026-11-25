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

    struct Accumulator
    {
        uint32_t sum = 0;
        uint8_t count = 0;
        uint16_t average = 0;
        bool filled = false;

        void add(uint16_t raw)
        {
            sum += raw;
            count++;
            if (count < kAdcSamples)
            {
                return;
            }

            average = static_cast<uint16_t>(sum / count);
            sum = 0;
            count = 0;
            filled = true;
        }

        bool take()
        {
            if (!filled)
            {
                return false;
            }

            filled = false;
            return true;
        }
    };

    Accumulator vinSamples;
    Accumulator tempSamples;

    uint16_t averageRawBlocking(uint8_t pin)
    {
        uint32_t sum = 0;
        for (uint8_t index = 0; index < kAdcSamples; index++)
        {
            sum += analogRead(pin);
        }
        return static_cast<uint16_t>(sum / kAdcSamples);
    }

    float toMillivolts(uint8_t pin, uint16_t raw, const ADC_CAL::Curve& curve)
    {
        if (curve.isCalibrated())
        {
            return curve.toMillivolts(raw);
        }
        return analogReadMilliVolts(pin);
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

    const float vinMillivolts = analogReadMilliVolts(HAL_PIN_VBUS_ADC);
    power.vinMillivolts = vinMillivolts;
    power.vinVolts = vinMillivolts * HAL_VBUS_DIVIDER_RATIO / 1000.0f;

    if (power.vinVolts >= HAL_VIN_CAL_MIN_VOLTS)
    {
        powerCalibrateVin(HAL_VIN_CAL_REFERENCE);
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

void HAL_Board::powerPoll()
{
    vinSamples.add(analogRead(HAL_PIN_VBUS_ADC));
    tempSamples.add(analogRead(HAL_PIN_TEMP_ADC));

    const bool vinReady = vinSamples.take();
    const bool tempReady = tempSamples.take();
    if (!vinReady || !tempReady)
    {
        return;
    }

    const float vinMillivolts = toMillivolts(HAL_PIN_VBUS_ADC, vinSamples.average, vinCurve);
    power.vinMillivolts = vinMillivolts;
    power.vinVolts = vinMillivolts * HAL_VBUS_DIVIDER_RATIO / 1000.0f;

    const float fixedMillivolts = toMillivolts(HAL_PIN_TEMP_ADC, tempSamples.average, tempCurve);
    const bool inRange = fixedMillivolts > 0.0f && fixedMillivolts < kAdcSaturationMillivolts;

    power.ntcOhm = inRange ? HAL_NTC_FIXED_OHM * (HAL_NTC_SUPPLY_MV - fixedMillivolts) / fixedMillivolts : 0.0f;
    power.temperatureC = ntcToCelsius(power.ntcOhm);
    power.valid = true;
}

uint16_t HAL_Board::powerVinRaw() { return averageRawBlocking(HAL_PIN_VBUS_ADC); }

uint16_t HAL_Board::powerTempRaw() { return averageRawBlocking(HAL_PIN_TEMP_ADC); }

bool HAL_Board::powerCalibrateVin(float realVolts)
{
    if (realVolts <= 0.0f)
    {
        return false;
    }

    const uint16_t raw = averageRawBlocking(HAL_PIN_VBUS_ADC);
    const float targetMillivolts = realVolts * 1000.0f / HAL_VBUS_DIVIDER_RATIO;
    const float measuredBefore = analogReadMilliVolts(HAL_PIN_VBUS_ADC) * HAL_VBUS_DIVIDER_RATIO / 1000.0f;

    vinCurve.clear();
    vinCurve.addPoint(0, 0.0f);
    if (!vinCurve.addPoint(raw, targetMillivolts))
    {
        return false;
    }

    const float measuredAfter = vinCurve.toMillivolts(raw) * HAL_VBUS_DIVIDER_RATIO / 1000.0f;
    printf("vin cal: raw=%u, was %.2fV, now %.2fV (target %.2fV), scale x%.4f\n",
           raw,
           measuredBefore,
           measuredAfter,
           realVolts,
           realVolts / measuredBefore);
    return true;
}

bool HAL_Board::powerCalibrateTemp(float realCelsius)
{
    const float ntcOhm = HAL_NTC_NOMINAL_OHM * expf(HAL_NTC_BETA * ((1.0f / (realCelsius + 273.15f)) - (1.0f / (HAL_NTC_NOMINAL_C + 273.15f))));
    const float millivolts = HAL_NTC_SUPPLY_MV * HAL_NTC_FIXED_OHM / (ntcOhm + HAL_NTC_FIXED_OHM);

    const uint16_t raw = averageRawBlocking(HAL_PIN_TEMP_ADC);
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
