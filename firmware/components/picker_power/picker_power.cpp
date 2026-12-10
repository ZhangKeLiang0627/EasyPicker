#include "picker_power.h"

#include <cmath>
#include <cstdio>

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"

extern "C" esp_err_t __real_adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t* _config,
                                                 adc_oneshot_unit_handle_t* _unit);

namespace
{
    constexpr const char* kTag = "picker_power";

    constexpr adc_unit_t kSharedUnitId = ADC_UNIT_1;
    constexpr adc_atten_t kAttenuation = ADC_ATTEN_DB_12;
    constexpr float kAdcReferenceMv = 3300.0f;
    constexpr float kAdcFullScale = 4095.0f;
    constexpr float kSaturationMillivolts = 3200.0f;

    constexpr float kNtcSupplyMillivolts = 3300.0f;
    constexpr float kNtcFixedOhm = 3300.0f;
    constexpr float kNtcNominalOhm = 10000.0f;
    constexpr float kNtcNominalCelsius = 25.0f;
    constexpr float kNtcBeta = 3380.0f;

    constexpr int64_t kSamplePeriodUs = 1000000;
    constexpr int64_t kStaleUs = 5000000;
    constexpr float kFilterAlpha = 0.3f;

    adc_oneshot_unit_handle_t sharedUnit = nullptr;
    adc_cali_handle_t caliHandle = nullptr;
    adc_channel_t ntcChannel = ADC_CHANNEL_9;
    adc_unit_t ntcUnit = kSharedUnitId;
    bool channelReady = false;
    bool warnedMissing = false;
    int64_t lastSampleUs = 0;
    int64_t lastValidUs = 0;
    float filteredCelsius = NAN;
    int lastRaw = -1;
    float lastMillivolts = NAN;
}

extern "C" esp_err_t __wrap_adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t* _config,
                                                 adc_oneshot_unit_handle_t* _unit)
{
    const esp_err_t err = __real_adc_oneshot_new_unit(_config, _unit);
    if (err == ESP_OK && _config != nullptr && _unit != nullptr && *_unit != nullptr &&
        _config->unit_id == kSharedUnitId)
    {
        sharedUnit = *_unit;
        ESP_LOGI(kTag, "adopted ADC%d handle for the NTC channel", _config->unit_id + 1);
    }
    return err;
}

namespace
{
    float rawToMillivolts(int _raw)
    {
        int millivolts = 0;
        if (caliHandle != nullptr && adc_cali_raw_to_voltage(caliHandle, _raw, &millivolts) == ESP_OK)
        {
            return static_cast<float>(millivolts);
        }
        return static_cast<float>(_raw) * kAdcReferenceMv / kAdcFullScale;
    }

    float ntcToCelsius(float _ohm)
    {
        if (!(_ohm > 0.0f))
        {
            return NAN;
        }
        const float nominalKelvin = kNtcNominalCelsius + 273.15f;
        const float inverseKelvin = (1.0f / nominalKelvin) + (logf(_ohm / kNtcNominalOhm) / kNtcBeta);
        return (1.0f / inverseKelvin) - 273.15f;
    }

    void buildChannel()
    {
        adc_oneshot_chan_cfg_t config = {};
        config.atten = kAttenuation;
        config.bitwidth = ADC_BITWIDTH_DEFAULT;
        if (adc_oneshot_config_channel(sharedUnit, ntcChannel, &config) != ESP_OK)
        {
            ESP_LOGW(kTag, "failed to configure the NTC channel");
            return;
        }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_curve_fitting_config_t caliConfig = {};
        caliConfig.unit_id = ntcUnit;
        caliConfig.chan = ntcChannel;
        caliConfig.atten = kAttenuation;
        caliConfig.bitwidth = ADC_BITWIDTH_DEFAULT;
        if (adc_cali_create_scheme_curve_fitting(&caliConfig, &caliHandle) != ESP_OK)
        {
            caliHandle = nullptr;
        }
#endif
        channelReady = true;
    }

    bool readCelsius(float* _celsius, float* _millivolts)
    {
        if (!channelReady || sharedUnit == nullptr)
        {
            return false;
        }

        int raw = 0;
        if (adc_oneshot_read(sharedUnit, ntcChannel, &raw) != ESP_OK)
        {
            return false;
        }

        const float millivolts = rawToMillivolts(raw);
        lastRaw = raw;
        lastMillivolts = millivolts;
        if (_millivolts != nullptr)
        {
            *_millivolts = millivolts;
        }
        if (millivolts <= 0.0f || millivolts >= kSaturationMillivolts)
        {
            return false;
        }

        const float ohm = kNtcFixedOhm * (kNtcSupplyMillivolts - millivolts) / millivolts;
        if (_celsius != nullptr)
        {
            *_celsius = ntcToCelsius(ohm);
        }
        return true;
    }
}

namespace picker
{
    namespace power
    {
        bool begin(int _ntcPin)
        {
            adc_unit_t unit = kSharedUnitId;
            adc_channel_t channel = ADC_CHANNEL_9;
            if (adc_oneshot_io_to_channel(_ntcPin, &unit, &channel) != ESP_OK || unit != kSharedUnitId)
            {
                ESP_LOGW(kTag, "GPIO%d is not an ADC%d pin", _ntcPin, kSharedUnitId + 1);
                return false;
            }

            ntcUnit = unit;
            ntcChannel = channel;
            return true;
        }

        void poll()
        {
            if (sharedUnit == nullptr)
            {
                if (!warnedMissing)
                {
                    warnedMissing = true;
                    ESP_LOGW(kTag, "no ADC handle adopted yet, temperature stays unavailable");
                }
                return;
            }

            if (!channelReady)
            {
                buildChannel();
            }

            const int64_t nowUs = esp_timer_get_time();
            if (lastSampleUs != 0 && (nowUs - lastSampleUs) < kSamplePeriodUs)
            {
                return;
            }
            lastSampleUs = nowUs;

            float celsius = NAN;
            float millivolts = NAN;
            if (!readCelsius(&celsius, &millivolts) || !std::isfinite(celsius))
            {
                return;
            }

            filteredCelsius = std::isfinite(filteredCelsius)
                                  ? filteredCelsius + kFilterAlpha * (celsius - filteredCelsius)
                                  : celsius;
            lastValidUs = nowUs;
        }

        bool available()
        {
            if (!std::isfinite(filteredCelsius))
            {
                return false;
            }
            return (esp_timer_get_time() - lastValidUs) < kStaleUs;
        }

        float temperatureC()
        {
            return filteredCelsius;
        }

        float voltageMillivolts()
        {
            float celsius = NAN;
            float millivolts = NAN;
            if (!readCelsius(&celsius, &millivolts))
            {
                return NAN;
            }
            return millivolts;
        }

        float ntcOhm()
        {
            const float millivolts = voltageMillivolts();
            if (!std::isfinite(millivolts) || millivolts <= 0.0f)
            {
                return NAN;
            }
            return kNtcFixedOhm * (kNtcSupplyMillivolts - millivolts) / millivolts;
        }

        size_t formatInfo(char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }

            if (!available())
            {
                const int written = snprintf(_buffer, _size, "temp=nan raw=%d mv=%.0f %s",
                                             lastRaw,
                                             static_cast<double>(lastMillivolts),
                                             sharedUnit == nullptr ? "no-adc-handle" : "no-signal");
                return (written > 0) ? static_cast<size_t>(written) : 0;
            }

            const float millivolts = voltageMillivolts();
            const float ohm = ntcOhm();
            const int written = snprintf(_buffer, _size, "temp=%.1f mv=%.0f ohm=%.0f",
                                         static_cast<double>(filteredCelsius),
                                         static_cast<double>(millivolts),
                                         static_cast<double>(ohm));
            return (written > 0) ? static_cast<size_t>(written) : 0;
        }
    }
}
