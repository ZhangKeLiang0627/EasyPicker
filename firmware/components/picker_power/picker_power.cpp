#include "picker_power.h"

#include <cmath>
#include <cstdio>

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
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

    constexpr int64_t kNtcPeriodUs = 1000000;
    constexpr float kNtcFilterAlpha = 0.3f;
    constexpr int64_t kStaleUs = 5000000;

    constexpr float kBusDividerRatio = 11.0f;
    constexpr int64_t kBusPeriodUs = 200000;
    constexpr float kBusFilterAlpha = 0.7f;
    constexpr int64_t kBusStaleUs = 1000000;
    constexpr int kBusPrimeReads = 4;
    constexpr int64_t kBusPrimeGapUs = 2000;

    adc_oneshot_unit_handle_t sharedUnit = nullptr;
    adc_cali_handle_t caliHandle = nullptr;
    bool channelReady = false;
    bool warnedMissing = false;

    adc_channel_t ntcChannel = ADC_CHANNEL_9;
    adc_unit_t ntcUnit = kSharedUnitId;
    int64_t lastNtcUs = 0;
    int64_t lastNtcValidUs = 0;
    float filteredCelsius = NAN;
    int lastNtcRaw = -1;
    float lastNtcMillivolts = NAN;

    bool busPinUsable = false;
    adc_channel_t busChannel = ADC_CHANNEL_7;
    int64_t lastBusUs = 0;
    int64_t lastBusValidUs = 0;
    float filteredBusVolts = NAN;
    int lastBusRaw = -1;
}

extern "C" esp_err_t __wrap_adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t* _config,
                                                 adc_oneshot_unit_handle_t* _unit)
{
    const esp_err_t err = __real_adc_oneshot_new_unit(_config, _unit);
    if (err == ESP_OK && _config != nullptr && _unit != nullptr && *_unit != nullptr &&
        _config->unit_id == kSharedUnitId)
    {
        sharedUnit = *_unit;
        ESP_LOGI(kTag, "adopted ADC%d handle for the NTC and bus channels", _config->unit_id + 1);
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

    bool configureChannel(adc_channel_t _channel)
    {
        adc_oneshot_chan_cfg_t config = {};
        config.atten = kAttenuation;
        config.bitwidth = ADC_BITWIDTH_DEFAULT;
        return adc_oneshot_config_channel(sharedUnit, _channel, &config) == ESP_OK;
    }

    void buildChannels()
    {
        if (!configureChannel(ntcChannel))
        {
            ESP_LOGW(kTag, "failed to configure the NTC channel");
            return;
        }
        if (busPinUsable && !configureChannel(busChannel))
        {
            ESP_LOGW(kTag, "failed to configure the bus channel, bus stays unavailable");
            busPinUsable = false;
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

    void sampleBus(int64_t _nowUs)
    {
        if (!busPinUsable || (lastBusUs != 0 && (_nowUs - lastBusUs) < kBusPeriodUs))
        {
            return;
        }

        int raw = 0;
        if (!std::isfinite(filteredBusVolts))
        {
            // The first conversion after adc_oneshot_config_channel() reads back as 0 V
            // while the sampler settles. The filter snaps to its first value, so a
            // single bad read pins the bus at 0 V and the alpha=0.7 climb back past the
            // 17 V threshold needs roughly 800 ms - far longer than the 200 ms the
            // readiness gate needs to latch undervoltage and drop the bridge on a
            // perfectly good 24 V rail. Prime with a short burst instead.
            int32_t sum = 0;
            int accepted = 0;
            for (int i = 0; i < kBusPrimeReads; ++i)
            {
                int sample = 0;
                if (adc_oneshot_read(sharedUnit, busChannel, &sample) == ESP_OK)
                {
                    sum += sample;
                    ++accepted;
                }
                esp_rom_delay_us(kBusPrimeGapUs);
            }
            if (accepted == 0)
            {
                return;
            }
            raw = static_cast<int>(sum / accepted);
        }
        else if (adc_oneshot_read(sharedUnit, busChannel, &raw) != ESP_OK)
        {
            return;
        }
        lastBusUs = _nowUs;

        const float millivolts = rawToMillivolts(raw);
        const float volts = millivolts * kBusDividerRatio / 1000.0f;
        lastBusRaw = raw;
        filteredBusVolts = std::isfinite(filteredBusVolts)
                               ? filteredBusVolts + kBusFilterAlpha * (volts - filteredBusVolts)
                               : volts;
        lastBusValidUs = _nowUs;
    }

    bool readCelsius(float* _celsius)
    {
        int raw = 0;
        if (adc_oneshot_read(sharedUnit, ntcChannel, &raw) != ESP_OK)
        {
            return false;
        }

        const float millivolts = rawToMillivolts(raw);
        lastNtcRaw = raw;
        lastNtcMillivolts = millivolts;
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
        bool begin(int _ntcPin, int _busPin)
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

            adc_unit_t busUnit = kSharedUnitId;
            adc_channel_t busCh = ADC_CHANNEL_7;
            if (adc_oneshot_io_to_channel(_busPin, &busUnit, &busCh) == ESP_OK && busUnit == kSharedUnitId)
            {
                busChannel = busCh;
                busPinUsable = true;
            }
            else
            {
                ESP_LOGW(kTag, "GPIO%d is not an ADC%d pin, bus voltage stays unavailable", _busPin,
                         kSharedUnitId + 1);
                busPinUsable = false;
            }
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
                buildChannels();
            }
            if (!channelReady)
            {
                return;
            }

            const int64_t nowUs = esp_timer_get_time();
            sampleBus(nowUs);

            if (lastNtcUs != 0 && (nowUs - lastNtcUs) < kNtcPeriodUs)
            {
                return;
            }

            float celsius = NAN;
            if (!readCelsius(&celsius) || !std::isfinite(celsius))
            {
                return;
            }
            lastNtcUs = nowUs;

            filteredCelsius = std::isfinite(filteredCelsius)
                                  ? filteredCelsius + kNtcFilterAlpha * (celsius - filteredCelsius)
                                  : celsius;
            lastNtcValidUs = nowUs;
        }

        bool available()
        {
            if (!std::isfinite(filteredCelsius))
            {
                return false;
            }
            return (esp_timer_get_time() - lastNtcValidUs) < kStaleUs;
        }

        float temperatureC()
        {
            return filteredCelsius;
        }

        float ntcMillivolts()
        {
            return lastNtcMillivolts;
        }

        float ntcOhm()
        {
            const float millivolts = lastNtcMillivolts;
            if (!std::isfinite(millivolts) || millivolts <= 0.0f)
            {
                return NAN;
            }
            return kNtcFixedOhm * (kNtcSupplyMillivolts - millivolts) / millivolts;
        }

        bool busValid()
        {
            if (!std::isfinite(filteredBusVolts))
            {
                return false;
            }
            return (esp_timer_get_time() - lastBusValidUs) < kBusStaleUs;
        }

        float busVolts()
        {
            return busValid() ? filteredBusVolts : NAN;
        }

        float busMillivolts()
        {
            if (lastBusRaw < 0)
            {
                return NAN;
            }
            return rawToMillivolts(lastBusRaw);
        }

        size_t formatInfo(char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }

            const float bus = busVolts();
            const bool hasBus = std::isfinite(bus);

            if (!available())
            {
                const int written = snprintf(_buffer, _size, "temp=nan raw=%d mv=%.0f vin=%.1f %s",
                                             lastNtcRaw,
                                             static_cast<double>(lastNtcMillivolts),
                                             static_cast<double>(hasBus ? bus : 0.0f),
                                             sharedUnit == nullptr ? "no-adc-handle" : "no-signal");
                return (written > 0) ? static_cast<size_t>(written) : 0;
            }

            const int written = snprintf(_buffer,
                                         _size,
                                         "temp=%.1f mv=%.0f ohm=%.0f vin=%.1f vinraw=%d ntcraw=%d",
                                         static_cast<double>(filteredCelsius),
                                         static_cast<double>(lastNtcMillivolts),
                                         static_cast<double>(ntcOhm()),
                                         static_cast<double>(hasBus ? bus : 0.0f),
                                         lastBusRaw,
                                         lastNtcRaw);
            return (written > 0) ? static_cast<size_t>(written) : 0;
        }
    }
}
