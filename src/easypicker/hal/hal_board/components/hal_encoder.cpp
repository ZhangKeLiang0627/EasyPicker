#include <Arduino.h>
#include <SPI.h>
#include <SimpleFOC.h>
#include <encoders/mt6816/MagneticSensorMT6816.h>
#include "../hal_board.h"
#include "../hal_config.h"

namespace
{
    SPISettings encoderSpiSettings(HAL_ENC_SPI_HZ, MSBFIRST, SPI_MODE3);
    MagneticSensorMT6816 encoderSensor(HAL_PIN_ENC_CS, encoderSpiSettings);

    constexpr uint8_t kWindowSize = 32;
    constexpr uint32_t kVelocityWindowMs = 50;
    constexpr int32_t kRawWrap = HAL_ENC_RAW_MAX;

    uint16_t window[kWindowSize] = {0};
    uint8_t windowIndex = 0;
    uint8_t windowFilled = 0;
    bool encoderReady = false;

    uint16_t velocityRefRaw = 0;
    uint32_t velocityRefTick = 0;

    uint16_t windowSpread()
    {
        if (windowFilled < 2)
        {
            return 0;
        }

        uint16_t low = window[0];
        uint16_t high = window[0];
        for (uint8_t index = 1; index < windowFilled; index++)
        {
            if (window[index] < low)
            {
                low = window[index];
            }
            if (window[index] > high)
            {
                high = window[index];
            }
        }
        return high - low;
    }
} // namespace

bool HAL_Board::encoderInit()
{
    pinMode(HAL_PIN_ENC_CS, OUTPUT);
    digitalWrite(HAL_PIN_ENC_CS, HIGH);

    SPI.begin(HAL_PIN_ENC_SCK, HAL_PIN_ENC_MISO, HAL_PIN_ENC_MOSI, HAL_PIN_ENC_CS);

    encoderSensor.init(&SPI);
    encoderReady = true;
    encoder.installed = true;

    velocityRefRaw = encoderSensor.readRawAngle();
    velocityRefTick = millis();

    printf("enc: spi %luHz mode3 sck=%d miso=%d mosi=%d cs=%d\n",
           (unsigned long)HAL_ENC_SPI_HZ,
           HAL_PIN_ENC_SCK,
           HAL_PIN_ENC_MISO,
           HAL_PIN_ENC_MOSI,
           HAL_PIN_ENC_CS);
    return true;
}

void HAL_Board::encoderUpdate()
{
    if (!encoderReady)
    {
        return;
    }

    const uint16_t raw = encoderSensor.readRawAngle();
    encoder.rawAngle = raw;
    encoder.angleDeg = static_cast<float>(raw) * 360.0f / static_cast<float>(HAL_ENC_RAW_MAX);
    encoder.magnetDetected = !encoderSensor.isNoMagneticReading();
    encoder.readCount++;

    if (raw == 0)
    {
        encoder.zeroReadCount++;
    }

    window[windowIndex] = raw;
    windowIndex = static_cast<uint8_t>((windowIndex + 1) % kWindowSize);
    if (windowFilled < kWindowSize)
    {
        windowFilled++;
    }
    encoder.rawSpread = windowSpread();

    encoder.communicationOk = encoder.magnetDetected || (raw != 0);

    const uint32_t now = millis();
    const uint32_t elapsed = now - velocityRefTick;
    if (elapsed >= kVelocityWindowMs)
    {
        int32_t delta = static_cast<int32_t>(raw) - static_cast<int32_t>(velocityRefRaw);
        if (delta > kRawWrap / 2)
        {
            delta -= kRawWrap;
        }
        else if (delta < -kRawWrap / 2)
        {
            delta += kRawWrap;
        }

        const float revolutions = static_cast<float>(delta) / static_cast<float>(kRawWrap);
        encoder.velocityRevPerSec = revolutions * 1000.0f / static_cast<float>(elapsed);

        velocityRefRaw = raw;
        velocityRefTick = now;
    }
}
