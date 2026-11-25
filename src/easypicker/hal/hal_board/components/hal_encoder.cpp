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

    bool encoderReady = false;
    uint32_t silentReadCount = 0;
} // namespace

bool HAL_Board::encoderInit()
{
    pinMode(HAL_PIN_ENC_CS, OUTPUT);
    digitalWrite(HAL_PIN_ENC_CS, HIGH);

    SPI.begin(HAL_PIN_ENC_SCK, HAL_PIN_ENC_MISO, HAL_PIN_ENC_MOSI, HAL_PIN_ENC_CS);

    encoderSensor.init(&SPI);
    encoderReady = true;
    encoder.installed = true;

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
        silentReadCount++;
    }
    else
    {
        silentReadCount = 0;
    }

    encoder.communicationOk = encoder.magnetDetected || (raw != 0) || silentReadCount < 32;
}
