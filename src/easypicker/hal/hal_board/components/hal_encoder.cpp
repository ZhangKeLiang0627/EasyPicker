#include <Arduino.h>
#include <SPI.h>
#include <SimpleFOC.h>
#include <encoders/mt6816/MT6816.h>
#include "../hal_board.h"
#include "../hal_config.h"

namespace
{
    constexpr uint8_t kWindowSize = 32;
    constexpr float kTwoPi = 6.28318530718f;

    class RobustMT6816 : public Sensor, public MT6816
    {
    public:
        RobustMT6816(int cs, SPISettings settings) : MT6816(settings, cs), csPin(cs), spiSettings(settings) {}

        void begin(SPIClass* spi)
        {
            MT6816::init(spi);
            SPI.beginTransaction(spiSettings);
            Sensor::init();
        }

        float getSensorAngle() override
        {
            if ((readPhase++ & 1u) == 0u)
            {
                cachedRaw = readAngleRaw();
            }
            const uint16_t raw = cachedRaw;
            const uint32_t nowUs = micros();

            if (raw == 0)
            {
                zeroRun++;
                if (zeroRun > HAL_ENC_ZERO_TOLERANCE)
                {
                    hasValidAngle = false;
                    return 0.0f;
                }
                return hasValidAngle ? lastAngle : 0.0f;
            }

            zeroRun = 0;

            const float candidate = static_cast<float>(raw) / HAL_ENC_RAW_MAX * kTwoPi;

            if (hasValidAngle)
            {
                const uint32_t elapsedUs = nowUs - lastTickUs;
                float delta = candidate - lastAngle;
                if (delta > kTwoPi * 0.5f)
                {
                    delta -= kTwoPi;
                }
                else if (delta < -kTwoPi * 0.5f)
                {
                    delta += kTwoPi;
                }

                const float elapsedSec = static_cast<float>(elapsedUs) * 1e-6f;
                const float maxDelta = HAL_ENC_MAX_REV_PER_SEC * kTwoPi * elapsedSec + HAL_ENC_JUMP_SLACK_RAD;

                if (fabsf(delta) > maxDelta)
                {
                    jumpRejects++;
                    return lastAngle;
                }
            }

            lastAngle = candidate;
            lastTickUs = nowUs;
            hasValidAngle = true;
            return lastAngle;
        }

        float lastValidAngle() const { return lastAngle; }
        bool hasAngle() const { return hasValidAngle; }
        bool noMagnet() const { return noMagFlag; }
        uint32_t rejects() const { return jumpRejects; }

        float getVelocity() override
        {
            const uint32_t nowUs = micros();

            if (!hasValidAngle)
            {
                return velocityEstimate;
            }

            if (velTickUs == 0)
            {
                velTickUs = nowUs;
                velAnglePrev = lastAngle;
                return velocityEstimate;
            }

            const uint32_t elapsedUs = nowUs - velTickUs;
            if (elapsedUs < 300u)
            {
                return velocityEstimate;
            }
            velTickUs = nowUs;

            const float dt = static_cast<float>(elapsedUs) * 1e-6f;

            float step = lastAngle - velAnglePrev;
            if (step > kTwoPi * 0.5f)
            {
                step -= kTwoPi;
            }
            else if (step < -kTwoPi * 0.5f)
            {
                step += kTwoPi;
            }
            velAnglePrev = lastAngle;
            measuredAngle += step;

            const float kp = 2.0f * HAL_ENC_PLL_DAMPING * pllBandwidth * dt;
            const float ki = pllBandwidth * pllBandwidth * dt;

            angleEstimate += velocityEstimate * dt;
            const float error = measuredAngle - angleEstimate;

            angleEstimate += kp * error;
            velocityEstimate += ki * error;

            velocityOut = velocityEstimate;
            return velocityEstimate;
        }

        float lastVelocity() const { return velocityOut; }

        void setPllBandwidth(float omega) { pllBandwidth = omega; }

        float pllBandwidthUsed() const { return pllBandwidth; }

        void resetVelocity()
        {
            velocityEstimate = 0.0f;
            angleEstimate = measuredAngle;
        }

    private:
        uint16_t readAngleRaw()
        {
            digitalWrite(csPin, LOW);
            const uint16_t high = SPI.transfer16(MT6816_READ_REG_03);
            digitalWrite(csPin, HIGH);
            digitalWrite(csPin, LOW);
            const uint16_t low = SPI.transfer16(MT6816_READ_REG_04);
            digitalWrite(csPin, HIGH);

            const uint16_t angleData = static_cast<uint16_t>((high << 8) | low);
            noMagFlag = (angleData & MT6816_NO_MAGNET_WARNING_BIT) == MT6816_NO_MAGNET_WARNING_BIT;

            if (!parityOk(angleData))
            {
                return 0;
            }
            return static_cast<uint16_t>(angleData >> 2);
        }

        static bool parityOk(uint16_t data)
        {
            data ^= data >> 8;
            data ^= data >> 4;
            data ^= data >> 2;
            data ^= data >> 1;
            return (~data) & 1;
        }

        int csPin;
        SPISettings spiSettings;
        bool noMagFlag = false;
        uint8_t readPhase = 0;
        uint16_t cachedRaw = 0;

        float lastAngle = 0.0f;
        uint32_t lastTickUs = 0;
        bool hasValidAngle = false;
        uint8_t zeroRun = 0;
        uint32_t jumpRejects = 0;

        float velocityEstimate = 0.0f;
        float velocityOut = 0.0f;
        float angleEstimate = 0.0f;
        float measuredAngle = 0.0f;
        float velAnglePrev = 0.0f;
        uint32_t velTickUs = 0;
        float pllBandwidth = HAL_ENC_PLL_BANDWIDTH;
    };

    SPISettings encoderSpiSettings(HAL_ENC_SPI_HZ, MSBFIRST, SPI_MODE3);
    RobustMT6816 encoderSensor(HAL_PIN_ENC_CS, encoderSpiSettings);

    uint16_t window[kWindowSize] = {0};
    uint8_t windowIndex = 0;
    uint8_t windowFilled = 0;
    bool encoderReady = false;

    float prevRawAngle = 0.0f;
    uint32_t prevTickUs = 0;
    bool hasPrev = false;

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

    encoderSensor.begin(&SPI);
    encoderSensor.min_elapsed_time = HAL_ENC_MIN_ELAPSED_TIME;
    encoderReady = true;
    encoder.installed = true;

    Serial.printf("enc: spi %luHz mode3 sck=%d miso=%d mosi=%d cs=%d velwindow=%.1fms\n",
           (unsigned long)HAL_ENC_SPI_HZ,
           HAL_PIN_ENC_SCK,
           HAL_PIN_ENC_MISO,
           HAL_PIN_ENC_MOSI,
           HAL_PIN_ENC_CS,
           HAL_ENC_MIN_ELAPSED_TIME * 1000.0f);
    return true;
}

void HAL_Board::encoderUpdate()
{
    if (!encoderReady)
    {
        return;
    }

    const uint16_t raw = static_cast<uint16_t>(encoderSensor.lastValidAngle() / kTwoPi * HAL_ENC_RAW_MAX);
    encoder.rawAngle = raw >= HAL_ENC_RAW_MAX ? 0 : raw;
    encoder.angleDeg = encoderSensor.lastValidAngle() * 360.0f / kTwoPi;
    encoder.magnetDetected = !encoderSensor.noMagnet();
    encoder.readCount++;

    (void)encoderSensor.getVelocity();
    encoder.velocityRevPerSec = encoderSensor.lastVelocity() / kTwoPi;

    const uint32_t nowUs = micros();
    if (hasPrev)
    {
        const uint32_t elapsedUs = nowUs - prevTickUs;
        if (elapsedUs >= 50000u)
        {
            int32_t delta = static_cast<int32_t>(encoder.rawAngle) - static_cast<int32_t>(prevRawAngle);
            if (delta > HAL_ENC_RAW_MAX / 2)
            {
                delta -= HAL_ENC_RAW_MAX;
            }
            else if (delta < -HAL_ENC_RAW_MAX / 2)
            {
                delta += HAL_ENC_RAW_MAX;
            }

            encoder.measuredRevPerSec =
                static_cast<float>(delta) / HAL_ENC_RAW_MAX * 1000000.0f / static_cast<float>(elapsedUs);
            prevRawAngle = encoder.rawAngle;
            prevTickUs = nowUs;
        }
    }
    else
    {
        prevRawAngle = encoder.rawAngle;
        prevTickUs = nowUs;
        hasPrev = true;
    }

    if (raw == 0)
    {
        encoder.zeroReadCount++;
    }

    window[windowIndex] = encoder.rawAngle;
    windowIndex = static_cast<uint8_t>((windowIndex + 1) % kWindowSize);
    if (windowFilled < kWindowSize)
    {
        windowFilled++;
    }
    if ((encoder.readCount & 0x0Fu) == 0u)
    {
        encoder.rawSpread = windowSpread();
    }

    encoder.communicationOk = encoderSensor.hasAngle();
}

Sensor* HAL_Board::encoderSensorPtr()
{
    return encoderReady ? &encoderSensor : nullptr;
}

void HAL_Board::encoderSetPllBandwidth(float omega)
{
    encoderSensor.setPllBandwidth(omega);
    encoder.pllBandwidth = encoderSensor.pllBandwidthUsed();
}

float HAL_Board::encoderPllBandwidth()
{
    return encoderSensor.pllBandwidthUsed();
}
