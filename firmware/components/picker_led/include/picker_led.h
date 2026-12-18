#pragma once

#include <cstddef>
#include <cstdint>

namespace picker
{
    namespace led
    {
        enum class Mode : uint8_t
        {
            off = 0,
            boot = 1,
            align = 2,
            check = 3,
            idle = 4,
            moving = 5,
            holding = 6,
            fault = 7,
            blocked = 8,
            standby = 9,
            setup = 10,
        };

        enum class Reason : uint8_t
        {
            none = 0,
            noSupply = 1,
            driverFault = 2,
            overtemperature = 3,
            encoder = 4,
            notCalibrated = 5,
        };

        bool begin(int _gpio, uint16_t _count);
        bool isReady();
        bool isManual();
        void setMode(Mode _mode);
        void setMode(Mode _mode, Reason _reason);
        void setProgress(float _openingPercent);
        void setManual(uint8_t _red, uint8_t _green, uint8_t _blue, int _index = -1);
        void setAuto();
        bool applyParameter(const char* _key, float _value, float* _applied);

        size_t formatInfo(char* _buffer, size_t _size);

        // Copies the latest rendered ring frame into _rgb (3 bytes per LED, RGB in
        // physical strip order after offset/reverse mapping). Returns the LED count
        // copied, or 0 when the ring is not ready / insufficient capacity.
        uint16_t readFrame(uint8_t* _rgb, uint16_t _maxLeds);
    }
}
