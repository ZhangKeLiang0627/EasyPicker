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
            idle = 2,
            moving = 3,
            holding = 4,
            fault = 5,
        };

        bool begin(int _gpio, uint16_t _count);
        bool isReady();
        bool isManual();
        void setBrightness(uint8_t _percent);
        void setMode(Mode _mode);
        void setProgress(float _openingPercent);
        void setManual(uint8_t _red, uint8_t _green, uint8_t _blue);
        void update();

        size_t formatInfo(char* _buffer, size_t _size);
    }
}
