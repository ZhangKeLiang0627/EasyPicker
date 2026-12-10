#pragma once

#include <cstddef>
#include <cstdint>

namespace picker
{
    namespace imu
    {
        struct Sample
        {
            float accelG[3];
            float gyroDps[3];
            float temperatureC;
            float rollDeg;
            float pitchDeg;
            float yawDeg;
            bool valid;
        };

        bool begin(int _sda, int _scl);
        bool isPresent();
        uint8_t chipId();
        void poll();
        Sample sample();
        bool tapped();
        size_t formatInfo(char* _buffer, size_t _size);
        size_t formatRegisters(char* _buffer, size_t _size);
    }
}
