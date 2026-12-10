#pragma once

#include <cstddef>
#include <cstdint>

namespace picker
{
    namespace gripper
    {
        enum class State : uint8_t
        {
            disabled = 0,
            idle = 1,
            closing = 2,
            contact = 3,
            holding = 4,
            opening = 5,
            fault = 6,
        };

        enum class ObjectStatus : uint8_t
        {
            moving = 0,
            contactOpen = 1,
            contactClose = 2,
            atTarget = 3,
        };

        enum class FaultCode : uint8_t
        {
            none = 0x00,
            overtemperature = 0x08,
            commandTimeout = 0x09,
            undervoltage = 0x0A,
            internal = 0x0C,
            encoder = 0x0D,
            overcurrent = 0x0E,
        };

        struct BoardHooks
        {
            void (*enableMotor)();
            void (*disableMotor)();
            void (*holdPosition)();
            float (*motorAngleDeg)();
            float (*motorCurrentA)();
            float (*boardTemperatureC)();
        };

        struct Status
        {
            State state;
            ObjectStatus object;
            bool calibrated;
            float openingPercent;
            float currentA;
            float temperatureC;
            FaultCode fault;
        };

        void begin(const BoardHooks& _hooks);
        void start();
        void stop();
        Status status();
        size_t formatStatus(const Status& _status, char* _buffer, size_t _size);
    }
}
