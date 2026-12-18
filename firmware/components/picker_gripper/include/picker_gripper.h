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

        enum class MotionResult : uint8_t
        {
            accepted,
            arrived,
            contact,
            timeout,
            notCalibrated,
            rejected,
        };

        enum class FocResult : uint8_t
        {
            ok = 0,
            busy,
            fault,
            noSupply,
            encoder,
            driverFault,
            overtemperature,
            currentSense,
            notTracking,
            storeFailed,
            unsupported,
            aborted,
        };

        typedef void (*ReplySink)(const char* _line);

        struct BoardHooks
        {
            void (*enableMotor)();
            void (*disableMotor)();
            void (*holdPosition)();
            void (*moveToAngleRad)(float _shaftTargetRad);
            void (*applyLimits)(float _currentLimitA, float _velocityLimitRadS);
            float (*motorAngleRad)();
            float (*motorVelocityRadS)();
            float (*motorCurrentA)();
            float (*boardTemperatureC)();
            float (*busVolts)();
            bool (*driverFault)();
            FocResult (*runFocCalibration)();
        };

        struct Config
        {
            float openAngleDeg;
            float closedAngleDeg;
            float referenceDeg;
            float stallCurrentA;
            float maxCurrentA;
            float holdRatio;
            float defaultForceA;
            float travelSpeedPercent;
            float backlashDeg;
            float torqueNmPerA;
            float pinionRadiusMm;
            int8_t openPolarity;
            uint8_t nodeId;
        };

        enum class BlockReason : uint8_t
        {
            none = 0,
            noSupply = 1,
            driverFault = 2,
            overtemperature = 3,
            encoder = 4,
            notCalibrated = 5,
        };

        struct Status
        {
            State state;
            ObjectStatus object;
            bool calibrated;
            bool ready;
            BlockReason block;
            float openingPercent;
            float currentA;
            float temperatureC;
            FaultCode fault;
        };

        void begin(const BoardHooks& _hooks);
        void setReplySink(ReplySink _sink);
        void update();
        void suspend();
        void resume();
        bool isSuspended();
        bool start();
        void stop();
        void setAlignmentReady(bool _ready);
        BlockReason blockReason();
        void reportFault(FaultCode _code);

        bool isCalibrated();
        bool isFocReady();
        bool isBusy();
        Status status();
        size_t formatStatus(const Status& _status, char* _buffer, size_t _size);
        size_t formatConfig(char* _buffer, size_t _size);

        Config& config();
        bool loadConfig();
        bool saveConfig(bool _persistRuntime = true);
        void resetConfig();
        bool setParameter(const char* _key, float _value, float* _applied = nullptr);
        bool setMaxCurrentPersistent(float _ampere);
        float persistedMaxCurrent();
        float forceNewton(float _ampere);

        float openingPercent();
        float openingAtAngle(float _deg);
        float motorAngleDeg();
        float motorVelocityRadS();

        MotionResult calibrate();
        FocResult runFocCalibration();
        MotionResult moveTo(float _openingPercent, float _forceA, float _speedPercent);
        MotionResult grip(float _forceA);
        MotionResult release();
    }
}
