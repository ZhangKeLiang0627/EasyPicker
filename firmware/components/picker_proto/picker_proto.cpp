#include "picker_proto.h"

#include "picker_gripper.h"
#include "picker_ble.h"
#include "picker_can.h"
#include "picker_power.h"
#include "picker_imu.h"
#include "picker_led.h"
#include "esp_app_desc.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace picker
{
    namespace proto
    {
        namespace
        {
            LineSink sink = nullptr;

            constexpr size_t kKeywordMax = 16;
            constexpr size_t kPayloadMax = 192;
            constexpr size_t kReplyMax = 220;
            constexpr int kArgMax = 3;

            void respond(const char* _text)
            {
                if (sink != nullptr)
                {
                    sink(_text);
                }
            }

            void respondRejected();

            size_t readKeyword(const char* _line, char* _keyword, size_t _size)
            {
                size_t written = 0;
                size_t i = 1;
                for (; _line[i] != '\0' && _line[i] != ' ' && _line[i] != ','; ++i)
                {
                    if (written + 1 >= _size)
                    {
                        break;
                    }
                    _keyword[written++] = static_cast<char>(toupper(static_cast<unsigned char>(_line[i])));
                }
                _keyword[written] = '\0';
                return i;
            }

            const char* skipSeparators(const char* _text)
            {
                while (*_text == ' ' || *_text == ',' || *_text == '\t')
                {
                    ++_text;
                }
                return _text;
            }

            int readFloats(const char* _text, float* _values, int _max)
            {
                int count = 0;
                const char* cursor = skipSeparators(_text);
                while (count < _max && *cursor != '\0')
                {
                    char* end = nullptr;
                    const double parsed = strtod(cursor, &end);
                    if (end == cursor)
                    {
                        break;
                    }
                    _values[count++] = static_cast<float>(parsed);
                    cursor = skipSeparators(end);
                }
                return count;
            }

            void respondFocFailure(gripper::FocResult _result)
            {
                char line[kReplyMax];
                switch (_result)
                {
                    case gripper::FocResult::busy:
                        respond("error busy");
                        break;
                    case gripper::FocResult::fault:
                        respond("error foc failed: fault, send !STOP then !START");
                        break;
                    case gripper::FocResult::noSupply:
                    {
                        const float bus = picker::power::busVolts();
                        snprintf(line,
                                 sizeof(line),
                                 "error foc failed: bus %.1f V < 10 V",
                                 static_cast<double>(std::isfinite(bus) ? bus : 0.0f));
                        respond(line);
                        break;
                    }
                    case gripper::FocResult::encoder:
                        respond("error foc failed: encoder");
                        break;
                    case gripper::FocResult::driverFault:
                        respond("error foc failed: driver fault");
                        break;
                    case gripper::FocResult::overtemperature:
                        respond("error foc failed: overtemperature");
                        break;
                    case gripper::FocResult::currentSense:
                        respond("error foc failed: current sense align");
                        break;
                    case gripper::FocResult::notTracking:
                        respond("error foc failed: zero sweep did not track");
                        break;
                    case gripper::FocResult::storeFailed:
                        respond("error foc failed: zero record save");
                        break;
                    case gripper::FocResult::aborted:
                        respond("error foc aborted");
                        break;
                    case gripper::FocResult::unsupported:
                    default:
                        respond("error foc failed");
                        break;
                }
            }

            void runCommissioning()
            {
                if (gripper::status().state == gripper::State::fault)
                {
                    respond("error fault, send !START to clear");
                    return;
                }
                if (gripper::isBusy())
                {
                    respond("error busy");
                    return;
                }
                if (link::abortRequested())
                {
                    respond("error aborted");
                    return;
                }
                if (!gripper::isFocReady())
                {
                    respond("foc: sweeping electrical zero, keep the ring clear");
                    const gripper::FocResult foc = gripper::runFocCalibration();
                    if (foc == gripper::FocResult::aborted)
                    {
                        respond("error foc aborted");
                        return;
                    }
                    if (foc != gripper::FocResult::ok)
                    {
                        respondFocFailure(foc);
                        return;
                    }
                }
                if (link::abortRequested())
                {
                    respond("error aborted");
                    return;
                }
                const gripper::MotionResult result = gripper::calibrate();
                if (result == gripper::MotionResult::accepted)
                {
                    respond("ok calibrating travel");
                    return;
                }
                respondRejected();
            }

            bool readPin(const char* _text, uint32_t& _pin)
            {
                const char* cursor = skipSeparators(_text);
                uint32_t value = 0;
                size_t digits = 0;
                while (*cursor >= '0' && *cursor <= '9')
                {
                    if (digits >= 6)
                    {
                        return false;
                    }
                    value = value * 10u + static_cast<uint32_t>(*cursor - '0');
                    ++digits;
                    ++cursor;
                }
                while (*cursor == ' ' || *cursor == '\t' || *cursor == ',')
                {
                    ++cursor;
                }
                if (digits != 6 || *cursor != '\0')
                {
                    return false;
                }
                _pin = value;
                return true;
            }

            bool hasArguments(const char* _args)
            {
                return *skipSeparators(_args) != '\0';
            }

            bool controlAllowedWhenLocked(const char* _keyword)
            {
                // Safety commands are never blocked by the lock; unknown keywords fall
                // through so the normal "unknown control" reply still shows up.
                if (strcmp(_keyword, "START") == 0 || strcmp(_keyword, "CAL") == 0 ||
                    strcmp(_keyword, "FOC") == 0)
                {
                    return false;
                }
                return true;
            }

            bool queryAllowedWhenLocked(const char* _keyword, const char* _args)
            {
                if (strcmp(_keyword, "STATUS") == 0 || strcmp(_keyword, "INFO") == 0 ||
                    strcmp(_keyword, "NODE") == 0 || strcmp(_keyword, "IMU") == 0 ||
                    strcmp(_keyword, "IMUREG") == 0 || strcmp(_keyword, "TEMP") == 0 ||
                    strcmp(_keyword, "TAP") == 0 || strcmp(_keyword, "GETPOS") == 0 ||
                    strcmp(_keyword, "POS") == 0 || strcmp(_keyword, "FORCE") == 0 ||
                    strcmp(_keyword, "CONFIG") == 0)
                {
                    return true;
                }
                if (strcmp(_keyword, "PARAM") == 0 || strcmp(_keyword, "CAN") == 0 ||
                    strcmp(_keyword, "LED") == 0 || strcmp(_keyword, "STREAM") == 0)
                {
                    // Bare queries are read-only; any argument changes state and needs unlock.
                    return !hasArguments(_args);
                }
                if (strcmp(_keyword, "GRIP") == 0 || strcmp(_keyword, "RELEASE") == 0 ||
                    strcmp(_keyword, "SAVE") == 0 || strcmp(_keyword, "RESET") == 0)
                {
                    return false;
                }
                return true;
            }

            void handleControl(const link::Command& _command)
            {
                const char* _keyword = _command.keyword;
                char parsedKeyword[kKeywordMax];
                const size_t consumed = readKeyword(_command.line, parsedKeyword, sizeof(parsedKeyword));
                const char* _args = _command.line + consumed;
                if (strcmp(_keyword, "UNLOCK") == 0)
                {
                    uint32_t pin = 0;
                    if (!readPin(_args, pin))
                    {
                        pin = 1000000u; // can never match a 6-digit PIN; counts as a failure
                    }
                    const link::UnlockResult result = link::unlock(_command.source, pin);
                    if (result == link::UnlockResult::ok)
                    {
                        respond("ok unlocked");
                    }
                    else if (result == link::UnlockResult::lockedOut)
                    {
                        respond("error locked out");
                    }
                    else
                    {
                        respond("error bad pin");
                    }
                    return;
                }
                if (strcmp(_keyword, "LOCK") == 0)
                {
                    link::lock(_command.source);
                    respond("ok locked");
                    return;
                }
                if (strcmp(_keyword, "START") == 0)
                {
                    if (gripper::start())
                    {
                        respond("Started ok");
                    }
                    else if (gripper::blockReason() == gripper::BlockReason::notCalibrated)
                    {
                        respond("error not calibrated, send !CAL");
                    }
                    else
                    {
                        char line[kReplyMax];
                        snprintf(line,
                                 sizeof(line),
                                 "error not ready %u",
                                 static_cast<unsigned>(gripper::blockReason()));
                        respond(line);
                    }
                    return;
                }
                if (strcmp(_keyword, "CAL") == 0)
                {
                    runCommissioning();
                    return;
                }
                if (strcmp(_keyword, "FOC") == 0)
                {
                    if (link::abortRequested())
                    {
                        respond("error foc aborted");
                        return;
                    }
                    const gripper::FocResult result = gripper::runFocCalibration();
                    if (result == gripper::FocResult::ok)
                    {
                        respond("ok electrical zero set");
                        return;
                    }
                    if (result == gripper::FocResult::aborted)
                    {
                        respond("error foc aborted");
                        return;
                    }
                    respondFocFailure(result);
                    return;
                }
                if (strcmp(_keyword, "STOP") == 0)
                {
                    gripper::stop();
                    respond("Stopped ok");
                    return;
                }
                if (strcmp(_keyword, "DISABLE") == 0)
                {
                    gripper::stop();
                    respond("Disabled ok");
                    return;
                }
                respond("error unknown control");
            }

            void handleStatus()
            {
                char payload[kPayloadMax];
                gripper::formatStatus(gripper::status(), payload, sizeof(payload));

                char line[kReplyMax];
                snprintf(line, sizeof(line), "ok %s", payload);
                respond(line);
            }

            void handleGetPos()
            {
                char line[96];
                snprintf(line, sizeof(line), "ok %.1f %.1f",
                         static_cast<double>(gripper::openingPercent()),
                         static_cast<double>(gripper::motorAngleDeg()));
                respond(line);
            }

            void handleConfig()
            {
                char payload[kPayloadMax];
                gripper::formatConfig(payload, sizeof(payload));

                char line[kReplyMax];
                snprintf(line, sizeof(line), "ok %s", payload);
                respond(line);
            }

            void handleParam(const char* _args)
            {
                char key[16] = {};
                size_t written = 0;
                const char* cursor = skipSeparators(_args);
                if (*cursor == '\0')
                {
                    handleConfig();
                    return;
                }
                for (; *cursor != '\0' && *cursor != ' ' && *cursor != ','; ++cursor)
                {
                    if (written + 1 >= sizeof(key))
                    {
                        break;
                    }
                    key[written++] = static_cast<char>(tolower(static_cast<unsigned char>(*cursor)));
                }
                key[written] = '\0';

                float values[1] = {};
                const int count = readFloats(cursor, values, 1);
                if (count < 1)
                {
                    respond("error param needs value");
                    return;
                }
                float applied = 0.0f;
                const bool isLedKey = strcmp(key, "led") == 0 || strcmp(key, "ledma") == 0 ||
                                      strcmp(key, "ledoff") == 0 || strcmp(key, "ledrev") == 0;
                const bool accepted = isLedKey ? led::applyParameter(key, values[0], &applied)
                                               : gripper::setParameter(key, values[0], &applied);
                if (!accepted)
                {
                    respond("error unknown param");
                    return;
                }

                char line[96];
                snprintf(line, sizeof(line), "ok %s=%.3f", key, static_cast<double>(applied));
                respond(line);
            }

            void respondRejected()
            {
                const gripper::State live = gripper::status().state;
                if (live == gripper::State::fault)
                {
                    respond("error fault, send !START to clear");
                    return;
                }
                if (live == gripper::State::disabled)
                {
                    respond("error disabled");
                    return;
                }
                respond("error busy");
            }

            void handleQuery(link::Source _source, const char* _keyword, const char* _args)
            {
                if (strcmp(_keyword, "STATUS") == 0)
                {
                    handleStatus();
                    return;
                }
                if (strcmp(_keyword, "INFO") == 0)
                {
                    char bleInfo[96] = {};
                    ble::formatInfo(bleInfo, sizeof(bleInfo));
                    const esp_app_desc_t* desc = esp_app_get_description();
                    char line[kReplyMax];
                    snprintf(line, sizeof(line), "ok proto=1 fw=%s %s imu=%u stream=%u lock=%u",
                             desc != nullptr ? desc->version : "unknown",
                             bleInfo,
                             imu::isPresent() ? 1u : 0u,
                             static_cast<unsigned>(ble::streamHz()),
                             link::isLocked(_source) ? 1u : 0u);
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "STREAM") == 0)
                {
                    float values[1] = {};
                    const int count = readFloats(_args, values, 1);
                    if (count >= 1)
                    {
                        const int requested = static_cast<int>(values[0]);
                        if (requested < 0 || requested > 255 ||
                            !ble::setStreamHz(static_cast<uint8_t>(requested)))
                        {
                            respond("error stream range");
                            return;
                        }
                    }
                    char line[32];
                    snprintf(line, sizeof(line), "ok stream=%u", static_cast<unsigned>(ble::streamHz()));
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "NODE") == 0)
                {
                    char line[64];
                    snprintf(line, sizeof(line), "ok node=%u",
                             static_cast<unsigned>(gripper::config().nodeId));
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "CAN") == 0)
                {
                    float values[1] = {};
                    const int count = readFloats(_args, values, 1);
                    if (count >= 1)
                    {
                        const int requested = static_cast<int>(values[0]);
                        if (requested < 1 || requested > 15)
                        {
                            respond("error node out of range");
                            return;
                        }
                        gripper::config().nodeId = static_cast<uint8_t>(requested);
                        const bool ok = can::restart(static_cast<uint8_t>(requested));
                        respond(ok ? "ok can restarted" : "error can restart failed");
                        return;
                    }

                    char payload[kPayloadMax];
                    can::formatInfo(payload, sizeof(payload));

                    char line[kReplyMax];
                    snprintf(line, sizeof(line), "ok %s", payload);
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "IMU") == 0)
                {
                    char payload[kPayloadMax];
                    imu::formatInfo(payload, sizeof(payload));

                    char line[kReplyMax];
                    snprintf(line, sizeof(line), "ok %s", payload);
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "IMUREG") == 0)
                {
                    char payload[kPayloadMax];
                    imu::formatRegisters(payload, sizeof(payload));

                    char line[kReplyMax];
                    snprintf(line, sizeof(line), "ok %s", payload);
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "TEMP") == 0)
                {
                    char payload[kPayloadMax];
                    power::formatInfo(payload, sizeof(payload));

                    char line[kReplyMax];
                    snprintf(line, sizeof(line), "ok %s", payload);
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "TAP") == 0)
                {
                    respond(imu::tapped() ? "ok tap" : "ok still");
                    return;
                }
                if (strcmp(_keyword, "LED") == 0)
                {
                    float rgb[4] = {};
                    const int count = readFloats(_args, rgb, 4);
                    if (count == 1 && rgb[0] <= 0.0f)
                    {
                        led::setAuto();
                        respond("ok led auto");
                        return;
                    }
                    if (count < 3)
                    {
                        char payload[kPayloadMax];
                        led::formatInfo(payload, sizeof(payload));

                        char line[kReplyMax];
                        snprintf(line, sizeof(line), "ok %s", payload);
                        respond(line);
                        return;
                    }

                    const int index = (count >= 4) ? static_cast<int>(rgb[3]) : -1;
                    led::setManual(static_cast<uint8_t>(rgb[0]),
                                   static_cast<uint8_t>(rgb[1]),
                                   static_cast<uint8_t>(rgb[2]),
                                   index);
                    char line[kReplyMax];
                    if (index < 0)
                    {
                        snprintf(line, sizeof(line), "ok led manual %u %u %u",
                                 static_cast<unsigned>(rgb[0]),
                                 static_cast<unsigned>(rgb[1]),
                                 static_cast<unsigned>(rgb[2]));
                    }
                    else
                    {
                        snprintf(line, sizeof(line), "ok led manual %u %u %u at %d",
                                 static_cast<unsigned>(rgb[0]),
                                 static_cast<unsigned>(rgb[1]),
                                 static_cast<unsigned>(rgb[2]),
                                 index);
                    }
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "GETPOS") == 0 || strcmp(_keyword, "POS") == 0)
                {
                    handleGetPos();
                    return;
                }
                if (strcmp(_keyword, "FORCE") == 0)
                {
                    float values[1] = {};
                    const int count = readFloats(_args, values, 1);
                    const float ampere = (count > 0) ? values[0] : gripper::config().defaultForceA;
                    char line[kReplyMax];
                    snprintf(line, sizeof(line), "ok cur=%.3f force=%.3f",
                             static_cast<double>(ampere),
                             static_cast<double>(gripper::forceNewton(ampere)));
                    respond(line);
                    return;
                }
                if (strcmp(_keyword, "CONFIG") == 0)
                {
                    handleConfig();
                    return;
                }
                if (strcmp(_keyword, "PARAM") == 0)
                {
                    handleParam(_args);
                    return;
                }
                if (strcmp(_keyword, "SAVE") == 0)
                {
                    respond(gripper::saveConfig() ? "Saved ok" : "error save failed");
                    return;
                }
                if (strcmp(_keyword, "RESET") == 0)
                {
                    gripper::resetConfig();
                    respond("Reset ok");
                    return;
                }
                if (strcmp(_keyword, "GRIP") == 0)
                {
                    float values[1] = {};
                    const int count = readFloats(_args, values, 1);
                    const float force = (count > 0) ? values[0] : gripper::config().defaultForceA;
                    const gripper::MotionResult result = gripper::grip(force);
                    if (result == gripper::MotionResult::accepted)
                    {
                        return;
                    }
                    if (result == gripper::MotionResult::notCalibrated)
                    {
                        respond("error not calibrated");
                        return;
                    }
                    respondRejected();
                    return;
                }
                if (strcmp(_keyword, "RELEASE") == 0)
                {
                    const gripper::MotionResult result = gripper::release();
                    if (result == gripper::MotionResult::accepted)
                    {
                        return;
                    }
                    if (result == gripper::MotionResult::notCalibrated)
                    {
                        respond("error not calibrated");
                        return;
                    }
                    respondRejected();
                    return;
                }
                respond("error unknown query");
            }

            void handleMotion(const char* _args)
            {
                float values[kArgMax] = {};

                const int count = readFloats(_args, values, kArgMax);
                if (count < 1)
                {
                    respond("error motion needs opening");
                    return;
                }

                const float force = (count > 1) ? values[1] : gripper::config().defaultForceA;
                const float speed = (count > 2) ? values[2] : gripper::config().travelSpeedPercent;

                const gripper::MotionResult result = gripper::moveTo(values[0], force, speed);
                if (result == gripper::MotionResult::accepted)
                {
                    return;
                }
                if (result == gripper::MotionResult::notCalibrated)
                {
                    respond("error not calibrated");
                    return;
                }
                respondRejected();
            }
        }

        void begin(LineSink _sink)
        {
            sink = _sink;
            gripper::setReplySink(_sink);
        }

        bool parse(link::Source _source, const char* _line, link::Command& _command)
        {
            if (_line == nullptr || _line[0] == '\0')
            {
                return false;
            }
            const size_t length = strlen(_line);
            if (length >= sizeof(_command.line))
            {
                return false;
            }

            link::Command parsed = {};
            parsed.source = _source;
            const char symbol = _line[0];
            if (symbol == '!' || symbol == '#' || symbol == '>')
            {
                parsed.symbol = symbol;
                parsed.kind = (symbol == '!') ? link::Kind::control
                                             : ((symbol == '#') ? link::Kind::query : link::Kind::motion);
                if (symbol != '>')
                {
                    readKeyword(_line, parsed.keyword, sizeof(parsed.keyword));
                }
            }
            else
            {
                parsed.kind = link::Kind::debug;
            }
            memcpy(parsed.line, _line, length + 1);
            _command = parsed;
            return true;
        }

        void execute(const link::Command& _command)
        {
            const bool locked = link::isLocked(_command.source);
            switch (_command.kind)
            {
                case link::Kind::control:
                    if (locked && !controlAllowedWhenLocked(_command.keyword))
                    {
                        respond("error locked");
                        break;
                    }
                    handleControl(_command);
                    break;
                case link::Kind::query:
                {
                    char keyword[kKeywordMax];
                    const size_t consumed = readKeyword(_command.line, keyword, sizeof(keyword));
                    const char* args = _command.line + consumed;
                    if (locked && !queryAllowedWhenLocked(keyword, args))
                    {
                        respond("error locked");
                        break;
                    }
                    handleQuery(_command.source, keyword, args);
                    break;
                }
                case link::Kind::motion:
                    if (locked)
                    {
                        respond("error locked");
                        break;
                    }
                    handleMotion(_command.line + 1);
                    break;
                default:
                    break;
            }
        }
    }
}
