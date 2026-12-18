#include "picker_gripper.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace picker
{
    namespace gripper
    {
        namespace
        {
            constexpr const char* kTag = "picker";
            constexpr const char* kNamespace = "picker";
            constexpr const char* kBlobKey = "config";
            constexpr uint32_t kBlobMagic = 0x5049434D;
            constexpr uint32_t kBlobMagicPrev = 0x5049434C;
            constexpr uint32_t kBlobMagicLegacy = 0x5049434B;

            constexpr float kRadToDeg = 57.2957795131f;
            constexpr float kDegToRad = 0.01745329252f;

            constexpr float kArriveToleranceDeg = 0.25f;
            constexpr float kArriveToleranceRatio = 0.01f;
            constexpr float kRestVelocityRadS = 0.7f;
            constexpr uint32_t kArriveHoldMs = 80;

            constexpr float kContactVelocityRadS = 1.0f;

            constexpr float kMechanicalEndRatio = 0.02f;
            constexpr float kSoftLimitRatio = 0.015f;
            constexpr float kTimeoutAcceptRatio = 0.10f;
            constexpr float kStallDeg = 0.2f;
            constexpr float kEndAcceptRatio = 0.10f;
            constexpr uint32_t kStallSampleMs = 200;
            constexpr uint32_t kStallStartDelayMs = 400;
            constexpr uint8_t kStallWindows = 4;
            constexpr float kEndSnapPercent = 8.0f;

            constexpr float kHoldSpeedRatio = 0.35f;
            constexpr float kSlipDeg = 1.2f;
            constexpr float kSlipRatio = 0.012f;
            constexpr uint32_t kSlipHoldMs = 200;
            constexpr uint8_t kMaxRegrips = 3;
            constexpr uint32_t kRegripResetMs = 4000;

            constexpr float kIdleHoldCurrentA = 0.08f;
            constexpr float kIdleHoldVelocityRadS = 1.5f;
            constexpr float kMaxCurrentCeilingA = 1.00f;
            constexpr float kDefaultMaxCurrentA = 1.00f;
            constexpr float kMinCurrentA = 0.05f;
            constexpr float kIdleEndHoldCurrentA = 0.45f;
            constexpr float kIdleBreakfreeCurrentA = 1.00f;
            constexpr float kIdleRecoverVelocityRadS = 8.0f;
            constexpr float kIdleGuardDeg = 1.5f;
            constexpr float kIdleSettleDeg = 0.8f;
            constexpr uint32_t kIdleSampleMs = 120;
            constexpr uint32_t kIdleRetryIntervalMs = 400;
            constexpr uint8_t kIdleMaxFails = 6;
            constexpr uint32_t kIdleParkDelayMs = 400;
            constexpr float kIdleWakeErrorDeg = 1.2f;
            constexpr uint32_t kIdleWakeMs = 50;
            constexpr float kIdleEndSlackDeg = 1.0f;
            constexpr float kIdleEndSlackRatio = 0.05f;
            constexpr float kIdleMotionDeg = 0.3f;
            constexpr uint8_t kIdleStallWindows = 3;

            constexpr float kDerateStartC = 55.0f;
            constexpr float kDerateFullC = 80.0f;
            constexpr float kDerateFloorRatio = 0.35f;
            constexpr float kOvertemperatureC = 85.0f;

            constexpr float kBusUndervoltageVolts = 17.0f;
            constexpr float kBusRecoverVolts = 19.5f;
            constexpr float kFocCalibrationMinBusVolts = 10.0f;
            constexpr uint32_t kReadinessPeriodMs = 100;
            constexpr uint8_t kBlockConfirmTicks = 2;

            constexpr float kMaxTravelVelocityRadS = 9.0f;
            constexpr uint32_t kMoveTimeoutMarginMs = 1500;

            constexpr float kTravelCurrentA = 0.90f;
            constexpr float kApproachRatio = 0.12f;

            constexpr float kHomeVelocityRadS = 0.8f;
            constexpr float kHomeCurrentA = 0.45f;
            constexpr float kHomeContactCurrentA = 0.30f;
            constexpr float kHomeContactVelocityRadS = 0.25f;
            constexpr uint32_t kHomeContactMs = 100;
            constexpr uint32_t kHomeStartDelayMs = 300;
            constexpr float kHomeFaultCurrentA = 0.60f;
            constexpr uint32_t kHomeFaultMs = 200;
            constexpr uint32_t kHomeStageTimeoutMs = 10000;
            constexpr float kHomeSweepDeg = 420.0f;
            constexpr uint32_t kHomeLogPeriodMs = 200;

            constexpr float kMinTravelDeg = 20.0f;
            constexpr float kMaxTravelDeg = 350.0f;
            constexpr uint8_t kEncoderFaultSamples = 5;
            constexpr float kReferenceSlackDeg = 20.0f;
            constexpr float kFullTurnDeg = 360.0f;

            struct Persisted
            {
                uint32_t magic;
                Config config;
            };

            BoardHooks board = {};
            ReplySink reply = nullptr;
            Config cfg = {};
            float persistedMaxCurrentA = kDefaultMaxCurrentA;
            bool suspended = false;

            State state = State::disabled;
            ObjectStatus object = ObjectStatus::atTarget;
            FaultCode fault = FaultCode::none;
            bool calibrated = false;

            enum class Job : uint8_t
            {
                none,
                move,
                grip,
                release,
                hold,
            };

            enum class HomePhase : uint8_t
            {
                idle,
                seekingClosed,
                seekingOpen,
                settled,
            };

            enum class IdleGuard : uint8_t
            {
                quiet,
                pulling,
                waiting,
            };

            Job job = Job::none;
            HomePhase homePhase = HomePhase::idle;
            float jobTargetDeg = 0.0f;
            float jobForceA = 0.0f;
            float jobVelocityRadS = 0.0f;
            bool jobIncreasingOpening = false;
            float appliedCurrentA = 0.0f;
            float jobTravelDeg = 0.0f;
            uint32_t jobDeadlineMs = 0;
            uint32_t jobStartMs = 0;
            uint32_t settleSinceMs = 0;
            uint32_t stallSampleMs = 0;
            float stallSampleDeg = 0.0f;
            uint8_t stallWindows = 0;
            float homeClosedDeg = 0.0f;
            float homeOpenDeg = 0.0f;
            float homeClosingDir = 1.0f;
            uint32_t homeStageStartMs = 0;
            uint32_t homeStageDeadlineMs = 0;
            uint32_t homePressSinceMs = 0;
            uint32_t homeFaultSinceMs = 0;
            uint32_t homeLogMs = 0;
            bool homePressing = false;
            bool homeFaultActive = false;
            uint8_t invalidAngleSamples = 0;

            bool holding = false;
            bool alignmentReady = false;
            bool undervoltageLatched = false;
            bool blockInterruptedRun = false;
            uint32_t lastReadinessMs = 0;
            uint8_t blockConfirmTicks = 0;
            BlockReason block = BlockReason::none;
            float holdAngleDeg = 0.0f;
            float holdCurrentA = 0.0f;
            float holdForceA = 0.0f;
            uint32_t holdDriftSinceMs = 0;
            uint32_t regripStableSinceMs = 0;
            uint8_t regripCount = 0;

            IdleGuard idleGuard = IdleGuard::quiet;
            float idleTargetDeg = NAN;
            float idleDriftRefDeg = NAN;
            uint32_t idleGuardMs = 0;
            uint32_t idleSampleMs = 0;
            float idleSampleDeg = 0.0f;
            uint8_t idleStallWindows = 0;
            uint8_t idleFailCount = 0;
            bool idleParked = false;
            bool idleParkPending = false;
            bool idleParkBlocked = false;
            uint32_t idleParkSinceMs = 0;
            uint32_t idleWakeSinceMs = 0;

            uint32_t nowMs()
            {
                return static_cast<uint32_t>(esp_timer_get_time() / 1000);
            }

            void respond(const char* _line)
            {
                if (reply != nullptr)
                {
                    reply(_line);
                }
            }

            float hookValue(float (*_hook)(), float _fallback)
            {
                return (_hook != nullptr) ? _hook() : _fallback;
            }

            float rawMotorDeg()
            {
                const float radians = hookValue(board.motorAngleRad, NAN);
                return std::isfinite(radians) ? radians * kRadToDeg : NAN;
            }

            float wrapDeg(float _value, float _low)
            {
                float wrapped = fmodf(_value - _low, kFullTurnDeg);
                if (wrapped < 0.0f)
                {
                    wrapped += kFullTurnDeg;
                }
                return wrapped + _low;
            }

            float travelWindowLowDeg()
            {
                const float span = cfg.closedAngleDeg - cfg.openAngleDeg;
                return fminf(0.0f, span) - kReferenceSlackDeg;
            }

            float motorDeg()
            {
                const float raw = rawMotorDeg();
                if (!std::isfinite(raw) || !std::isfinite(cfg.referenceDeg))
                {
                    return raw;
                }
                return wrapDeg(raw - cfg.referenceDeg, travelWindowLowDeg());
            }

            float toRawDeg(float _travelDeg)
            {
                const float rawNow = rawMotorDeg();
                if (!std::isfinite(rawNow) || !std::isfinite(cfg.referenceDeg))
                {
                    return _travelDeg;
                }
                const float travelNow = wrapDeg(rawNow - cfg.referenceDeg, travelWindowLowDeg());
                return rawNow + (_travelDeg - travelNow);
            }

            float readVelocityRadS()
            {
                return hookValue(board.motorVelocityRadS, NAN);
            }

            float motorCurrentA()
            {
                return hookValue(board.motorCurrentA, 0.0f);
            }

            float boardTemperatureC()
            {
                return hookValue(board.boardTemperatureC, NAN);
            }

            float thermalScale()
            {
                const float celsius = boardTemperatureC();
                if (!std::isfinite(celsius) || celsius <= kDerateStartC)
                {
                    return 1.0f;
                }
                if (celsius >= kDerateFullC)
                {
                    return kDerateFloorRatio;
                }
                const float span = kDerateFullC - kDerateStartC;
                const float ratio = (celsius - kDerateStartC) / span;
                return 1.0f - ratio * (1.0f - kDerateFloorRatio);
            }

            float clampf(float _value, float _low, float _high)
            {
                if (_value < _low)
                {
                    return _low;
                }
                if (_value > _high)
                {
                    return _high;
                }
                return _value;
            }

            float travelSpanDeg()
            {
                return cfg.closedAngleDeg - cfg.openAngleDeg;
            }

            float arriveToleranceDeg()
            {
                return fmaxf(kArriveToleranceDeg, fabsf(travelSpanDeg()) * kArriveToleranceRatio);
            }

            float softOpenAngleDeg()
            {
                const float span = travelSpanDeg();
                return cfg.openAngleDeg + span * kSoftLimitRatio;
            }

            float angleFromOpening(float _percent)
            {
                const float softOpen = softOpenAngleDeg();
                return cfg.closedAngleDeg + (softOpen - cfg.closedAngleDeg) * _percent / 100.0f;
            }

            float openingFromAngle(float _deg)
            {
                const float softOpen = softOpenAngleDeg();
                const float span = softOpen - cfg.closedAngleDeg;
                if (!std::isfinite(_deg) || fabsf(span) < 1.0f)
                {
                    return NAN;
                }
                const float raw = (_deg - cfg.closedAngleDeg) / span * 100.0f;
                if (raw <= kEndSnapPercent)
                {
                    return 0.0f;
                }
                if (raw >= 100.0f - kEndSnapPercent)
                {
                    return 100.0f;
                }
                return raw;
            }

            void applyDefaults()
            {
                cfg.openAngleDeg = 0.0f;
                cfg.closedAngleDeg = 0.0f;
                cfg.referenceDeg = NAN;
                cfg.stallCurrentA = 0.20f;
                cfg.maxCurrentA = kDefaultMaxCurrentA;
                cfg.holdRatio = 1.00f;
                cfg.defaultForceA = 0.50f;
                cfg.travelSpeedPercent = 35.0f;
                cfg.backlashDeg = 0.0f;
                cfg.torqueNmPerA = 0.0764f;
                cfg.pinionRadiusMm = 4.0f;
                cfg.openPolarity = -1;
                cfg.nodeId = 7;
            }

            void refreshCalibrated()
            {
                const float span = fabsf(travelSpanDeg());
                calibrated = std::isfinite(cfg.openAngleDeg) && std::isfinite(cfg.closedAngleDeg) &&
                             std::isfinite(cfg.referenceDeg) &&
                             span >= kMinTravelDeg && span <= kMaxTravelDeg;
            }

            void stopJob()
            {
                job = Job::none;
                homePhase = HomePhase::idle;
                settleSinceMs = 0;
            }

            void clearHolding()
            {
                holding = false;
                holdDriftSinceMs = 0;
                regripCount = 0;
            }

            void invalidateCalibration()
            {
                cfg.openAngleDeg = 0.0f;
                cfg.closedAngleDeg = 0.0f;
                cfg.referenceDeg = NAN;
                clearHolding();
                calibrated = false;
            }

            void applyIdleLimits(float _currentA, float _velocityRadS)
            {
                if (board.applyLimits != nullptr)
                {
                    board.applyLimits(_currentA, _velocityRadS);
                }
            }

            void retargetIdle()
            {
                if (board.moveToAngleRad != nullptr && std::isfinite(idleTargetDeg))
                {
                    board.moveToAngleRad(toRawDeg(idleTargetDeg) * kDegToRad);
                }
            }

            void holdCurrentAngle()
            {
                if (board.holdPosition != nullptr)
                {
                    board.holdPosition();
                }
                const float angle = motorDeg();
                idleTargetDeg = std::isfinite(angle) ? angle : NAN;
                idleDriftRefDeg = idleTargetDeg;
                idleGuard = IdleGuard::quiet;
                idleStallWindows = 0;
                idleFailCount = 0;
            }

            bool atTravelEnd(float _targetDeg)
            {
                if (!std::isfinite(_targetDeg))
                {
                    return false;
                }
                const float span = fabsf(cfg.closedAngleDeg - cfg.openAngleDeg);
                const float slack = fmaxf(kIdleEndSlackDeg, span * kIdleEndSlackRatio);
                return fabsf(_targetDeg - cfg.openAngleDeg) <= slack ||
                       fabsf(_targetDeg - cfg.closedAngleDeg) <= slack;
            }

            bool targetAtTravelEnd()
            {
                return atTravelEnd(idleTargetDeg);
            }

            void parkIdle(uint32_t _nowMs)
            {
                idleParkPending = false;
                idleParked = true;
                idleWakeSinceMs = 0;
                idleGuard = IdleGuard::quiet;
                idleStallWindows = 0;
                if (board.disableMotor != nullptr)
                {
                    board.disableMotor();
                }
            }

            void wakeIdle(uint32_t _nowMs)
            {
                if (!idleParked && !idleParkPending)
                {
                    return;
                }
                idleParked = false;
                idleParkPending = false;
                idleParkBlocked = true;
                idleWakeSinceMs = 0;
                if (board.enableMotor != nullptr)
                {
                    board.enableMotor();
                }
                const float angle = motorDeg();
                idleGuard = IdleGuard::pulling;
                idleStallWindows = 0;
                idleFailCount = 0;
                idleSampleMs = _nowMs;
                idleSampleDeg = angle;
                applyIdleLimits(fminf(kIdleBreakfreeCurrentA, cfg.maxCurrentA), kIdleRecoverVelocityRadS);
                retargetIdle();
            }

            void applyIdleHold()
            {
                applyIdleLimits(kIdleHoldCurrentA, kIdleHoldVelocityRadS);
                const float angle = motorDeg();
                idleTargetDeg = std::isfinite(angle) ? angle : NAN;
                idleDriftRefDeg = idleTargetDeg;
                retargetIdle();
                idleGuard = IdleGuard::quiet;
                idleGuardMs = 0;
                idleSampleMs = 0;
                idleSampleDeg = angle;
                idleStallWindows = 0;
                idleFailCount = 0;
                idleParked = false;
                idleWakeSinceMs = 0;
                idleParkPending = !idleParkBlocked && targetAtTravelEnd();
                idleParkSinceMs = nowMs() + kIdleParkDelayMs;
            }

            void holdAtTarget(float _targetDeg)
            {
                const float target = std::isfinite(_targetDeg) ? _targetDeg : motorDeg();
                const bool atEnd = atTravelEnd(target);
                applyIdleLimits(atEnd ? kIdleEndHoldCurrentA : kIdleHoldCurrentA,
                                atEnd ? kIdleRecoverVelocityRadS : kIdleHoldVelocityRadS);
                idleTargetDeg = target;
                // Contact stops a couple of degrees short of the calibrated end and
                // the loop can never close that gap, so the drift guard has to compare
                // against where the mechanism actually seats. Otherwise every idle
                // cycle reads the shortfall as slip, pulls at break-free current and
                // the hold turns into a 1A/0.08A limit cycle.
                idleDriftRefDeg = atEnd ? (std::isfinite(motorDeg()) ? motorDeg() : target) : target;
                retargetIdle();
                idleGuard = IdleGuard::quiet;
                idleGuardMs = 0;
                idleSampleMs = 0;
                idleSampleDeg = motorDeg();
                idleStallWindows = 0;
                idleFailCount = 0;
                idleParked = false;
                idleWakeSinceMs = 0;
                idleParkPending = false;
                idleParkBlocked = atEnd;
                idleParkSinceMs = 0;
            }

            void beginMove(float _targetDeg,
                           float _forceA,
                           float _speedPercent,
                           Job _job,
                           bool _increasingOpening)
            {
                const float scale = thermalScale();
                const float ceiling = fmaxf(cfg.stallCurrentA, cfg.maxCurrentA * scale);
                const float minForce = fminf(cfg.stallCurrentA, ceiling);
                const float force = clampf(_forceA * scale, minForce, ceiling);
                const float speed = clampf(_speedPercent, 5.0f, 100.0f);
                const float velocityRadS = kMaxTravelVelocityRadS * speed / 100.0f;

                idleParkBlocked = false;

                if (board.applyLimits != nullptr)
                {
                    board.applyLimits(force, velocityRadS);
                }
                if (board.moveToAngleRad != nullptr)
                {
                    board.moveToAngleRad(toRawDeg(_targetDeg) * kDegToRad);
                }

                job = _job;
                jobTargetDeg = _targetDeg;
                jobForceA = force;
                jobVelocityRadS = velocityRadS;
                appliedCurrentA = force;
                jobTravelDeg = fabsf(travelSpanDeg());
                jobIncreasingOpening = _increasingOpening;
                settleSinceMs = 0;
                state = _increasingOpening ? State::opening : State::closing;
                object = ObjectStatus::moving;

                const uint32_t startMs = nowMs();
                const float distanceDeg = fabsf(_targetDeg - motorDeg());
                const float degPerSecond = fmaxf(velocityRadS * kRadToDeg, 20.0f);
                jobDeadlineMs = startMs + static_cast<uint32_t>(distanceDeg / degPerSecond * 1000.0f) + kMoveTimeoutMarginMs;
                jobStartMs = startMs;
                stallSampleMs = startMs;
                stallSampleDeg = motorDeg();
                stallWindows = 0;
            }

            void printPosition(MotionResult _result, float _targetDeg)
            {
                char line[72];
                const char* prefix = (_result == MotionResult::timeout) ? "error timeout" : "ok";
                const char* word = (_result == MotionResult::contact) ? "contact" : "pos";
                snprintf(line, sizeof(line), "%s %s %.1f %.3f %.2f", prefix, word,
                         static_cast<double>(openingFromAngle(motorDeg())),
                         static_cast<double>(motorCurrentA()),
                         static_cast<double>(_targetDeg - motorDeg()));
                respond(line);
            }

            void startHolding(float _contactAngleDeg, float _gripForceA)
            {
                const float floorForce = fminf(cfg.stallCurrentA, cfg.maxCurrentA);
                holding = true;
                holdAngleDeg = _contactAngleDeg;
                holdForceA = clampf(_gripForceA, floorForce, cfg.maxCurrentA);
                holdCurrentA = clampf(holdForceA * cfg.holdRatio, floorForce, cfg.maxCurrentA);
                holdDriftSinceMs = 0;
                regripStableSinceMs = 0;

                if (board.applyLimits != nullptr)
                {
                    board.applyLimits(holdCurrentA, kMaxTravelVelocityRadS * kHoldSpeedRatio);
                }
                if (board.moveToAngleRad != nullptr)
                {
                    board.moveToAngleRad(toRawDeg(cfg.closedAngleDeg) * kDegToRad);
                }

                job = Job::hold;
                jobTargetDeg = cfg.closedAngleDeg;
                jobForceA = holdCurrentA;
                state = State::holding;
                object = ObjectStatus::contactClose;
            }

            void finishJob(MotionResult _result, bool _increasingOpening)
            {
                const Job finished = job;
                const float contactAngleDeg = motorDeg();
                const float targetDeg = jobTargetDeg;
                const bool wantsGrip = (finished == Job::grip) ||
                                       (fabsf(targetDeg - cfg.closedAngleDeg) < 0.1f);
                const float gripForceA = jobForceA;
                stopJob();

                if (_result == MotionResult::contact)
                {
                    object = _increasingOpening ? ObjectStatus::contactOpen : ObjectStatus::contactClose;
                    state = State::contact;
                    if (!_increasingOpening && wantsGrip)
                    {
                        startHolding(contactAngleDeg, gripForceA);
                    }
                    else
                    {
                        state = State::idle;
                        holdAtTarget(targetDeg);
                    }
                }
                else if (_result == MotionResult::arrived)
                {
                    object = ObjectStatus::atTarget;
                    state = State::idle;
                    holdAtTarget(targetDeg);
                }
                else
                {
                    object = ObjectStatus::atTarget;
                    state = State::idle;
                    holdAtTarget(targetDeg);
                }

                if (finished == Job::grip || finished == Job::move || finished == Job::release)
                {
                    printPosition(_result, targetDeg);
                }
            }

            void beginHomeSweep(float _rawTargetDeg, uint32_t _nowMs)
            {
                if (board.applyLimits != nullptr)
                {
                    board.applyLimits(kHomeCurrentA, kHomeVelocityRadS);
                }
                if (board.moveToAngleRad != nullptr)
                {
                    board.moveToAngleRad(_rawTargetDeg * kDegToRad);
                }
                homeStageStartMs = _nowMs;
                homeStageDeadlineMs = _nowMs + kHomeStageTimeoutMs;
                homePressSinceMs = 0;
                homePressing = false;
                homeFaultActive = false;
                homeLogMs = _nowMs;
                settleSinceMs = 0;
            }

            void finishHomeFailure(const char* _message)
            {
                stop();
                respond(_message);
            }

            void updateHome(uint32_t _nowMs)
            {
                if (homePhase == HomePhase::idle || homePhase == HomePhase::settled)
                {
                    return;
                }

                const float angle = rawMotorDeg();
                const float current = fabsf(motorCurrentA());
                const float speed = fabsf(readVelocityRadS());

                if (_nowMs - homeLogMs >= kHomeLogPeriodMs)
                {
                    homeLogMs = _nowMs;
                    ESP_LOGI(kTag,
                             "home seek: raw=%.1f deg iq=%.3f A vel=%.2f rad/s",
                             static_cast<double>(angle),
                             static_cast<double>(current),
                             static_cast<double>(speed));
                }

                if (current >= kHomeFaultCurrentA)
                {
                    if (!homeFaultActive)
                    {
                        homeFaultActive = true;
                        homeFaultSinceMs = _nowMs;
                    }
                    else if ((_nowMs - homeFaultSinceMs) >= kHomeFaultMs)
                    {
                        finishHomeFailure("error home overcurrent");
                        return;
                    }
                }
                else
                {
                    homeFaultActive = false;
                }

                if (_nowMs >= homeStageDeadlineMs)
                {
                    finishHomeFailure("error home timeout");
                    return;
                }

                const bool contactWindow = (_nowMs - homeStageStartMs) >= kHomeStartDelayMs;
                const bool pressing = contactWindow && current >= kHomeContactCurrentA &&
                                      (!std::isfinite(speed) || speed <= kHomeContactVelocityRadS);
                if (!pressing)
                {
                    homePressing = false;
                    return;
                }
                if (!homePressing)
                {
                    homePressing = true;
                    homePressSinceMs = _nowMs;
                }
                if ((_nowMs - homePressSinceMs) < kHomeContactMs)
                {
                    return;
                }
                homePressing = false;

                if (homePhase == HomePhase::seekingClosed)
                {
                    homeClosedDeg = angle;
                    homePhase = HomePhase::seekingOpen;
                    ESP_LOGI(kTag,
                             "home closed contact: raw=%.1f deg iq=%.3f A",
                             static_cast<double>(angle),
                             static_cast<double>(current));
                    beginHomeSweep(homeClosedDeg - homeClosingDir * kHomeSweepDeg, _nowMs);
                    return;
                }

                homeOpenDeg = angle;
                ESP_LOGI(kTag,
                         "home open contact: raw=%.1f deg iq=%.3f A",
                         static_cast<double>(angle),
                         static_cast<double>(current));
                stopJob();

                const float span = fabsf(homeClosedDeg - homeOpenDeg);
                if (!std::isfinite(span) || span < kMinTravelDeg || span > kMaxTravelDeg)
                {
                    char line[48];
                    snprintf(line, sizeof(line), "error home travel %.1f", static_cast<double>(span));
                    finishHomeFailure(line);
                    return;
                }

                const float low = fminf(homeClosedDeg, homeOpenDeg);
                const float high = fmaxf(homeClosedDeg, homeOpenDeg);
                const bool openAtHigh = cfg.openPolarity > 0;
                cfg.referenceDeg = openAtHigh ? high : low;
                cfg.openAngleDeg = 0.0f;
                cfg.closedAngleDeg = openAtHigh ? -span : span;
                refreshCalibrated();

                state = State::idle;
                object = ObjectStatus::atTarget;
                homePhase = HomePhase::settled;
                applyIdleHold();

                char line[96];
                snprintf(line, sizeof(line), "Homed ok %.1f %.1f %.1f",
                         static_cast<double>(cfg.closedAngleDeg - cfg.openAngleDeg),
                         static_cast<double>(cfg.openAngleDeg),
                         static_cast<double>(cfg.closedAngleDeg));
                respond(line);
                saveConfig(false);
            }

            void updateMove(uint32_t _nowMs)
            {
                const float angle = motorDeg();
                const float velocity = readVelocityRadS();
                const bool increasing = jobIncreasingOpening;

                if (!std::isfinite(angle))
                {
                    finishJob(MotionResult::timeout, increasing);
                    return;
                }

                const float error = fabsf(jobTargetDeg - angle);

                const float spanForLimit = fabsf(travelSpanDeg());
                const bool approachEnd = !increasing && error <= spanForLimit * kApproachRatio;
                const float travelCurrent = fminf(fmaxf(kTravelCurrentA, jobForceA), cfg.maxCurrentA);
                const float desiredCurrent = (spanForLimit > 1.0f && !approachEnd) ? travelCurrent : jobForceA;
                if (fabsf(desiredCurrent - appliedCurrentA) > 0.01f && board.applyLimits != nullptr)
                {
                    board.applyLimits(desiredCurrent, jobVelocityRadS);
                    appliedCurrentA = desiredCurrent;
                }

                const bool atTarget = error <= arriveToleranceDeg() &&
                                      (!std::isfinite(velocity) || fabsf(velocity) <= kRestVelocityRadS);
                if (atTarget)
                {
                    if (settleSinceMs == 0)
                    {
                        settleSinceMs = _nowMs;
                    }
                    if ((_nowMs - settleSinceMs) >= kArriveHoldMs)
                    {
                        finishJob(MotionResult::arrived, increasing);
                        return;
                    }
                }
                else
                {
                    settleSinceMs = 0;
                }

                if (_nowMs >= jobDeadlineMs)
                {
                    const float span = fabsf(travelSpanDeg());
                    const float acceptDeg = fmaxf(arriveToleranceDeg(), span * kTimeoutAcceptRatio);
                    if (error <= acceptDeg && fabsf(velocity) <= kContactVelocityRadS)
                    {
                        finishJob(MotionResult::arrived, increasing);
                    }
                    else
                    {
                        finishJob(MotionResult::timeout, increasing);
                    }
                    return;
                }

                if (_nowMs - jobStartMs >= kStallStartDelayMs && _nowMs - stallSampleMs >= kStallSampleMs)
                {
                    const bool motionless = fabsf(angle - stallSampleDeg) <= kStallDeg;
                    stallWindows = motionless ? static_cast<uint8_t>(stallWindows + 1) : 0;
                    stallSampleDeg = angle;
                    stallSampleMs = _nowMs;

                    if (stallWindows >= kStallWindows)
                    {
                        const float span = fabsf(travelSpanDeg());
                        const float endAcceptDeg = fmaxf(arriveToleranceDeg(), span * kEndAcceptRatio);
                        if (error <= endAcceptDeg)
                        {
                            finishJob(MotionResult::arrived, increasing);
                        }
                        else
                        {
                            finishJob(MotionResult::contact, increasing);
                        }
                    }
                }
            }

            void updateHold(uint32_t _nowMs)
            {
                const float angle = motorDeg();
                if (!std::isfinite(angle))
                {
                    return;
                }

                const float slipDeg = fmaxf(kSlipDeg, fabsf(travelSpanDeg()) * kSlipRatio);
                const float openingDirection = (cfg.closedAngleDeg < cfg.openAngleDeg) ? 1.0f : -1.0f;
                const float driftTowardOpen = (angle - holdAngleDeg) * openingDirection;

                if (driftTowardOpen > slipDeg)
                {
                    regripStableSinceMs = 0;
                    if (holdDriftSinceMs == 0)
                    {
                        holdDriftSinceMs = _nowMs;
                    }
                    if ((_nowMs - holdDriftSinceMs) >= kSlipHoldMs)
                    {
                        if (regripCount < kMaxRegrips && state != State::fault)
                        {
                            regripCount++;
                            holding = false;
                            holdDriftSinceMs = 0;
                            char line[48];
                            snprintf(line, sizeof(line), "ok slipped regrip %u", static_cast<unsigned>(regripCount));
                            respond(line);
                            beginMove(cfg.closedAngleDeg, holdForceA, cfg.travelSpeedPercent, Job::grip, false);
                            return;
                        }

                        clearHolding();
                        stopJob();
                        holdCurrentAngle();
                        fault = FaultCode::internal;
                        state = State::fault;
                        respond("error object lost");
                        return;
                    }
                }
                else
                {
                    holdDriftSinceMs = 0;
                    if (regripCount > 0)
                    {
                        if (regripStableSinceMs == 0)
                        {
                            regripStableSinceMs = _nowMs;
                        }
                        else if ((_nowMs - regripStableSinceMs) >= kRegripResetMs)
                        {
                            regripCount = 0;
                            regripStableSinceMs = 0;
                        }
                    }
                }
            }

            void enterIdlePull(uint32_t _nowMs, float _angle)
            {
                idleFailCount = (idleFailCount >= kIdleMaxFails)
                                    ? 1
                                    : static_cast<uint8_t>(idleFailCount + 1);
                idleGuard = IdleGuard::pulling;
                idleStallWindows = 0;
                idleSampleMs = _nowMs;
                idleSampleDeg = _angle;
                applyIdleLimits(fminf(kIdleBreakfreeCurrentA, cfg.maxCurrentA), kIdleRecoverVelocityRadS);
                retargetIdle();
            }

            void enterIdleRest(uint32_t _nowMs)
            {
                idleGuard = IdleGuard::waiting;
                idleGuardMs = _nowMs;
                idleStallWindows = 0;
                applyIdleLimits(kIdleHoldCurrentA, kIdleHoldVelocityRadS);
            }

            void updateIdle(uint32_t _nowMs)
            {
                if (!std::isfinite(idleTargetDeg))
                {
                    return;
                }
                const float angle = motorDeg();
                if (!std::isfinite(angle))
                {
                    return;
                }

                const float driftRef = std::isfinite(idleDriftRefDeg) ? idleDriftRefDeg : idleTargetDeg;

                if (idleParked)
                {
                    if (fabsf(angle - driftRef) > kIdleWakeErrorDeg)
                    {
                        if (idleWakeSinceMs == 0)
                        {
                            idleWakeSinceMs = _nowMs;
                        }
                        else if ((_nowMs - idleWakeSinceMs) >= kIdleWakeMs)
                        {
                            wakeIdle(_nowMs);
                        }
                    }
                    else
                    {
                        idleWakeSinceMs = 0;
                    }
                    return;
                }

                if (idleParkPending)
                {
                    if (static_cast<int32_t>(_nowMs - idleParkSinceMs) >= 0)
                    {
                        parkIdle(_nowMs);
                    }
                    return;
                }

                const float error = fabsf(angle - driftRef);

                if (error <= kIdleSettleDeg)
                {
                    if (idleGuard != IdleGuard::quiet)
                    {
                        idleGuard = IdleGuard::quiet;
                        idleStallWindows = 0;
                        idleFailCount = 0;
                        applyIdleLimits(kIdleHoldCurrentA, kIdleHoldVelocityRadS);
                    }
                    return;
                }

                if (idleGuard == IdleGuard::quiet)
                {
                    if (error > kIdleGuardDeg)
                    {
                        enterIdlePull(_nowMs, angle);
                    }
                    return;
                }

                if (idleGuard == IdleGuard::waiting)
                {
                    if ((_nowMs - idleGuardMs) >= kIdleRetryIntervalMs)
                    {
                        enterIdlePull(_nowMs, angle);
                    }
                    return;
                }

                if ((_nowMs - idleSampleMs) < kIdleSampleMs)
                {
                    return;
                }

                const bool moving = fabsf(angle - idleSampleDeg) > kIdleMotionDeg;
                idleSampleMs = _nowMs;
                idleSampleDeg = angle;
                idleStallWindows = moving ? 0 : static_cast<uint8_t>(idleStallWindows + 1);

                if (idleStallWindows >= kIdleStallWindows)
                {
                    idleStallWindows = 0;
                    enterIdleRest(_nowMs);
                }
            }
        }

        void begin(const BoardHooks& _hooks)
        {
            board = _hooks;
            applyDefaults();
            loadConfig();
            state = State::disabled;
            object = ObjectStatus::atTarget;
            fault = FaultCode::none;
            idleTargetDeg = NAN;
            idleDriftRefDeg = NAN;
            idleGuard = IdleGuard::quiet;
            idleParked = false;
            idleParkPending = false;
            idleParkBlocked = false;
            idleWakeSinceMs = 0;
            stopJob();
        }

        void setReplySink(ReplySink _sink)
        {
            reply = _sink;
        }

        void refreshReadiness();
        bool startInternal(bool _allowCommissioning);
        bool isBusy();

        void update()
        {
            // While the debug or commissioning layer owns the bridge, readiness
            // re-evaluation has to stand down as well: a verdict of "blocked" cuts
            // the bridge, which is exactly what must not happen in the middle of a
            // running initFOC().
            if (!suspended)
            {
                refreshReadiness();
            }
            if (suspended || state == State::disabled)
            {
                return;
            }
            if (board.driverFault != nullptr && board.driverFault())
            {
                stopJob();
                clearHolding();
                holdCurrentAngle();
                if (board.disableMotor != nullptr)
                {
                    board.disableMotor();
                }
                fault = FaultCode::overcurrent;
                state = State::fault;
                object = ObjectStatus::atTarget;
                return;
            }
            if (state != State::fault && boardTemperatureC() >= kOvertemperatureC)
            {
                reportFault(FaultCode::overtemperature);
                respond("error overtemperature");
                return;
            }
            if (!std::isfinite(motorDeg()))
            {
                if (invalidAngleSamples < kEncoderFaultSamples)
                {
                    ++invalidAngleSamples;
                    return;
                }
                reportFault(FaultCode::encoder);
                return;
            }
            invalidAngleSamples = 0;
            if (homePhase != HomePhase::idle && homePhase != HomePhase::settled)
            {
                updateHome(nowMs());
                return;
            }
            if (job == Job::hold)
            {
                updateHold(nowMs());
                return;
            }
            if (job == Job::none)
            {
                if (state == State::idle)
                {
                    updateIdle(nowMs());
                }
                return;
            }
            updateMove(nowMs());
        }

        void reportFault(FaultCode _code)
        {
            stopJob();
            clearHolding();
            holdCurrentAngle();
            if (board.disableMotor != nullptr)
            {
                board.disableMotor();
            }
            fault = _code;
            state = State::fault;
            object = ObjectStatus::atTarget;
        }

        void suspend()
        {
            suspended = true;
            // Freeze in a clean state: a half-finished job left behind would keep
            // isBusy() true and reject every later command once the layer resumes.
            stopJob();
            clearHolding();
            idleParkPending = false;
            if (state != State::fault && state != State::disabled)
            {
                state = State::idle;
            }
        }

        void resume()
        {
            suspended = false;
        }

        bool isSuspended()
        {
            return suspended;
        }

        BlockReason evaluateReadiness(bool _allowCommissioning)
        {
            if (!std::isfinite(motorDeg()))
            {
                return BlockReason::encoder;
            }

            const float bus = hookValue(board.busVolts, NAN);
            if (std::isfinite(bus))
            {
                if (bus < kBusUndervoltageVolts)
                {
                    undervoltageLatched = true;
                    return BlockReason::noSupply;
                }
                if (bus > kBusRecoverVolts)
                {
                    undervoltageLatched = false;
                }
                else if (undervoltageLatched)
                {
                    return BlockReason::noSupply;
                }
            }
            else if (!alignmentReady)
            {
                return BlockReason::noSupply;
            }

            if (board.driverFault != nullptr && board.driverFault())
            {
                return BlockReason::driverFault;
            }
            const float temperature = hookValue(board.boardTemperatureC, NAN);
            if (std::isfinite(temperature) && temperature >= kOvertemperatureC)
            {
                return BlockReason::overtemperature;
            }

            if (!_allowCommissioning)
            {
                // Two independent facts the bridge must not be closed without:
                // the electrical zero (from initFOC, lost on every reset) and the
                // travel span (from homing, kept in NVS). Without the zero there is
                // no usable commutation angle, without the span there is nowhere to
                // go - energising either way just makes the shaft jump.
                if (!alignmentReady)
                {
                    return BlockReason::notCalibrated;
                }
                // Homing itself runs while the span is still unknown, so the span
                // gate has to stand down for the duration of the job.
                if (!calibrated && !isBusy())
                {
                    return BlockReason::notCalibrated;
                }
            }
            return BlockReason::none;
        }

        void engageBlock(BlockReason _reason)
        {
            // Remember whether this cut a live unit or simply confirmed a unit that was
            // already parked. Recovery only makes sense for the first case: re-enabling
            // a unit that was never running would undo an operator's STOP.
            blockInterruptedRun = state != State::disabled && state != State::fault;
            stopJob();
            clearHolding();
            suspended = false;
            idleParked = false;
            idleParkPending = false;
            idleParkBlocked = false;
            if (board.disableMotor != nullptr)
            {
                board.disableMotor();
            }
            block = _reason;
            state = State::disabled;
            object = ObjectStatus::atTarget;
        }

        void refreshReadiness()
        {
            const uint32_t now = nowMs();
            if (lastReadinessMs != 0 && (now - lastReadinessMs) < kReadinessPeriodMs)
            {
                return;
            }
            lastReadinessMs = now;

            if (state == State::fault)
            {
                return;
            }

            const BlockReason reason = evaluateReadiness(false);
            if (reason == BlockReason::none)
            {
                blockConfirmTicks = 0;
                if (block != BlockReason::none)
                {
                    block = BlockReason::none;
                    // Coming back from a cut that this layer caused. Without this the
                    // gripper sits in standby white after the bus returns, still with
                    // the bridge open, so the ring says "powered but idle by choice"
                    // when nothing chose anything - it has to be re-commanded by hand.
                    if (blockInterruptedRun)
                    {
                        blockInterruptedRun = false;
                        startInternal(false);
                    }
                }
                return;
            }
            if (reason == block)
            {
                blockConfirmTicks = 0;
                return;
            }
            if (blockConfirmTicks < kBlockConfirmTicks)
            {
                ++blockConfirmTicks;
                return;
            }
            blockConfirmTicks = 0;
            engageBlock(reason);
        }

        bool startInternal(bool _allowCommissioning)
        {
            if (state == State::fault)
            {
                block = BlockReason::none;
                return false;
            }
            const BlockReason reason = evaluateReadiness(_allowCommissioning);
            if (reason != BlockReason::none)
            {
                stopJob();
                clearHolding();
                suspended = false;
                idleParked = false;
                idleParkPending = false;
                idleParkBlocked = false;
                if (board.disableMotor != nullptr)
                {
                    board.disableMotor();
                }
                block = reason;
                state = State::disabled;
                object = ObjectStatus::atTarget;
                return false;
            }

            block = BlockReason::none;
            suspended = false;
            fault = FaultCode::none;
            object = ObjectStatus::atTarget;
            stopJob();
            clearHolding();
            if (board.enableMotor != nullptr)
            {
                board.enableMotor();
            }
            applyIdleHold();
            state = State::idle;
            return true;
        }

        bool start()
        {
            return startInternal(false);
        }

        void setAlignmentReady(bool _ready)
        {
            alignmentReady = _ready;
            if (_ready && block == BlockReason::noSupply)
            {
                block = BlockReason::none;
            }
        }

        BlockReason blockReason()
        {
            return block;
        }

        void stop()
        {
            suspended = false;
            block = BlockReason::none;
            stopJob();
            clearHolding();
            holdCurrentAngle();
            idleParked = false;
            idleParkPending = false;
            idleParkBlocked = false;
            idleWakeSinceMs = 0;
            if (board.disableMotor != nullptr)
            {
                board.disableMotor();
            }
            state = State::disabled;
            object = ObjectStatus::atTarget;
        }

        bool isCalibrated()
        {
            return calibrated;
        }

        bool isFocReady()
        {
            return alignmentReady;
        }

        float forceNewton(float _ampere)
        {
            const float radiusM = cfg.pinionRadiusMm * 0.001f;
            if (!(radiusM > 0.0f))
            {
                return NAN;
            }
            return cfg.torqueNmPerA * _ampere / radiusM;
        }

        bool isBusy()
        {
            return job != Job::none || (homePhase != HomePhase::idle && homePhase != HomePhase::settled);
        }

        Status status()
        {
            Status result;
            result.state = state;
            result.object = object;
            result.calibrated = calibrated;
            result.block = block;
            result.ready = alignmentReady && block == BlockReason::none &&
                           state != State::disabled && state != State::fault;
            result.openingPercent = openingFromAngle(motorDeg());
            result.currentA = motorCurrentA();
            result.temperatureC = hookValue(board.boardTemperatureC, NAN);
            result.fault = fault;
            return result;
        }

        size_t formatStatus(const Status& _status, char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }

            const int written = snprintf(_buffer,
                                         _size,
                                         "%u %u %.1f %.3f %.1f 0x%02X",
                                         static_cast<unsigned>(_status.state),
                                         static_cast<unsigned>(_status.object),
                                         static_cast<double>(_status.openingPercent),
                                         static_cast<double>(_status.currentA),
                                         static_cast<double>(_status.temperatureC),
                                         static_cast<unsigned>(_status.fault));
            if (written < 0)
            {
                return 0;
            }
            return (static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : _size - 1;
        }

        size_t formatConfig(char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }

            const int written = snprintf(_buffer,
                                         _size,
                                         "cal=%d open=%.1f closed=%.1f force=%.3f maxcur=%.2f "
                                         "stall=%.3f "
                                         "speed=%.0f hold=%.2f polar=%d backlash=%.1f kt=%.3f "
                                         "radius=%.1f node=%u",
                                         calibrated ? 1 : 0,
                                         static_cast<double>(cfg.openAngleDeg),
                                         static_cast<double>(cfg.closedAngleDeg),
                                         static_cast<double>(cfg.defaultForceA),
                                         static_cast<double>(cfg.maxCurrentA),
                                         static_cast<double>(cfg.stallCurrentA),
                                         static_cast<double>(cfg.travelSpeedPercent),
                                         static_cast<double>(cfg.holdRatio),
                                         static_cast<int>(cfg.openPolarity),
                                         static_cast<double>(cfg.backlashDeg),
                                         static_cast<double>(cfg.torqueNmPerA),
                                         static_cast<double>(cfg.pinionRadiusMm),
                                         static_cast<unsigned>(cfg.nodeId));
            if (written < 0)
            {
                return 0;
            }
            return (static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : _size - 1;
        }

        Config& config()
        {
            return cfg;
        }

        bool loadConfig()
        {
            nvs_handle_t handle = 0;
            if (nvs_open(kNamespace, NVS_READONLY, &handle) != ESP_OK)
            {
                refreshCalibrated();
                return false;
            }

            Persisted blob = {};
            size_t length = sizeof(blob);
            const esp_err_t err = nvs_get_blob(handle, kBlobKey, &blob, &length);
            nvs_close(handle);

            if (err != ESP_OK || length != sizeof(blob) ||
                (blob.magic != kBlobMagic && blob.magic != kBlobMagicPrev && blob.magic != kBlobMagicLegacy))
            {
                refreshCalibrated();
                return false;
            }

            if (blob.magic == kBlobMagicLegacy)
            {
                cfg.openAngleDeg = blob.config.openAngleDeg;
                cfg.closedAngleDeg = blob.config.closedAngleDeg;
                cfg.referenceDeg = blob.config.referenceDeg;
                cfg.openPolarity = blob.config.openPolarity;
                cfg.nodeId = blob.config.nodeId;
                persistedMaxCurrentA = cfg.maxCurrentA;
                refreshCalibrated();
                return true;
            }

            cfg = blob.config;
            if (blob.magic == kBlobMagicPrev)
            {
                cfg.maxCurrentA = kDefaultMaxCurrentA;
                cfg.stallCurrentA = fminf(cfg.stallCurrentA, cfg.maxCurrentA);
                cfg.defaultForceA = fminf(cfg.defaultForceA, cfg.maxCurrentA);
            }
            persistedMaxCurrentA = cfg.maxCurrentA;
            refreshCalibrated();
            return true;
        }

        bool saveConfig(bool _persistRuntime)
        {
            nvs_handle_t handle = 0;
            if (nvs_open(kNamespace, NVS_READWRITE, &handle) != ESP_OK)
            {
                return false;
            }

            Persisted blob = {};
            blob.magic = kBlobMagic;
            blob.config = cfg;

            if (!_persistRuntime)
            {
                Persisted stored = {};
                size_t storedLength = sizeof(stored);
                const bool hasStored = nvs_get_blob(handle, kBlobKey, &stored, &storedLength) == ESP_OK &&
                                       storedLength == sizeof(stored) &&
                                       stored.magic == kBlobMagic;
                if (hasStored)
                {
                    blob.config = stored.config;
                }

                blob.config.openAngleDeg = cfg.openAngleDeg;
                blob.config.closedAngleDeg = cfg.closedAngleDeg;
                blob.config.referenceDeg = cfg.referenceDeg;
                blob.config.openPolarity = cfg.openPolarity;

                if (!hasStored)
                {
                    blob.config.maxCurrentA = persistedMaxCurrentA;
                }
            }

            const esp_err_t err = nvs_set_blob(handle, kBlobKey, &blob, sizeof(blob));
            const esp_err_t commitErr = (err == ESP_OK) ? nvs_commit(handle) : err;
            nvs_close(handle);

            if (commitErr != ESP_OK)
            {
                return false;
            }
            if (_persistRuntime)
            {
                persistedMaxCurrentA = cfg.maxCurrentA;
            }
            return true;
        }

        void resetConfig()
        {
            applyDefaults();
            refreshCalibrated();
        }

        bool setParameter(const char* _key, float _value, float* _applied)
        {
            if (_key == nullptr || !std::isfinite(_value))
            {
                return false;
            }

            float applied = _value;

            if (strcmp(_key, "force") == 0)
            {
                cfg.defaultForceA = clampf(_value, 0.05f, cfg.maxCurrentA);
                applied = cfg.defaultForceA;
            }
            else if (strcmp(_key, "maxcur") == 0)
            {
                cfg.maxCurrentA = clampf(_value, kMinCurrentA, kMaxCurrentCeilingA);
                applied = cfg.maxCurrentA;
            }
            else if (strcmp(_key, "stallcur") == 0)
            {
                cfg.stallCurrentA = clampf(_value, 0.02f, cfg.maxCurrentA);
                applied = cfg.stallCurrentA;
            }
            else if (strcmp(_key, "speed") == 0)
            {
                cfg.travelSpeedPercent = clampf(_value, 5.0f, 100.0f);
                applied = cfg.travelSpeedPercent;
            }
            else if (strcmp(_key, "hold") == 0)
            {
                cfg.holdRatio = clampf(_value, 0.20f, 1.0f);
                applied = cfg.holdRatio;
            }
            else if (strcmp(_key, "polar") == 0)
            {
                if (_value == 0.0f)
                {
                    return false;
                }
                cfg.openPolarity = (_value > 0.0f) ? 1 : -1;
                invalidateCalibration();
                applied = static_cast<float>(cfg.openPolarity);
            }
            else if (strcmp(_key, "backlash") == 0)
            {
                cfg.backlashDeg = clampf(_value, 0.0f, 20.0f);
                applied = cfg.backlashDeg;
            }
            else if (strcmp(_key, "kt") == 0)
            {
                cfg.torqueNmPerA = clampf(_value, 0.001f, 1.0f);
                applied = cfg.torqueNmPerA;
            }
            else if (strcmp(_key, "radius") == 0)
            {
                cfg.pinionRadiusMm = clampf(_value, 0.5f, 50.0f);
                applied = cfg.pinionRadiusMm;
            }
            else if (strcmp(_key, "node") == 0)
            {
                if (_value < 1.0f || _value > 15.0f)
                {
                    return false;
                }
                cfg.nodeId = static_cast<uint8_t>(_value);
                applied = static_cast<float>(cfg.nodeId);
            }
            else if (strcmp(_key, "stall") == 0 || strcmp(_key, "stallcur") == 0)
            {
                cfg.stallCurrentA = clampf(_value, 0.02f, cfg.maxCurrentA);
                applied = cfg.stallCurrentA;
            }
            else
            {
                return false;
            }

            refreshCalibrated();
            if (_applied != nullptr)
            {
                *_applied = applied;
            }
            return true;
        }

        bool setMaxCurrentPersistent(float _ampere)
        {
            if (!setParameter("maxcur", _ampere))
            {
                return false;
            }
            return saveConfig(true);
        }

        float persistedMaxCurrent()
        {
            return persistedMaxCurrentA;
        }

        float openingPercent()
        {
            return openingFromAngle(motorDeg());
        }

        float openingAtAngle(float _deg)
        {
            return openingFromAngle(_deg);
        }

        float motorAngleDeg()
        {
            return motorDeg();
        }

        float motorVelocityRadS()
        {
            return readVelocityRadS();
        }

        bool ensureEnabled(bool _allowCommissioning)
        {
            if (state == State::fault)
            {
                return false;
            }
            // Every business command re-claims the layer from the debug layer, so a
            // forgotten resume() can never leave the state machine un-driven while a
            // job is armed.
            suspended = false;
            if (state == State::disabled)
            {
                if (!startInternal(_allowCommissioning))
                {
                    return false;
                }
            }
            if (idleParked || idleParkPending)
            {
                wakeIdle(nowMs());
            }
            else if (board.enableMotor != nullptr)
            {
                board.enableMotor();
            }
            return true;
        }

        MotionResult calibrate()
        {
            if (state == State::fault)
            {
                return MotionResult::rejected;
            }
            if (isBusy())
            {
                return MotionResult::rejected;
            }
            // Homing is the one command allowed to close the bridge while the travel
            // span is still unknown - it is the command that produces the span.
            if (!ensureEnabled(true))
            {
                return MotionResult::rejected;
            }

            stopJob();
            state = State::closing;
            object = ObjectStatus::moving;
            homePhase = HomePhase::seekingClosed;
            homeClosingDir = (cfg.openPolarity > 0) ? -1.0f : 1.0f;

            const uint32_t now = nowMs();
            beginHomeSweep(rawMotorDeg() + homeClosingDir * kHomeSweepDeg, now);
            return MotionResult::accepted;
        }

        FocResult runFocCalibration()
        {
            if (state == State::fault)
            {
                return FocResult::fault;
            }
            if (isBusy())
            {
                return FocResult::busy;
            }
            if (board.runFocCalibration == nullptr)
            {
                return FocResult::unsupported;
            }
            const float bus = hookValue(board.busVolts, NAN);
            if (!std::isfinite(bus) || bus < kFocCalibrationMinBusVolts)
            {
                return FocResult::noSupply;
            }
            if (!std::isfinite(motorDeg()))
            {
                return FocResult::encoder;
            }
            if (board.driverFault != nullptr && board.driverFault())
            {
                return FocResult::driverFault;
            }
            const float temperature = hookValue(board.boardTemperatureC, NAN);
            if (std::isfinite(temperature) && temperature >= kOvertemperatureC)
            {
                return FocResult::overtemperature;
            }

            suspended = true;
            alignmentReady = false;
            const FocResult result = board.runFocCalibration();
            suspended = false;
            alignmentReady = (result == FocResult::ok);
            stop();
            if (!alignmentReady || !calibrated)
            {
                block = BlockReason::notCalibrated;
            }
            return result;
        }

        MotionResult moveTo(float _openingPercent, float _forceA, float _speedPercent)
        {
            if (!calibrated)
            {
                return MotionResult::notCalibrated;
            }
            if (!ensureEnabled(false))
            {
                return MotionResult::rejected;
            }
            if (job == Job::hold)
            {
                clearHolding();
                stopJob();
            }
            if (isBusy())
            {
                return MotionResult::rejected;
            }

            const float percent = clampf(_openingPercent, 0.0f, 100.0f);
            const float currentOpening = openingFromAngle(motorDeg());
            const bool increasing = !std::isfinite(currentOpening) || (percent > currentOpening);

            beginMove(angleFromOpening(percent), _forceA, _speedPercent, Job::move, increasing);
            return MotionResult::accepted;
        }

        MotionResult grip(float _forceA)
        {
            if (!calibrated)
            {
                return MotionResult::notCalibrated;
            }
            if (!ensureEnabled(false))
            {
                return MotionResult::rejected;
            }
            if (job == Job::hold)
            {
                clearHolding();
                stopJob();
            }
            if (isBusy())
            {
                return MotionResult::rejected;
            }

            beginMove(cfg.closedAngleDeg, _forceA, cfg.travelSpeedPercent, Job::grip, false);
            return MotionResult::accepted;
        }

        MotionResult release()
        {
            if (!calibrated)
            {
                return MotionResult::notCalibrated;
            }
            if (!ensureEnabled(false))
            {
                return MotionResult::rejected;
            }
            if (job == Job::hold)
            {
                clearHolding();
                stopJob();
            }
            if (isBusy())
            {
                return MotionResult::rejected;
            }

            beginMove(softOpenAngleDeg(), cfg.defaultForceA, cfg.travelSpeedPercent, Job::release, true);
            return MotionResult::accepted;
        }
    }
}
