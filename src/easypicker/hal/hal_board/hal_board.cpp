#include "hal_board.h"
#include <Arduino.h>
#include <cstdio>
#include <soc/sens_reg.h>
#include "hal_config.h"

SemaphoreHandle_t gFocSyncSem = nullptr;
volatile uint32_t gFocIsrFrames = 0;

namespace
{
    constexpr uint8_t kBoardIdPins[HAL_BOARD_ID_COUNT] = {HAL_PIN_BOARD_ID0, HAL_PIN_BOARD_ID1, HAL_PIN_BOARD_ID2};

#if HAL_FOC_TASK
    TaskHandle_t focTaskHandle = nullptr;

    void focTaskEntry(void*)
    {
#if HAL_FOC_TEP_POLL
        uint32_t telemetryDivider = 0;
        uint32_t powerDivider = 0;
        for (;;)
        {
            HAL::MotorWaitValley();
            if (HAL::IsFocPaused())
            {
                vTaskDelay(pdMS_TO_TICKS(2));
                continue;
            }

            if (++powerDivider >= HAL_POWER_SAMPLE_DIVIDER)
            {
                powerDivider = 0;
                HAL::MotorSamplePower();
                continue;
            }

            if (++telemetryDivider >= HAL_ENC_TELEMETRY_DIVIDER)
            {
                telemetryDivider = 0;
                const uint32_t encStartUs = micros();
                HAL::EncoderUpdate();
                HAL::GetMotorData().encUs = micros() - encStartUs;
            }
            HAL::MotorSample();
            HAL::MotorUpdate();
        }
#elif HAL_FOC_SYNC_ISR
        for (;;)
        {
            if (xSemaphoreTake(gFocSyncSem, portMAX_DELAY) != pdTRUE)
            {
                continue;
            }
            if (!HAL::IsFocPaused())
            {
                HAL::MotorUpdate();
                HAL::EncoderUpdate();
            }
        }
#else
        TickType_t lastWake = xTaskGetTickCount();
        for (;;)
        {
            if (!HAL::IsFocPaused())
            {
                HAL::MotorUpdate();
                HAL::EncoderUpdate();
            }
            vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(HAL_FOC_TASK_INTERVAL_MS));
        }
#endif
    }
#endif
} // namespace

void HAL_Board::boardIdInit()
{
    boardId = 0;
    for (uint8_t index = 0; index < HAL_BOARD_ID_COUNT; index++)
    {
        pinMode(kBoardIdPins[index], INPUT_PULLUP);
    }

    delay(2);
    for (uint8_t index = 0; index < HAL_BOARD_ID_COUNT; index++)
    {
        if (digitalRead(kBoardIdPins[index]) == LOW)
        {
            boardId |= static_cast<uint8_t>(1 << index);
        }
    }

#if HAL_CAN_NODE_FROM_DIP
    canNodeId = boardId + HAL_CAN_NODE_OFFSET;
#else
    canNodeId = HAL_CAN_NODE_OFFSET;
#endif
}

void HAL_Board::init()
{
#if HAL_FOC_SYNC_ISR
    if (gFocSyncSem == nullptr)
    {
        gFocSyncSem = xSemaphoreCreateCounting(1, 0);
    }
#endif

    Serial.begin(115200);
    delay(200);

    pinMode(HAL_PIN_MOTOR_NSLEEP, OUTPUT);
    digitalWrite(HAL_PIN_MOTOR_NSLEEP, LOW);
    pinMode(HAL_PIN_MOTOR_NFAULT, INPUT);

    pinMode(HAL_PIN_IMU_INT1, INPUT);

    boardIdInit();
    powerInit();
    rgbInit();
    sensorInit();
    canInit();
    encoderInit();
    motorInit();

    Serial.printf("easypicker boot: %s, imu %s, can %s\n",
           type(),
           imu.present ? "ready" : "missing",
           canStats.installed ? "ready" : "missing");
    Serial.printf("board id: dip=%u -> can node=%u (dip id0=%d id1=%d id2=%d)\n",
           boardId,
           canNodeId,
           digitalRead(HAL_PIN_BOARD_ID0),
           digitalRead(HAL_PIN_BOARD_ID1),
           digitalRead(HAL_PIN_BOARD_ID2));
    Serial.printf("power: vin %.2fV (%.0fmV) | ntc %.0f ohm | %.1fC\n",
           power.vinVolts,
           power.vinMillivolts,
           power.ntcOhm,
           power.temperatureC);

#if HAL_FOC_TASK
#if HAL_FOC_TEP_POLL
    disableCore1WDT();
#endif

    xTaskCreatePinnedToCore(focTaskEntry,
                            "foc",
                            HAL_FOC_TASK_STACK,
                            nullptr,
                            HAL_FOC_TASK_PRIORITY,
                            &focTaskHandle,
                            HAL_FOC_TASK_CORE);
#if HAL_FOC_TEP_POLL
    Serial.printf("foc task: core %d, prio %d, tep poll %dHz pwm / %d = %dHz\n",
           HAL_FOC_TASK_CORE,
           HAL_FOC_TASK_PRIORITY,
           HAL_MOTOR_PWM_FREQUENCY,
           HAL_FOC_TEP_DIVIDER,
           HAL_MOTOR_PWM_FREQUENCY / HAL_FOC_TEP_DIVIDER);
#elif HAL_FOC_SYNC_ISR
    Serial.printf("foc task: core %d, prio %d, isr sync %dHz pwm / %d = %dHz\n",
           HAL_FOC_TASK_CORE,
           HAL_FOC_TASK_PRIORITY,
           HAL_MOTOR_PWM_FREQUENCY,
           HAL_FOC_TEP_DIVIDER,
           HAL_MOTOR_PWM_FREQUENCY / HAL_FOC_TEP_DIVIDER);
#else
    Serial.printf("foc task: core %d, priority %d, %dms interval\n",
           HAL_FOC_TASK_CORE,
           HAL_FOC_TASK_PRIORITY,
           HAL_FOC_TASK_INTERVAL_MS);
#endif
#endif
}

void HAL_Board::reboot() { ESP.restart(); }
