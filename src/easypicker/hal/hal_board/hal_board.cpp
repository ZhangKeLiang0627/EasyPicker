#include "hal_board.h"
#include <Arduino.h>
#include <cstdio>
#include "hal_config.h"

namespace
{
    constexpr uint8_t kBoardIdPins[HAL_BOARD_ID_COUNT] = {HAL_PIN_BOARD_ID0, HAL_PIN_BOARD_ID1, HAL_PIN_BOARD_ID2};

#if HAL_FOC_TASK
    TaskHandle_t focTaskHandle = nullptr;

    void focTaskEntry(void*)
    {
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

    printf("easypicker boot: %s, imu %s, can %s\n",
           type(),
           imu.present ? "ready" : "missing",
           canStats.installed ? "ready" : "missing");
    printf("board id: dip=%u -> can node=%u (dip id0=%d id1=%d id2=%d)\n",
           boardId,
           canNodeId,
           digitalRead(HAL_PIN_BOARD_ID0),
           digitalRead(HAL_PIN_BOARD_ID1),
           digitalRead(HAL_PIN_BOARD_ID2));
    printf("power: vin %.2fV (%.0fmV) | ntc %.0f ohm | %.1fC\n",
           power.vinVolts,
           power.vinMillivolts,
           power.ntcOhm,
           power.temperatureC);

#if HAL_FOC_TASK
    xTaskCreatePinnedToCore(focTaskEntry,
                            "foc",
                            HAL_FOC_TASK_STACK,
                            nullptr,
                            HAL_FOC_TASK_PRIORITY,
                            &focTaskHandle,
                            HAL_FOC_TASK_CORE);
    printf("foc task: core %d, priority %d, %dms interval\n",
           HAL_FOC_TASK_CORE,
           HAL_FOC_TASK_PRIORITY,
           HAL_FOC_TASK_INTERVAL_MS);
#endif
}

void HAL_Board::reboot() { ESP.restart(); }
