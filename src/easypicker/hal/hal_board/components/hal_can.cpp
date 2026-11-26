#include <Arduino.h>
#include "driver/twai.h"
#include <cstring>
#include "../hal_board.h"
#include "../hal_config.h"

namespace
{
    bool canInstalled = false;

    twai_timing_config_t timingConfig()
    {
#if HAL_CAN_BITRATE_KBPS == 1000
        return TWAI_TIMING_CONFIG_1MBITS();
#elif HAL_CAN_BITRATE_KBPS == 800
        return TWAI_TIMING_CONFIG_800KBITS();
#elif HAL_CAN_BITRATE_KBPS == 500
        return TWAI_TIMING_CONFIG_500KBITS();
#elif HAL_CAN_BITRATE_KBPS == 250
        return TWAI_TIMING_CONFIG_250KBITS();
#elif HAL_CAN_BITRATE_KBPS == 125
        return TWAI_TIMING_CONFIG_125KBITS();
#else
#error "HAL_CAN_BITRATE_KBPS must be one of 1000 / 800 / 500 / 250 / 125"
#endif
    }

    const char* stateName(twai_state_t state)
    {
        switch (state)
        {
            case TWAI_STATE_STOPPED:
                return "stopped";
            case TWAI_STATE_RUNNING:
                return "running";
            case TWAI_STATE_BUS_OFF:
                return "bus-off";
            case TWAI_STATE_RECOVERING:
                return "recovering";
            default:
                return "unknown";
        }
    }
} // namespace

void HAL_Board::canInit()
{
#if HAL_CAN_SELF_TEST
    const twai_mode_t mode = TWAI_MODE_NO_ACK;
#else
    const twai_mode_t mode = TWAI_MODE_NORMAL;
#endif

    twai_general_config_t generalConfig =
        TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)HAL_PIN_CAN_TX, (gpio_num_t)HAL_PIN_CAN_RX, mode);
    generalConfig.tx_queue_len = HAL_CAN_TX_QUEUE_LENGTH;
    generalConfig.rx_queue_len = HAL_CAN_RX_QUEUE_LENGTH;

    twai_timing_config_t timing = timingConfig();
    twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t result = twai_driver_install(&generalConfig, &timing, &filter);
    if (result != ESP_OK)
    {
        Serial.printf("twai install failed: %d\n", result);
        return;
    }

    result = twai_start();
    if (result != ESP_OK)
    {
        Serial.printf("twai start failed: %d\n", result);
        twai_driver_uninstall();
        return;
    }

    canInstalled = true;
    canStats.installed = true;
    Serial.printf("twai ready: %d kbps tx=%d rx=%d %s\n", HAL_CAN_BITRATE_KBPS, HAL_PIN_CAN_TX, HAL_PIN_CAN_RX,
           HAL_CAN_SELF_TEST ? "self-test" : "normal");
}

void HAL_Board::canUpdate()
{
    if (!canInstalled)
    {
        return;
    }

    twai_message_t message;
    while (twai_receive(&message, 0) == ESP_OK)
    {
        canStats.rxCount++;

        canLastRx.id = message.identifier;
        canLastRx.length = message.data_length_code > CAN::kMaxDataLength ? CAN::kMaxDataLength : message.data_length_code;
        canLastRx.extended = message.extd != 0;
        canLastRx.remote = message.rtr != 0;
        memcpy(canLastRx.data, message.data, canLastRx.length);
        canHasPendingRx = true;
    }

    twai_status_info_t info;
    if (twai_get_status_info(&info) != ESP_OK)
    {
        return;
    }

    canStats.busOff = info.state == TWAI_STATE_BUS_OFF;
    canStats.state = stateName(info.state);
    canStats.txErrorCounter = info.tx_error_counter;
    canStats.rxErrorCounter = info.rx_error_counter;

    if (canStats.busOff)
    {
        if (twai_initiate_recovery() == ESP_OK)
        {
            canStats.recoverCount++;
        }
    }
}

bool HAL_Board::canSend(const CAN::Frame& frame)
{
    if (!canInstalled || frame.length > CAN::kMaxDataLength)
    {
        return false;
    }

    twai_message_t message = {};
    message.identifier = frame.id;
    message.extd = frame.extended ? 1 : 0;
    message.rtr = frame.remote ? 1 : 0;
    message.data_length_code = frame.length;
    memcpy(message.data, frame.data, frame.length);

    if (twai_transmit(&message, pdMS_TO_TICKS(10)) != ESP_OK)
    {
        return false;
    }

    canStats.txCount++;
    return true;
}
