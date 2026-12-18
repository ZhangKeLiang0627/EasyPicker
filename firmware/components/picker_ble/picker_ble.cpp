#include "picker_ble.h"

#include <cstdio>
#include <cstring>

#include "esp_bt.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

extern "C" void ble_store_config_init(void);

namespace picker
{
    namespace ble
    {
        namespace
        {
            constexpr const char* kTag = "picker_ble";
            constexpr const char* kNamePrefix = "EasyPicker-";
            constexpr uint32_t kAdvIntervalMs = 100;
            constexpr size_t kLineMax = 64;
            constexpr size_t kReplyQueueDepth = 8;
            constexpr size_t kReplyLineMax = 224;
            constexpr size_t kTelemetryQueueDepth = 8;
            constexpr size_t kTelemetryMaxBytes = 200;
            constexpr uint8_t kStreamHzDefault = 20;
            constexpr uint8_t kStreamHzMin = 5;
            constexpr uint8_t kStreamHzMax = 50;
            constexpr uint32_t kNotifyReplyBit = 0x01;
            constexpr uint32_t kNotifyTelemetryBit = 0x02;
            constexpr UBaseType_t kTxTaskPriority = 6;
            constexpr uint32_t kTxTaskStack = 3072;
            constexpr uint8_t kDefaultMtu = 23;
            constexpr uint16_t kConnIntervalMin = 12;
            constexpr uint16_t kConnIntervalMax = 24;
            constexpr uint16_t kConnSupervisionTimeout = 400;
            constexpr esp_power_level_t kTxPowerLevel = ESP_PWR_LVL_P12;

            const ble_uuid128_t kServiceUuid = BLE_UUID128_INIT(
                0x72, 0x65, 0x6b, 0x63, 0x69, 0x70, 0x3e, 0x8c, 0x11, 0x4a, 0x01, 0x00, 0x08, 0x28, 0x1e, 0x7b);
            const ble_uuid128_t kCmdUuid = BLE_UUID128_INIT(
                0x72, 0x65, 0x6b, 0x63, 0x69, 0x70, 0x3e, 0x8c, 0x11, 0x4a, 0x02, 0x00, 0x08, 0x28, 0x1e, 0x7b);
            const ble_uuid128_t kReplyUuid = BLE_UUID128_INIT(
                0x72, 0x65, 0x6b, 0x63, 0x69, 0x70, 0x3e, 0x8c, 0x11, 0x4a, 0x03, 0x00, 0x08, 0x28, 0x1e, 0x7b);
            const ble_uuid128_t kTelemetryUuid = BLE_UUID128_INIT(
                0x72, 0x65, 0x6b, 0x63, 0x69, 0x70, 0x3e, 0x8c, 0x11, 0x4a, 0x04, 0x00, 0x08, 0x28, 0x1e, 0x7b);
            const ble_uuid128_t kInfoUuid = BLE_UUID128_INIT(
                0x72, 0x65, 0x6b, 0x63, 0x69, 0x70, 0x3e, 0x8c, 0x11, 0x4a, 0x05, 0x00, 0x08, 0x28, 0x1e, 0x7b);

            struct ReplyItem
            {
                uint16_t length;
                char text[kReplyLineMax];
            };

            struct TelemetryItem
            {
                uint8_t length;
                uint8_t data[kTelemetryMaxBytes];
            };

            char deviceName[24] = {};
            uint8_t deviceMac[6] = {};
            uint8_t ownAddrType = 0;
            uint16_t replyValHandle = 0;
            uint16_t telemetryValHandle = 0;
            uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
            uint8_t mtuValue = kDefaultMtu;
            bool replySubscribed = false;
            bool telemetrySubscribed = false;
            uint8_t streamHzValue = kStreamHzDefault;
            LineHandler lineHandler = nullptr;
            ConnectionHandler connectionHandler = nullptr;
            TaskHandle_t txTaskHandle = nullptr;

            StaticQueue_t replyQueueStorage = {};
            uint8_t replyQueueBuffer[kReplyQueueDepth * sizeof(ReplyItem)] = {};
            QueueHandle_t replyQueue = nullptr;

            StaticQueue_t telemetryQueueStorage = {};
            uint8_t telemetryQueueBuffer[kTelemetryQueueDepth * sizeof(TelemetryItem)] = {};
            QueueHandle_t telemetryQueue = nullptr;

            void logHeap(const char* _stage)
            {
                ESP_LOGI(kTag, "%s: internal free=%u largest=%u", _stage,
                         static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                         static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)));
            }

            void enqueueReply(const char* _line)
            {
                if (_line == nullptr || replyQueue == nullptr || connHandle == BLE_HS_CONN_HANDLE_NONE)
                {
                    return;
                }
                ReplyItem item = {};
                size_t length = strlen(_line);
                if (length >= sizeof(item.text) - 1)
                {
                    length = sizeof(item.text) - 2;
                }
                memcpy(item.text, _line, length);
                bool hasNewline = false;
                for (size_t i = 0; i < length; ++i)
                {
                    if (item.text[i] == '\n')
                    {
                        hasNewline = true;
                        break;
                    }
                }
                if (!hasNewline)
                {
                    item.text[length++] = '\n';
                }
                item.text[length] = '\0';
                item.length = static_cast<uint16_t>(length);
                if (xQueueSend(replyQueue, &item, 0) != pdTRUE)
                {
                    ESP_LOGW(kTag, "reply queue full");
                    return;
                }
                if (txTaskHandle != nullptr)
                {
                    xTaskNotify(txTaskHandle, kNotifyReplyBit, eSetBits);
                }
            }

            void enqueueTelemetry(const uint8_t* _frame, size_t _length)
            {
                if (_frame == nullptr || _length == 0 || _length > kTelemetryMaxBytes || telemetryQueue == nullptr)
                {
                    return;
                }
                if (connHandle == BLE_HS_CONN_HANDLE_NONE || !telemetrySubscribed || _length + 3 > mtuValue)
                {
                    return;
                }
                TelemetryItem item = {};
                item.length = static_cast<uint8_t>(_length);
                memcpy(item.data, _frame, _length);
                if (xQueueSend(telemetryQueue, &item, 0) != pdTRUE)
                {
                    TelemetryItem dropped = {};
                    xQueueReceive(telemetryQueue, &dropped, 0);
                    xQueueSend(telemetryQueue, &item, 0);
                }
                if (txTaskHandle != nullptr)
                {
                    xTaskNotify(txTaskHandle, kNotifyTelemetryBit, eSetBits);
                }
            }

            int onCommandWrite(uint16_t, uint16_t, struct ble_gatt_access_ctxt* _ctxt, void*)
            {
                if (_ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR)
                {
                    return BLE_ATT_ERR_UNLIKELY;
                }
                const uint16_t length = OS_MBUF_PKTLEN(_ctxt->om);
                if (length == 0)
                {
                    return 0;
                }
                if (length >= kLineMax)
                {
                    enqueueReply("error line too long");
                    return 0;
                }
                char line[kLineMax] = {};
                if (os_mbuf_copydata(_ctxt->om, 0, length, line) != 0)
                {
                    return BLE_ATT_ERR_UNLIKELY;
                }
                size_t used = length;
                while (used > 0 && (line[used - 1] == '\r' || line[used - 1] == '\n'))
                {
                    --used;
                }
                line[used] = '\0';
                if (used == 0)
                {
                    return 0;
                }
                if (lineHandler != nullptr)
                {
                    lineHandler(line);
                }
                return 0;
            }

            int onNotifyAccess(uint16_t, uint16_t, struct ble_gatt_access_ctxt* _ctxt, void*)
            {
                return (_ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) ? BLE_ATT_ERR_READ_NOT_PERMITTED : 0;
            }

            size_t formatInfoText(char* _buffer, size_t _size)
            {
                if (_buffer == nullptr || _size == 0)
                {
                    return 0;
                }
                return static_cast<size_t>(snprintf(_buffer, _size, "name=%s mac=%02X:%02X:%02X:%02X:%02X:%02X",
                                                    deviceName,
                                                    deviceMac[0], deviceMac[1], deviceMac[2],
                                                    deviceMac[3], deviceMac[4], deviceMac[5]));
            }

            int onInfoRead(uint16_t, uint16_t, struct ble_gatt_access_ctxt* _ctxt, void*)
            {
                if (_ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
                {
                    return BLE_ATT_ERR_UNLIKELY;
                }
                char text[96] = {};
                const size_t length = formatInfoText(text, sizeof(text));
                if (length == 0 || length >= sizeof(text))
                {
                    return BLE_ATT_ERR_UNLIKELY;
                }
                const int rc = os_mbuf_append(_ctxt->om, text, static_cast<uint16_t>(length));
                return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
            }

            const struct ble_gatt_chr_def kCharacteristics[] = {
                {
                    .uuid = &kCmdUuid.u,
                    .access_cb = onCommandWrite,
                    .arg = nullptr,
                    .descriptors = nullptr,
                    .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                    .min_key_size = 0,
                    .val_handle = nullptr,
                    .cpfd = nullptr,
                },
                {
                    .uuid = &kReplyUuid.u,
                    .access_cb = onNotifyAccess,
                    .arg = nullptr,
                    .descriptors = nullptr,
                    .flags = BLE_GATT_CHR_F_NOTIFY,
                    .min_key_size = 0,
                    .val_handle = &replyValHandle,
                    .cpfd = nullptr,
                },
                {
                    .uuid = &kTelemetryUuid.u,
                    .access_cb = onNotifyAccess,
                    .arg = nullptr,
                    .descriptors = nullptr,
                    .flags = BLE_GATT_CHR_F_NOTIFY,
                    .min_key_size = 0,
                    .val_handle = &telemetryValHandle,
                    .cpfd = nullptr,
                },
                {
                    .uuid = &kInfoUuid.u,
                    .access_cb = onInfoRead,
                    .arg = nullptr,
                    .descriptors = nullptr,
                    .flags = BLE_GATT_CHR_F_READ,
                    .min_key_size = 0,
                    .val_handle = nullptr,
                    .cpfd = nullptr,
                },
                {},
            };

            const struct ble_gatt_svc_def kServices[] = {
                {
                    .type = BLE_GATT_SVC_TYPE_PRIMARY,
                    .uuid = &kServiceUuid.u,
                    .includes = nullptr,
                    .characteristics = kCharacteristics,
                },
                {},
            };

            int onGapEvent(struct ble_gap_event* _event, void*);

            void startAdvertising()
            {
                const int addrResult = ble_hs_util_ensure_addr(0);
                const int typeResult = ble_hs_id_infer_auto(0, &ownAddrType);
                if (addrResult != 0 || typeResult != 0)
                {
                    ESP_LOGE(kTag, "addr setup failed: ensure=%d infer=%d", addrResult, typeResult);
                    return;
                }

                struct ble_hs_adv_fields fields = {};
                fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
                fields.name = reinterpret_cast<const uint8_t*>(deviceName);
                fields.name_len = static_cast<uint8_t>(strlen(deviceName));
                fields.name_is_complete = 1;
                const int fieldsResult = ble_gap_adv_set_fields(&fields);
                if (fieldsResult != 0)
                {
                    ESP_LOGE(kTag, "adv fields failed: %d", fieldsResult);
                    return;
                }

                struct ble_gap_adv_params params = {};
                params.conn_mode = BLE_GAP_CONN_MODE_UND;
                params.disc_mode = BLE_GAP_DISC_MODE_GEN;
                params.itvl_min = BLE_GAP_ADV_ITVL_MS(kAdvIntervalMs);
                params.itvl_max = BLE_GAP_ADV_ITVL_MS(kAdvIntervalMs);
                const int startResult = ble_gap_adv_start(ownAddrType, nullptr, BLE_HS_FOREVER, &params, onGapEvent, nullptr);
                if (startResult != 0)
                {
                    ESP_LOGE(kTag, "adv start failed: %d", startResult);
                    return;
                }
                ESP_LOGI(kTag, "advertising as %s", deviceName);
            }

            int onGapEvent(struct ble_gap_event* _event, void*)
            {
                switch (_event->type)
                {
                case BLE_GAP_EVENT_CONNECT:
                    if (_event->connect.status == 0)
                    {
                        connHandle = _event->connect.conn_handle;
                        mtuValue = kDefaultMtu;
                        replySubscribed = false;
                        telemetrySubscribed = false;
                        ESP_LOGI(kTag, "connected handle=%u", static_cast<unsigned>(connHandle));
                        if (connectionHandler != nullptr)
                        {
                            connectionHandler(true);
                        }
                        ble_gattc_exchange_mtu(connHandle, nullptr, nullptr);
                        struct ble_gap_upd_params params = {};
                        params.itvl_min = kConnIntervalMin;
                        params.itvl_max = kConnIntervalMax;
                        params.latency = 0;
                        params.supervision_timeout = kConnSupervisionTimeout;
                        ble_gap_update_params(connHandle, &params);
                    }
                    else
                    {
                        ESP_LOGW(kTag, "connect failed status=%d", _event->connect.status);
                        startAdvertising();
                    }
                    break;
                case BLE_GAP_EVENT_DISCONNECT:
                    ESP_LOGI(kTag, "disconnected reason=0x%x", static_cast<unsigned>(_event->disconnect.reason));
                    connHandle = BLE_HS_CONN_HANDLE_NONE;
                    mtuValue = kDefaultMtu;
                    replySubscribed = false;
                    telemetrySubscribed = false;
                    if (connectionHandler != nullptr)
                    {
                        connectionHandler(false);
                    }
                    startAdvertising();
                    break;
                case BLE_GAP_EVENT_SUBSCRIBE:
                    ESP_LOGI(kTag, "subscribe handle=%u notify=%u",
                             static_cast<unsigned>(_event->subscribe.attr_handle),
                             static_cast<unsigned>(_event->subscribe.cur_notify));
                    if (_event->subscribe.attr_handle == replyValHandle)
                    {
                        replySubscribed = _event->subscribe.cur_notify != 0;
                    }
                    if (_event->subscribe.attr_handle == telemetryValHandle)
                    {
                        telemetrySubscribed = _event->subscribe.cur_notify != 0;
                    }
                    break;
                case BLE_GAP_EVENT_MTU:
                    mtuValue = static_cast<uint8_t>(_event->mtu.value);
                    ESP_LOGI(kTag, "mtu=%u", static_cast<unsigned>(_event->mtu.value));
                    break;
                case BLE_GAP_EVENT_CONN_UPDATE:
                    ESP_LOGI(kTag, "conn update status=%d", _event->conn_update.status);
                    break;
                case BLE_GAP_EVENT_ADV_COMPLETE:
                    if (connHandle == BLE_HS_CONN_HANDLE_NONE)
                    {
                        startAdvertising();
                    }
                    break;
                default:
                    break;
                }
                return 0;
            }

            void onSync()
            {
                logHeap("host synced");
                startAdvertising();
                logHeap("after adv");
            }

            void onReset(int _reason)
            {
                ESP_LOGW(kTag, "host reset reason=%d", _reason);
            }

            void sendReplyItem(const ReplyItem& _item)
            {
                if (connHandle == BLE_HS_CONN_HANDLE_NONE || !replySubscribed)
                {
                    return;
                }
                const uint16_t chunkMax = (mtuValue > 3) ? static_cast<uint16_t>(mtuValue - 3) : 20;
                uint16_t offset = 0;
                while (offset < _item.length)
                {
                    uint16_t chunk = static_cast<uint16_t>(_item.length - offset);
                    if (chunk > chunkMax)
                    {
                        chunk = chunkMax;
                    }
                    struct os_mbuf* fragment = ble_hs_mbuf_from_flat(_item.text + offset, chunk);
                    if (fragment == nullptr)
                    {
                        break;
                    }
                    const int rc = ble_gatts_notify_custom(connHandle, replyValHandle, fragment);
                    if (rc != 0)
                    {
                        ESP_LOGW(kTag, "notify failed rc=%d", rc);
                        break;
                    }
                    offset = static_cast<uint16_t>(offset + chunk);
                }
            }

            void sendTelemetryItem(const TelemetryItem& _item)
            {
                if (connHandle == BLE_HS_CONN_HANDLE_NONE || !telemetrySubscribed)
                {
                    return;
                }
                struct os_mbuf* fragment = ble_hs_mbuf_from_flat(_item.data, _item.length);
                if (fragment == nullptr)
                {
                    return;
                }
                const int rc = ble_gatts_notify_custom(connHandle, telemetryValHandle, fragment);
                if (rc != 0)
                {
                    ESP_LOGW(kTag, "telemetry notify failed rc=%d", rc);
                }
            }

            void txTask(void*)
            {
                ReplyItem reply = {};
                TelemetryItem telemetry = {};
                while (true)
                {
                    uint32_t bits = 0;
                    xTaskNotifyWait(0, 0xFFFFFFFF, &bits, portMAX_DELAY);
                    if ((bits & kNotifyReplyBit) != 0)
                    {
                        while (xQueueReceive(replyQueue, &reply, 0) == pdTRUE)
                        {
                            sendReplyItem(reply);
                        }
                    }
                    if ((bits & kNotifyTelemetryBit) != 0)
                    {
                        while (xQueueReceive(telemetryQueue, &telemetry, 0) == pdTRUE)
                        {
                            sendTelemetryItem(telemetry);
                        }
                    }
                }
            }

            void hostTask(void*)
            {
                nimble_port_run();
                nimble_port_freertos_deinit();
            }
        }

        const char* name()
        {
            return deviceName;
        }

        void setConnectionHandler(ConnectionHandler _handler)
        {
            connectionHandler = _handler;
        }

        void sendReply(const char* _line)
        {
            enqueueReply(_line);
        }

        size_t formatInfo(char* _buffer, size_t _size)
        {
            return formatInfoText(_buffer, _size);
        }

        void sendTelemetry(const uint8_t* _frame, size_t _length)
        {
            enqueueTelemetry(_frame, _length);
        }

        uint8_t streamHz()
        {
            return streamHzValue;
        }

        bool setStreamHz(uint8_t _hz)
        {
            if (_hz != 0 && (_hz < kStreamHzMin || _hz > kStreamHzMax))
            {
                return false;
            }
            streamHzValue = _hz;
            return true;
        }

        bool begin(LineHandler _onLine)
        {
            lineHandler = _onLine;
            esp_read_mac(deviceMac, ESP_MAC_BT);
            snprintf(deviceName, sizeof(deviceName), "%s%02X%02X%02X", kNamePrefix, deviceMac[3], deviceMac[4], deviceMac[5]);

            replyQueue = xQueueCreateStatic(kReplyQueueDepth, sizeof(ReplyItem), replyQueueBuffer, &replyQueueStorage);
            telemetryQueue = xQueueCreateStatic(kTelemetryQueueDepth, sizeof(TelemetryItem), telemetryQueueBuffer,
                                                &telemetryQueueStorage);
            if (replyQueue == nullptr || telemetryQueue == nullptr ||
                xTaskCreatePinnedToCore(txTask, "bletx", kTxTaskStack, nullptr, kTxTaskPriority, &txTaskHandle, 0) != pdPASS)
            {
                ESP_LOGE(kTag, "tx task unavailable");
                return false;
            }

            logHeap("before init");
            const int initResult = nimble_port_init();
            if (initResult != ESP_OK)
            {
                ESP_LOGE(kTag, "nimble init failed: %d", initResult);
                return false;
            }
            const esp_err_t txDefault = esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, kTxPowerLevel);
            const esp_err_t txAdv = esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, kTxPowerLevel);
            if (txDefault != ESP_OK || txAdv != ESP_OK)
            {
                ESP_LOGW(kTag, "tx power set failed: default=%d adv=%d", txDefault, txAdv);
            }
            ble_hs_cfg.sync_cb = onSync;
            ble_hs_cfg.reset_cb = onReset;
            ble_svc_gap_init();
            ble_svc_gatt_init();
            ble_svc_gap_device_name_set(deviceName);
            ble_store_config_init();

            const int countResult = ble_gatts_count_cfg(kServices);
            const int addResult = ble_gatts_add_svcs(kServices);
            if (countResult != 0 || addResult != 0)
            {
                ESP_LOGE(kTag, "gatt register failed: count=%d add=%d", countResult, addResult);
                return false;
            }

            nimble_port_freertos_init(hostTask);
            logHeap("after init");
            ESP_LOGI(kTag, "start %s mac=%02X:%02X:%02X:%02X:%02X:%02X",
                     deviceName, deviceMac[0], deviceMac[1], deviceMac[2],
                     deviceMac[3], deviceMac[4], deviceMac[5]);
            return true;
        }
    }
}
