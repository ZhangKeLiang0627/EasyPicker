#include "picker_ble.h"

#include <cstdio>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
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

            char deviceName[24] = {};
            uint8_t ownAddrType = 0;

            void logHeap(const char* _stage)
            {
                ESP_LOGI(kTag, "%s: internal free=%u largest=%u", _stage,
                         static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                         static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)));
            }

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
                    ESP_LOGI(kTag, "connected status=%d handle=%u", _event->connect.status,
                             static_cast<unsigned>(_event->connect.conn_handle));
                    if (_event->connect.status != 0)
                    {
                        startAdvertising();
                    }
                    break;
                case BLE_GAP_EVENT_DISCONNECT:
                    ESP_LOGI(kTag, "disconnected reason=0x%x", static_cast<unsigned>(_event->disconnect.reason));
                    startAdvertising();
                    break;
                case BLE_GAP_EVENT_ADV_COMPLETE:
                    startAdvertising();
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

        bool begin()
        {
            uint8_t mac[6] = {};
            esp_read_mac(mac, ESP_MAC_BT);
            snprintf(deviceName, sizeof(deviceName), "%s%02X%02X%02X", kNamePrefix, mac[3], mac[4], mac[5]);

            logHeap("before init");
            const int initResult = nimble_port_init();
            if (initResult != ESP_OK)
            {
                ESP_LOGE(kTag, "nimble init failed: %d", initResult);
                return false;
            }
            ble_hs_cfg.sync_cb = onSync;
            ble_hs_cfg.reset_cb = onReset;
            ble_svc_gap_init();
            ble_svc_gatt_init();
            ble_svc_gap_device_name_set(deviceName);
            ble_store_config_init();
            nimble_port_freertos_init(hostTask);
            logHeap("after init");
            ESP_LOGI(kTag, "start %s mac=%02X:%02X:%02X:%02X:%02X:%02X",
                     deviceName, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
            return true;
        }
    }
}
