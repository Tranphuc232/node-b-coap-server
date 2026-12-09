/*
 * NODE B - ESP32-H2 CoAP Relay Server
 *
 * Tinh nang chuan hoa theo THREAD_MESH_ARCHITECTURE_PLAN.md:
 * 1. Nhan lenh CoAP PUT /relay "ON" hoac "OFF" tu Border Router Host (S3).
 * 2. Phim BOOT (GPIO9) nhan giu 3 giay: Xoa sach dataset cu (Reset), bat che do Joiner
 *    chờ ghép nối 60s voi PSKd "R8K4M9".
 * 3. Den LED trang thai (GPIO8):
 *    - Chop tat nhanh 200ms trong 60 giay cho ghep noi.
 *    - Sang dung (ON) khi da ket noi vao mang Thread thanh cong.
 *    - Tat khi chua co mang hoac mat ket noi.
 * 4. SRP Client: Tu dong dang ky va tai dang ky Host "relay-01", Service "_relay._udp:5683".
 * 5. Tu dong luu NVS va tu dong ket noi lai khi khoi dong.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/timers.h"
#include "esp_timer.h"

#include "sdkconfig.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_openthread.h"
#include "esp_openthread_lock.h"
#include "esp_openthread_netif_glue.h"
#include "esp_openthread_types.h"
#include "esp_ot_config.h"
#include "esp_vfs_eventfd.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"

#include "openthread/coap.h"
#include "openthread/dataset.h"
#include "openthread/instance.h"
#include "openthread/ip6.h"
#include "openthread/message.h"
#include "openthread/thread.h"
#include "openthread/link.h"
#include "openthread/thread_ftd.h"
#include "openthread/srp_client.h"
#include "openthread/joiner.h"

#define TAG              "NODE_B_RELAY"
#define RELAY_GPIO       GPIO_NUM_12
#define STATUS_LED_GPIO  GPIO_NUM_10 // Chân cắm LED đơn ngoài (Anode (+) qua trở 220-330R vào GPIO10, Cathode (-) nối GND)
#define PAIR_BUTTON_GPIO GPIO_NUM_11
#define PAIR_HOLD_US     INT64_C(3000000) // Nhấn giữ đúng 3 giây

#define NODE_SRP_NAME    "relay-01"
#define NODE_SRP_TYPE    "_relay._udp"
#define NODE_JOINER_PSKD "DATN2026"
#define NODE_VENDOR_NAME  "PTIT_SmartHome"
#define NODE_VENDOR_MODEL "Relay_1CH"
#define NODE_VENDOR_SW    "v1.0.0"

/* Cau hinh Relay Active-Low */
#define RELAY_LEVEL_ON   0
#define RELAY_LEVEL_OFF  1

typedef enum {
    LED_MODE_FOLLOW_RELAY,
    LED_MODE_BLINK_ACK_3
} led_mode_t;

#define PAIR_EVT_START  (1U << 0)
#define PAIR_EVT_UNPAIR (1U << 1)

static volatile led_mode_t s_led_mode = LED_MODE_FOLLOW_RELAY;
static volatile bool s_relay_state = false;
static QueueHandle_t s_join_result_queue = NULL;
static TaskHandle_t s_pair_task_handle = NULL;
static volatile bool s_pair_restart_requested = false;
static volatile bool s_pair_abort_requested = false;
static otIp6Address s_gateway_addr;
static bool s_has_gateway_addr = false;
static volatile bool s_pairing_in_progress = false;
static volatile bool s_announce_acked = false;
static volatile bool s_announce_pending = false;
static volatile bool s_announce_started = false;
static volatile bool s_announce_in_flight = false;
static volatile bool s_was_attached = false;
static void relay_send_state_report_to_gw(bool is_on, bool confirmable);

/* ========================================================================= */
/*  GPIO Relay & LED                                                         */
/* ========================================================================= */

#define NVS_RELAY_NAMESPACE "relay_store"
#define NVS_RELAY_KEY       "state"

static void relay_save_state_nvs(bool is_on)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_RELAY_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        nvs_set_u8(h, NVS_RELAY_KEY, is_on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
        ESP_LOGI(TAG, "Saved relay state to NVS: %s", is_on ? "ON" : "OFF");
    } else {
        ESP_LOGW(TAG, "Failed to open NVS for saving relay state: %s", esp_err_to_name(err));
    }
}

static bool relay_load_state_nvs(void)
{
    nvs_handle_t h;
    uint8_t val = 0;
    esp_err_t err = nvs_open(NVS_RELAY_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_OK) {
        err = nvs_get_u8(h, NVS_RELAY_KEY, &val);
        nvs_close(h);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Loaded relay state from NVS: %s", val ? "ON" : "OFF");
            return (val != 0);
        }
    }
    ESP_LOGI(TAG, "No relay state in NVS, defaulting to OFF");
    return false;
}

static void gateway_addr_save_nvs(const otIp6Address *addr)
{
    nvs_handle_t h;
    if (nvs_open(NVS_RELAY_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "gw_addr", addr, sizeof(otIp6Address));
        nvs_commit(h);
        nvs_close(h);
        ESP_LOGI(TAG, "Saved Gateway IPv6 address to NVS");
    }
}

static bool gateway_addr_load_nvs(otIp6Address *out_addr)
{
    nvs_handle_t h;
    if (nvs_open(NVS_RELAY_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(otIp6Address);
        esp_err_t err = nvs_get_blob(h, "gw_addr", out_addr, &len);
        nvs_close(h);
        if (err == ESP_OK && len == sizeof(otIp6Address)) {
            ESP_LOGI(TAG, "Loaded Gateway IPv6 address from NVS");
            return true;
        }
    }
    return false;
}

static void gateway_addr_clear_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_RELAY_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, "gw_addr");
        nvs_commit(h);
        nvs_close(h);
    }
    s_has_gateway_addr = false;
    memset(&s_gateway_addr, 0, sizeof(s_gateway_addr));
    ESP_LOGI(TAG, "Cleared cached Gateway IPv6 address from NVS");
}

static void relay_set_state(bool is_on, bool save_nvs)
{
    s_relay_state = is_on;
    gpio_set_level(RELAY_GPIO, is_on ? RELAY_LEVEL_ON : RELAY_LEVEL_OFF);
    if (s_led_mode == LED_MODE_FOLLOW_RELAY) {
        gpio_set_level(STATUS_LED_GPIO, is_on ? 1 : 0);
    }
    ESP_LOGI(TAG, "Relay switched -> %s (GPIO%d = %d)",
             is_on ? "ON" : "OFF", RELAY_GPIO, is_on ? RELAY_LEVEL_ON : RELAY_LEVEL_OFF);
    if (save_nvs) {
        relay_save_state_nvs(is_on);
    }
}

static void relay_gpio_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << RELAY_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    bool saved_state = relay_load_state_nvs();
    relay_set_state(saved_state, false);
    ESP_LOGI(TAG, "Relay GPIO%d initialized (Active-Low) -> Restored state: %s",
             RELAY_GPIO, saved_state ? "ON" : "OFF");
}

static void status_led_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << STATUS_LED_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(STATUS_LED_GPIO, s_relay_state ? 1 : 0);
    ESP_LOGI(TAG, "Single Status LED initialized on GPIO%d (following relay: %s)",
             STATUS_LED_GPIO, s_relay_state ? "ON" : "OFF");
}

static void status_led_task(void *pvParameters)
{
    (void)pvParameters;
    while (1) {
        if (s_led_mode == LED_MODE_BLINK_ACK_3) {
            gpio_set_level(STATUS_LED_GPIO, 0);
            vTaskDelay(pdMS_TO_TICKS(150));
            for (int i = 0; i < 3; i++) {
                gpio_set_level(STATUS_LED_GPIO, 1);
                vTaskDelay(pdMS_TO_TICKS(200));
                gpio_set_level(STATUS_LED_GPIO, 0);
                vTaskDelay(pdMS_TO_TICKS(200));
            }
            s_led_mode = LED_MODE_FOLLOW_RELAY;
            gpio_set_level(STATUS_LED_GPIO, s_relay_state ? 1 : 0);
        } else {
            gpio_set_level(STATUS_LED_GPIO, s_relay_state ? 1 : 0);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

/* ========================================================================= */
/*  CoAP Server - resource /relay                                            */
/* ========================================================================= */

static otCoapResource s_relay_resource;
static otCoapResource s_unpair_resource;

static void unpair_request_handler(void *aContext, otMessage *aMessage,
                                   const otMessageInfo *aMessageInfo)
{
    (void)aContext;
    otInstance *instance = esp_openthread_get_instance();
    if (instance == NULL || aMessageInfo == NULL) return;

    uint16_t offset = otMessageGetOffset(aMessage);
    uint16_t length = otMessageGetLength(aMessage) - offset;
    char requested_id[20] = {0};
    bool id_matches = false;
    if (otCoapMessageGetCode(aMessage) == OT_COAP_CODE_POST && length == 19 &&
        otMessageRead(aMessage, offset, requested_id, length) == length &&
        memcmp(requested_id, "id=", 3) == 0) {
        const otExtAddress *joiner_id = otJoinerGetId(instance);
        if (joiner_id != NULL) {
            char own_id[17];
            snprintf(own_id, sizeof(own_id), "%02x%02x%02x%02x%02x%02x%02x%02x",
                     joiner_id->m8[0], joiner_id->m8[1], joiner_id->m8[2], joiner_id->m8[3],
                     joiner_id->m8[4], joiner_id->m8[5], joiner_id->m8[6], joiner_id->m8[7]);
            id_matches = memcmp(requested_id + 3, own_id, 16) == 0;
        }
    }

    otCoapCode code = id_matches ? OT_COAP_CODE_CHANGED : OT_COAP_CODE_FORBIDDEN;
    otCoapType resp_type = (otCoapMessageGetType(aMessage) == OT_COAP_TYPE_CONFIRMABLE)
                               ? OT_COAP_TYPE_ACKNOWLEDGMENT
                               : OT_COAP_TYPE_NON_CONFIRMABLE;
    otMessage *response = otCoapNewMessage(instance, NULL);
    if (response == NULL) return;
    otError err = otCoapMessageInitResponse(response, aMessage, resp_type, code);
    if (err == OT_ERROR_NONE) err = otCoapSendResponse(instance, response, aMessageInfo);
    if (err != OT_ERROR_NONE) {
        otMessageFree(response);
        return;
    }
    if (!id_matches) {
        ESP_LOGW(TAG, "Rejected /unpair: target Joiner ID does not match this node");
        return;
    }

    ESP_LOGW(TAG, "Received identity-matched /unpair; leaving Thread network");
    s_pair_abort_requested = true;
    if (s_join_result_queue != NULL) {
        otError abort_err = OT_ERROR_ABORT;
        xQueueOverwrite(s_join_result_queue, &abort_err);
    }
    if (s_pair_task_handle != NULL) {
        xTaskNotify(s_pair_task_handle, PAIR_EVT_UNPAIR, eSetBits);
    }
}

static void relay_request_handler(void *aContext, otMessage *aMessage,
                                  const otMessageInfo *aMessageInfo)
{
    otInstance *instance = esp_openthread_get_instance();
    otCoapCode  code     = otCoapMessageGetCode(aMessage);
    otCoapType  type     = otCoapMessageGetType(aMessage);

    // Lưu lại địa chỉ Gateway để gửi báo cáo trực tiếp (lưu cả vào NVS để nhớ sau khi mất điện)
    if (aMessageInfo != NULL) {
        if (!s_has_gateway_addr || memcmp(&s_gateway_addr, &aMessageInfo->mPeerAddr, sizeof(otIp6Address)) != 0) {
            s_gateway_addr = aMessageInfo->mPeerAddr;
            s_has_gateway_addr = true;
            gateway_addr_save_nvs(&s_gateway_addr);
        }
    }

    // GET /relay: Trả về trạng thái hiện tại ("ON" hoặc "OFF")
    if (code == OT_COAP_CODE_GET) {
        ESP_LOGI(TAG, "CoAP GET /relay -> State: %s", s_relay_state ? "ON" : "OFF");

        otMessage *response = otCoapNewMessage(instance, NULL);
        if (response != NULL) {
            otCoapType resp_type = (type == OT_COAP_TYPE_CONFIRMABLE)
                                       ? OT_COAP_TYPE_ACKNOWLEDGMENT
                                       : OT_COAP_TYPE_NON_CONFIRMABLE;

            otError err = otCoapMessageInitResponse(response, aMessage, resp_type, OT_COAP_CODE_CONTENT);
            if (err == OT_ERROR_NONE) {
                err = otCoapMessageSetPayloadMarker(response);
            }
            const char *payload_text = s_relay_state ? "ON" : "OFF";
            if (err == OT_ERROR_NONE) {
                err = otMessageAppend(response, payload_text, (uint16_t)strlen(payload_text));
            }
            if (err == OT_ERROR_NONE) {
                err = otCoapSendResponse(instance, response, aMessageInfo);
            }
            if (err != OT_ERROR_NONE) {
                otMessageFree(response);
            }
        }
        return;
    }

    // PUT / POST /relay: Nhận lệnh điều khiển ("ON", "OFF", "1", "0")
    if (code == OT_COAP_CODE_PUT || code == OT_COAP_CODE_POST) {
        char payload[16] = {0};
        uint16_t offset = otMessageGetOffset(aMessage);
        uint16_t length = otMessageGetLength(aMessage) - offset;
        if (length > 0 && length < sizeof(payload)) {
            otMessageRead(aMessage, offset, payload, length);
            payload[length] = '\0';
        }

        bool target_on = s_relay_state;
        if (strcasecmp(payload, "ON") == 0 || strcmp(payload, "1") == 0) {
            target_on = true;
        } else if (strcasecmp(payload, "OFF") == 0 || strcmp(payload, "0") == 0) {
            target_on = false;
        } else {
            ESP_LOGW(TAG, "Unknown CoAP payload: '%s'", payload);
        }

        relay_set_state(target_on, true);

        otMessage *response = otCoapNewMessage(instance, NULL);
        if (response != NULL) {
            otCoapType resp_type = (type == OT_COAP_TYPE_CONFIRMABLE)
                                       ? OT_COAP_TYPE_ACKNOWLEDGMENT
                                       : OT_COAP_TYPE_NON_CONFIRMABLE;

            otError err = otCoapMessageInitResponse(response, aMessage, resp_type, OT_COAP_CODE_CHANGED);
            if (err == OT_ERROR_NONE) {
                err = otCoapMessageSetPayloadMarker(response);
            }
            const char *resp_text = s_relay_state ? "ON" : "OFF";
            if (err == OT_ERROR_NONE) {
                err = otMessageAppend(response, resp_text, (uint16_t)strlen(resp_text));
            }
            if (err == OT_ERROR_NONE) {
                err = otCoapSendResponse(instance, response, aMessageInfo);
            }
            if (err != OT_ERROR_NONE) {
                otMessageFree(response);
            }
        }
        return;
    }
}

static void coap_server_init(void)
{
    otInstance *instance = esp_openthread_get_instance();
    memset(&s_relay_resource, 0, sizeof(s_relay_resource));
    s_relay_resource.mUriPath = "relay";
    s_relay_resource.mHandler = relay_request_handler;
    otCoapAddResource(instance, &s_relay_resource);

    memset(&s_unpair_resource, 0, sizeof(s_unpair_resource));
    s_unpair_resource.mUriPath = "unpair";
    s_unpair_resource.mHandler = unpair_request_handler;
    otCoapAddResource(instance, &s_unpair_resource);

    otCoapStart(instance, OT_DEFAULT_COAP_PORT);
    ESP_LOGI(TAG, "CoAP server started on port %d, URIs: /relay, /unpair", OT_DEFAULT_COAP_PORT);
}

/* ========================================================================= */
/*  SRP Client Registration (Dynamic Re-registration on network state change)*/
/* ========================================================================= */

static otIp6Address s_node_srp_ipv6;
static otSrpClientService s_node_srp_service = {
    .mName         = NODE_SRP_TYPE,
    .mInstanceName = NODE_SRP_NAME,
    .mPort         = 5683,
};

static otError node_srp_register_locked(otInstance *instance)
{
    const otSrpClientHostInfo *host = otSrpClientGetHostInfo(instance);
    otError err = OT_ERROR_NONE;
    if (host == NULL || host->mName == NULL || strcmp(host->mName, NODE_SRP_NAME) != 0) {
        err = otSrpClientSetHostName(instance, NODE_SRP_NAME);
    }
    if (err != OT_ERROR_NONE && err != OT_ERROR_ALREADY) {
        ESP_LOGE(TAG, "SRP SetHostName failed: %d", (int)err);
        return err;
    }
    s_node_srp_ipv6 = *otThreadGetMeshLocalEid(instance);
    err = otSrpClientSetHostAddresses(instance, &s_node_srp_ipv6, 1);
    if (err != OT_ERROR_NONE) {
        ESP_LOGE(TAG, "SRP SetHostAddresses failed: %d", (int)err);
        return err;
    }
    err = otSrpClientAddService(instance, &s_node_srp_service);
    if (err != OT_ERROR_NONE && err != OT_ERROR_ALREADY) {
        ESP_LOGE(TAG, "SRP AddService failed: %d", (int)err);
        return err;
    }
    otSrpClientSetLeaseInterval(instance, 30);
    otSrpClientSetKeyLeaseInterval(instance, 45);
    otSrpClientEnableAutoStartMode(instance, NULL, NULL);
    ESP_LOGI(TAG, "SRP client registered: %s (%s) port %d", NODE_SRP_NAME, NODE_SRP_TYPE, 5683);
    return OT_ERROR_NONE;
}

static bool relay_get_gateway_ip(otInstance *instance, otIp6Address *out_addr);

static void relay_announce_task(void *pvParameters)
{
    (void)pvParameters;
    for (int i = 0; !s_announce_acked && (i < 6 || (s_announce_pending && i < 30)); i++) {
        if (!s_was_attached || s_pairing_in_progress) break;
        if (i == 0) {
            vTaskDelay(pdMS_TO_TICKS(150));
            for (int wait_srp = 0; wait_srp < 2 && !s_pairing_in_progress && s_was_attached; wait_srp++) {
                bool has_gw = false;
                if (esp_openthread_lock_acquire(pdMS_TO_TICKS(100))) {
                    otInstance *inst = esp_openthread_get_instance();
                    otIp6Address tmp_gw;
                    has_gw = (inst != NULL && relay_get_gateway_ip(inst, &tmp_gw));
                    esp_openthread_lock_release();
                }
                if (has_gw) break;
                vTaskDelay(pdMS_TO_TICKS(120));
            }
        } else {
            int waited_ms = 0;
            while (s_announce_in_flight && !s_announce_acked && waited_ms < 5000) {
                if (!s_was_attached || s_pairing_in_progress) break;
                vTaskDelay(pdMS_TO_TICKS(120));
                waited_ms += 120;
            }
            int interval_ms = (i <= 2 && !s_announce_pending) ? 800 : (s_announce_pending ? 1800 : 2200);
            for (int w = 0; w < interval_ms && !s_announce_acked; w += 200) {
                if (!s_was_attached || s_pairing_in_progress) break;
                vTaskDelay(pdMS_TO_TICKS(200));
            }
        }
        if (s_announce_acked || !s_was_attached || s_pairing_in_progress) break;
        if (esp_openthread_lock_acquire(pdMS_TO_TICKS(200))) {
            otInstance *inst = esp_openthread_get_instance();
            bool attached = (inst != NULL && otThreadGetDeviceRole(inst) >= OT_DEVICE_ROLE_CHILD);
            esp_openthread_lock_release();
            if (attached) {
                ESP_LOGI(TAG, ">>> Sending Relay Boot/Pair Announcement (#%d, pending=%d) <<<",
                         i + 1, (int)s_announce_pending);
                relay_send_state_report_to_gw(s_relay_state, true);
            }
        }
    }
    s_announce_started = false;
    vTaskDelete(NULL);
}

static void ot_state_changed_cb(otChangedFlags aFlags, void *aContext)
{
    (void)aContext;
    if (aFlags & (OT_CHANGED_THREAD_ROLE | OT_CHANGED_THREAD_NETDATA |
                  OT_CHANGED_THREAD_PARTITION_ID)) {
        otInstance *instance = esp_openthread_get_instance();
        if (instance != NULL) {
            otDeviceRole role = otThreadGetDeviceRole(instance);
                ESP_LOGI(TAG, "Thread Role / NetData Changed -> %s (flags=0x%08lx)", otThreadDeviceRoleToString(role), (unsigned long)aFlags);
            if ((aFlags & (OT_CHANGED_THREAD_ROLE | OT_CHANGED_THREAD_PARTITION_ID)) &&
                role >= OT_DEVICE_ROLE_CHILD) {
                const otExtAddress *addr = otLinkGetExtendedAddress(instance);
                ESP_LOGI(TAG, "[THREAD_TOPOLOGY] ext_addr=%02x%02x%02x%02x%02x%02x%02x%02x partition=0x%08lx role=%s",
                         addr->m8[0], addr->m8[1], addr->m8[2], addr->m8[3],
                         addr->m8[4], addr->m8[5], addr->m8[6], addr->m8[7],
                         (unsigned long)otThreadGetPartitionId(instance), otThreadDeviceRoleToString(role));
            }
            if (role == OT_DEVICE_ROLE_CHILD || role == OT_DEVICE_ROLE_ROUTER || role == OT_DEVICE_ROLE_LEADER) {
                node_srp_register_locked(instance);
                if (!s_pairing_in_progress && !s_was_attached && !s_announce_started) {
                    s_was_attached = true;
                    s_announce_started = true;
                    s_announce_acked = false;
                    s_announce_pending = false;
                    s_announce_in_flight = false;
                    if (xTaskCreate(relay_announce_task, "rel_ann", 3072, NULL, 3, NULL) != pdPASS) {
                        s_announce_started = false;
                    }
                } else if (!s_pairing_in_progress) {
                    s_was_attached = true;
                }
            } else if (role == OT_DEVICE_ROLE_DETACHED || role == OT_DEVICE_ROLE_DISABLED) {
                s_was_attached = false;
                s_announce_started = false;
                s_announce_acked = false;
                s_announce_pending = false;
                s_announce_in_flight = false;
            }
        }
    }
}

/* ========================================================================= */
/*  Pair Button (BOOT GPIO9): Short Press Toggle Relay & Long Press 3s Pair  */
/* ========================================================================= */

static bool relay_get_gateway_ip(otInstance *instance, otIp6Address *out_addr)
{
    // Ưu tiên 1: Lấy địa chỉ SRP Server từ Thread Network Data (Border Router Gateway là SRP Server)
    const otSockAddr *srp_srv = otSrpClientGetServerAddress(instance);
    if (srp_srv != NULL && !otIp6IsAddressUnspecified(&srp_srv->mAddress)) {
        *out_addr = srp_srv->mAddress;
        return true;
    }
    // Ưu tiên 2: Sử dụng địa chỉ Mesh-Local EID của Gateway đã học được qua CoAP hoặc tải từ NVS
    if (s_has_gateway_addr && !otIp6IsAddressUnspecified(&s_gateway_addr)) {
        *out_addr = s_gateway_addr;
        return true;
    }
    return false;
}

static void relay_report_resp_cb(void *aContext, otMessage *aMessage,
                                 const otMessageInfo *aMessageInfo, otError aResult)
{
    (void)aContext;
    s_announce_in_flight = false;
    if (aResult != OT_ERROR_NONE || aMessage == NULL ||
        otCoapMessageGetCode(aMessage) != OT_COAP_CODE_CHANGED) return;
    char status[16] = {0};
    uint16_t offset = otMessageGetOffset(aMessage);
    uint16_t length = otMessageGetLength(aMessage) - offset;
    if (length == 0 || length >= sizeof(status)) return;
    if (otMessageRead(aMessage, offset, status, length) != length) return;
    if (strcmp(status, "accepted") == 0) {
        s_announce_acked = true;
        s_announce_pending = false;
        if (aMessageInfo != NULL && !otIp6IsAddressUnspecified(&aMessageInfo->mPeerAddr)) {
            if (!s_has_gateway_addr || memcmp(&s_gateway_addr, &aMessageInfo->mPeerAddr, sizeof(otIp6Address)) != 0) {
                s_gateway_addr = aMessageInfo->mPeerAddr;
                s_has_gateway_addr = true;
                gateway_addr_save_nvs(&s_gateway_addr);
            }
        }
    } else if (strcmp(status, "pending") == 0) {
        s_announce_pending = true;
    } else if (strcmp(status, "rejected") == 0) {
        s_announce_pending = false;
    }
}

static void relay_send_state_report_to_gw(bool is_on, bool confirmable)
{
    if (s_pairing_in_progress) {
        return;
    }
    if (!esp_openthread_lock_acquire(pdMS_TO_TICKS(150))) {
        return;
    }
    otInstance *instance = esp_openthread_get_instance();
    if (instance == NULL ||
        !otDatasetIsCommissioned(instance) ||
        otThreadGetDeviceRole(instance) < OT_DEVICE_ROLE_CHILD) {
        esp_openthread_lock_release();
        return;
    }

    otMessageInfo msg_info = {0};
    msg_info.mPeerPort = 5683;

    otIp6Address gw_addr;
    bool is_unicast = relay_get_gateway_ip(instance, &gw_addr);
    if (is_unicast) {
        msg_info.mPeerAddr = gw_addr;
    } else {
        // Fallback: Realm-Local All-Routers Multicast ff03::2 (bắt buộc NON per RFC 7252)
        otIp6AddressFromString("ff03::2", &msg_info.mPeerAddr);
    }

    bool use_con = confirmable && is_unicast;

    otMessage *msg = otCoapNewMessage(instance, NULL);
    if (msg != NULL) {
        otCoapMessageInit(msg,
                          use_con ? OT_COAP_TYPE_CONFIRMABLE : OT_COAP_TYPE_NON_CONFIRMABLE,
                          OT_COAP_CODE_POST);
        otCoapMessageGenerateToken(msg, OT_COAP_DEFAULT_TOKEN_LENGTH);
        otCoapMessageAppendUriPathOptions(msg, "report");
        otCoapMessageSetPayloadMarker(msg);
        char payload[64];
        snprintf(payload, sizeof(payload), "relay:%d", is_on ? 1 : 0);
        const otExtAddress *joiner_id = otJoinerGetId(instance);
        if (joiner_id != NULL) {
            size_t used = strlen(payload);
            snprintf(payload + used, sizeof(payload) - used,
                     "|id=%02x%02x%02x%02x%02x%02x%02x%02x",
                     joiner_id->m8[0], joiner_id->m8[1], joiner_id->m8[2], joiner_id->m8[3],
                     joiner_id->m8[4], joiner_id->m8[5], joiner_id->m8[6], joiner_id->m8[7]);
        }
        otMessageAppend(msg, payload, (uint16_t)strlen(payload));

        otError err;
        if (use_con) {
            otCoapTxParameters tx_params = {
                .mAckTimeout                 = 2000,
                .mAckRandomFactorNumerator   = 3,
                .mAckRandomFactorDenominator = 2,
                .mMaxRetransmit              = 2,
            };
            err = otCoapSendRequestWithParameters(instance, msg, &msg_info,
                                                  relay_report_resp_cb, NULL, &tx_params);
            if (err == OT_ERROR_NONE) {
                s_announce_in_flight = true;
            }
        } else {
            err = otCoapSendRequest(instance, msg, &msg_info, NULL, NULL);
        }

        if (err != OT_ERROR_NONE) {
            otMessageFree(msg);
            ESP_LOGW(TAG, "otCoapSendRequest report failed: %d", (int)err);
        } else {
            ESP_LOGI(TAG, "Reported relay state -> Gateway: %s (%s)", payload, use_con ? "CON" : "NON");
        }
    }
    esp_openthread_lock_release();
}

static void pair_join_callback(otError result, void *context)
{
    (void)context;
    if (s_join_result_queue != NULL) {
        xQueueOverwrite(s_join_result_queue, &result);
    }
}

static bool pair_check_restart_requested(int64_t *start_ms, uint32_t *attempt)
{
    if (!s_pair_restart_requested) {
        return false;
    }
    s_pair_restart_requested = false;
    *start_ms = esp_timer_get_time() / 1000;
    *attempt = 0;
    s_led_mode = LED_MODE_BLINK_ACK_3;
    return true;
}

static volatile uint32_t s_leave_request_seq = 0;
static volatile uint32_t s_leave_ack_seq = 0;

static void local_leave_response(void *context, otMessage *message,
                                 const otMessageInfo *info, otError result)
{
    (void)info;
    if (result == OT_ERROR_NONE && message != NULL &&
        otCoapMessageGetCode(message) == OT_COAP_CODE_CHANGED) {
        s_leave_ack_seq = (uint32_t)(uintptr_t)context;
    }
}

static void relay_notify_local_leave(void)
{
    if (!esp_openthread_lock_acquire(pdMS_TO_TICKS(150))) return;
    otInstance *instance = esp_openthread_get_instance();
    otIp6Address gateway_addr;
    if (instance == NULL || otThreadGetDeviceRole(instance) < OT_DEVICE_ROLE_CHILD) {
        esp_openthread_lock_release();
        return;
    }
    // Chủ động gỡ Host + Key-Lease trên SRP Server trước khi xóa khóa ECDSA trong NVS, tránh Name Conflict Error 6
    otSrpClientRemoveHostAndServices(instance, true, true);
    if (!relay_get_gateway_ip(instance, &gateway_addr)) {
        esp_openthread_lock_release();
        vTaskDelay(pdMS_TO_TICKS(150));
        return;
    }
    const otExtAddress *joiner_id = otJoinerGetId(instance);
    otMessage *message = otCoapNewMessage(instance, NULL);
    otError error = OT_ERROR_NO_BUFS;
    uint32_t seq = ++s_leave_request_seq;
    s_leave_ack_seq = 0;
    if (message != NULL && joiner_id != NULL) {
        char payload[40];
        snprintf(payload, sizeof(payload), "relay:leave|id=%02x%02x%02x%02x%02x%02x%02x%02x",
                 joiner_id->m8[0], joiner_id->m8[1], joiner_id->m8[2], joiner_id->m8[3],
                 joiner_id->m8[4], joiner_id->m8[5], joiner_id->m8[6], joiner_id->m8[7]);
        otCoapMessageInit(message, OT_COAP_TYPE_CONFIRMABLE, OT_COAP_CODE_POST);
        otCoapMessageGenerateToken(message, OT_COAP_DEFAULT_TOKEN_LENGTH);
        otCoapMessageAppendUriPathOptions(message, "report");
        otCoapMessageSetPayloadMarker(message);
        otMessageAppend(message, payload, strlen(payload));
        otMessageInfo info = {0};
        info.mPeerAddr = gateway_addr;
        info.mPeerPort = OT_DEFAULT_COAP_PORT;
        error = otCoapSendRequest(instance, message, &info, local_leave_response,
                                  (void *)(uintptr_t)seq);
    }
    if (error != OT_ERROR_NONE && message != NULL) otMessageFree(message);
    esp_openthread_lock_release();
    if (error != OT_ERROR_NONE) return;
    for (int i = 0; i < 40 && s_leave_ack_seq != seq; i++) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    ESP_LOGI(TAG, "Local leave notice to Gateway acknowledged=%d", s_leave_ack_seq == seq);
}

static void pair_reset_and_join(void)
{
    if (s_pairing_in_progress) {
        return;
    }
    relay_notify_local_leave();
    s_pairing_in_progress = true;
    s_pair_restart_requested = false;
    s_pair_abort_requested = false;

    ESP_LOGI(TAG, "=======================================================");
    ESP_LOGI(TAG, ">>> BOOT 3s: RESET THREAD DATASET & STARTING JOINER <<<");
    ESP_LOGI(TAG, ">>> PSKd: '%s' | Device: '%s' | Timeout: 60s      <<<", NODE_JOINER_PSKD, NODE_SRP_NAME);
    ESP_LOGI(TAG, "=======================================================");

    if (!esp_openthread_lock_acquire(portMAX_DELAY)) {
        s_pairing_in_progress = false;
        return;
    }
    otInstance *instance = esp_openthread_get_instance();
    if (instance == NULL) {
        esp_openthread_lock_release();
        s_pairing_in_progress = false;
        return;
    }

    // 1. Ngắt mạng Thread, xóa SRP và dataset cũ khỏi NVS
    otJoinerStop(instance);
    otSrpClientDisableAutoStartMode(instance);
    otSrpClientClearHostAndServices(instance);
    otThreadSetEnabled(instance, false);
    otIp6SetEnabled(instance, false);
    otInstanceErasePersistentInfo(instance);

    // 2. Bật IPv6
    otIp6SetEnabled(instance, true);
    esp_openthread_lock_release();

    gateway_addr_clear_nvs();
    s_was_attached = false;
    s_announce_started = false;
    s_announce_in_flight = false;
    s_announce_acked = false;
    s_announce_pending = false;

    // 3. Nháy nhanh 200ms 3 lần báo OK đã vào chế độ vào mạng, sau đó tự quay lại hiển thị theo trạng thái relay
    s_led_mode = LED_MODE_BLINK_ACK_3;

    // 4. Vòng lặp Joiner liên tục trong toàn bộ cửa sổ 60 giây (tự động thử lại nếu Commissioner chưa mở)
    int64_t start_ms = esp_timer_get_time() / 1000;
    bool join_success = false;
    uint32_t attempt = 0;

    while ((esp_timer_get_time() / 1000 - start_ms) < 60000) {
        if (s_pair_abort_requested) {
            break;
        }
        if (pair_check_restart_requested(&start_ms, &attempt)) {
            continue;
        }

        attempt++;
        if (s_join_result_queue != NULL) {
            xQueueReset(s_join_result_queue);
        }

        if (!esp_openthread_lock_acquire(portMAX_DELAY)) {
            break;
        }
        otJoinerStop(instance);
        otError err = otJoinerStart(instance, NODE_JOINER_PSKD, NULL,
                                    NODE_VENDOR_NAME, NODE_VENDOR_MODEL, NODE_VENDOR_SW,
                                    NULL, pair_join_callback, NULL);
        esp_openthread_lock_release();

        if (err != OT_ERROR_NONE && err != OT_ERROR_BUSY) {
            ESP_LOGE(TAG, "otJoinerStart failed: %d", (int)err);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        ESP_LOGI(TAG, "Joiner scan attempt #%lu started (elapsed: %lld s / 60s)...",
                 (unsigned long)attempt, (esp_timer_get_time() / 1000 - start_ms) / 1000);

        otError join_result = OT_ERROR_GENERIC;
        // Let OpenThread try every discovered Joiner Router before restarting.
        int64_t remaining_ms = 60000 - (esp_timer_get_time() / 1000 - start_ms);
        BaseType_t recv = (remaining_ms > 0)
            ? xQueueReceive(s_join_result_queue, &join_result, pdMS_TO_TICKS((uint32_t)remaining_ms))
            : pdFALSE;

        if (s_pair_abort_requested) {
            break;
        }
        if (pair_check_restart_requested(&start_ms, &attempt)) {
            continue;
        }

        if (recv == pdTRUE && join_result == OT_ERROR_NONE) {
            join_success = true;
            ESP_LOGI(TAG, ">>> JOINER SUCCESS on attempt #%lu! <<<", (unsigned long)attempt);
            break;
        }

        if (recv != pdTRUE) {
            ESP_LOGW(TAG, "Joiner window expired while waiting for OpenThread result");
            break;
        }

        ESP_LOGI(TAG, "Joiner scan attempt #%lu ended with result=%d (recv=%d). Retrying within 60s window...",
                 (unsigned long)attempt, (int)join_result, (int)recv);

        vTaskDelay(pdMS_TO_TICKS(500));
    }

    if (join_success && !s_pair_abort_requested) {
        ESP_LOGI(TAG, ">>> PAIR SUCCESS! Joined Thread network. Enabling Thread... <<<");
        // Hạ cờ s_pairing_in_progress TRƯỚC khi bật Thread để ot_state_changed_cb chắc chắn khởi chạy relay_announce_task ngay lập tức!
        s_pairing_in_progress = false;
        if (esp_openthread_lock_acquire(portMAX_DELAY)) {
            otThreadSetEnabled(instance, true);
            esp_openthread_lock_release();
        }
    } else {
        ESP_LOGW(TAG, ">>> PAIR TIMEOUT/ABORTED: no Commissioner joined <<<");
        if (esp_openthread_lock_acquire(portMAX_DELAY)) {
            otJoinerStop(instance);
            esp_openthread_lock_release();
        }
        s_pairing_in_progress = false;
    }
    if (s_pair_restart_requested && !s_pair_abort_requested) {
        s_pair_restart_requested = false;
        if (s_pair_task_handle != NULL) {
            xTaskNotify(s_pair_task_handle, PAIR_EVT_START, eSetBits);
        }
    }
}

static void pair_unpair_clean(void)
{
    if (esp_openthread_lock_acquire(pdMS_TO_TICKS(150))) {
        otInstance *instance = esp_openthread_get_instance();
        if (instance != NULL && otThreadGetDeviceRole(instance) >= OT_DEVICE_ROLE_CHILD) {
            otSrpClientRemoveHostAndServices(instance, true, true);
        }
        esp_openthread_lock_release();
    }
    // Chờ gói CoAP ACK + SRP Remove truyền xong qua radio trước khi tắt Thread
    vTaskDelay(pdMS_TO_TICKS(300));

    if (esp_openthread_lock_acquire(portMAX_DELAY)) {
        otInstance *instance = esp_openthread_get_instance();
        if (instance != NULL) {
            otJoinerStop(instance);
            otSrpClientDisableAutoStartMode(instance);
            otSrpClientClearHostAndServices(instance);
            otThreadSetEnabled(instance, false);
            otIp6SetEnabled(instance, false);
            otInstanceErasePersistentInfo(instance);
        }
        esp_openthread_lock_release();
    }

    gateway_addr_clear_nvs();
    s_was_attached = false;
    s_announce_started = false;
    s_announce_in_flight = false;
    s_announce_acked = false;
    s_announce_pending = false;
    s_pair_abort_requested = false;
    s_pair_restart_requested = false;
    ESP_LOGW(TAG, ">>> CLEAN UNPAIR COMPLETE: Thread dataset erased without reboot (relay kept %s) <<<",
             s_relay_state ? "ON" : "OFF");
}

static void pair_worker_task(void *arg)
{
    (void)arg;
    uint32_t bits = 0;
    for (;;) {
        if (xTaskNotifyWait(0, 0xFFFFFFFF, &bits, portMAX_DELAY) == pdTRUE) {
            if (bits & PAIR_EVT_UNPAIR) {
                pair_unpair_clean();
            } else if ((bits & PAIR_EVT_START) && !(bits & PAIR_EVT_UNPAIR)) {
                pair_reset_and_join();
            }
        }
    }
}

static void pair_button_task(void *arg)
{
    (void)arg;
    int64_t press_start_us = -1;
    bool long_pressed = false;

    for (;;) {
        if (gpio_get_level(PAIR_BUTTON_GPIO) == 0) {
            int64_t now = esp_timer_get_time();
            if (press_start_us < 0) {
                press_start_us = now;
            } else if (!long_pressed && (now - press_start_us >= PAIR_HOLD_US)) {
                long_pressed = true;
                if (s_pairing_in_progress) {
                    s_pair_restart_requested = true;
                    if (s_join_result_queue != NULL) {
                        otError abort_err = OT_ERROR_ABORT;
                        xQueueOverwrite(s_join_result_queue, &abort_err);
                    }
                } else if (s_pair_task_handle != NULL) {
                    xTaskNotify(s_pair_task_handle, PAIR_EVT_START, eSetBits);
                }
            }
        } else {
            if (press_start_us >= 0 && !long_pressed) {
                int64_t duration_ms = (esp_timer_get_time() - press_start_us) / 1000;
                if (duration_ms >= 30 && duration_ms < 2000) {
                    // Nhấn nhả dưới 2s -> Đảo trạng thái Relay tại chỗ, lưu NVS & gửi báo cáo về Gateway
                    relay_set_state(!s_relay_state, true);
                    ESP_LOGI(TAG, "Local BOOT button pressed (%lld ms) -> Relay switched to %s (GPIO%d = %d)",
                             duration_ms, s_relay_state ? "ON" : "OFF", RELAY_GPIO, s_relay_state ? RELAY_LEVEL_ON : RELAY_LEVEL_OFF);
                    if (s_was_attached && !s_pairing_in_progress) {
                        relay_send_state_report_to_gw(s_relay_state, true);
                    }
                }
            }
            press_start_us = -1;
            long_pressed = false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void pair_button_start(void)
{
    s_join_result_queue = xQueueCreate(1, sizeof(otError));
    const gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << PAIR_BUTTON_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    xTaskCreate(pair_worker_task, "pair_worker", 4096, NULL, 4, &s_pair_task_handle);
    xTaskCreate(pair_button_task, "pair_btn", 4096, NULL, 4, NULL);
}

/* ========================================================================= */
/*  OpenThread Task Worker & Netif                                           */
/* ========================================================================= */

static esp_netif_t *init_openthread_netif(const esp_openthread_platform_config_t *config)
{
    esp_netif_config_t cfg = ESP_NETIF_DEFAULT_OPENTHREAD();
    esp_netif_t *netif = esp_netif_new(&cfg);
    assert(netif != NULL);
    ESP_ERROR_CHECK(esp_netif_attach(netif, esp_openthread_netif_glue_init(config)));
    return netif;
}

static void relay_heartbeat_task(void *pvParameters)
{
    (void)pvParameters;
    vTaskDelay(pdMS_TO_TICKS(2000));
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(30000));
        if (esp_openthread_lock_acquire(pdMS_TO_TICKS(200))) {
            otInstance *instance = esp_openthread_get_instance();
            bool attached = (instance != NULL && otThreadGetDeviceRole(instance) >= OT_DEVICE_ROLE_CHILD);
            esp_openthread_lock_release();
            if (attached) {
                relay_send_state_report_to_gw(s_relay_state, true);
            }
        }
    }
}

static void ot_task_worker(void *aContext)
{
    esp_openthread_platform_config_t config = {
        .radio_config = ESP_OPENTHREAD_DEFAULT_RADIO_CONFIG(),
        .host_config  = ESP_OPENTHREAD_DEFAULT_HOST_CONFIG(),
        .port_config  = ESP_OPENTHREAD_DEFAULT_PORT_CONFIG(),
    };

    ESP_ERROR_CHECK(esp_openthread_init(&config));

    esp_netif_t *openthread_netif = init_openthread_netif(&config);
    esp_netif_set_default_netif(openthread_netif);

    esp_openthread_lock_acquire(portMAX_DELAY);
    otInstance *instance = esp_openthread_get_instance();
    coap_server_init();
    otThreadSetLocalLeaderWeight(instance, 0); // Không bao giờ tự phong Leader gây chia cắt phân vùng (Partition Split)
    otSetStateChangedCallback(instance, ot_state_changed_cb, NULL);

    if (otDatasetIsCommissioned(instance)) {
        ESP_LOGI(TAG, "Saved Thread network found in NVS -> Auto-reconnecting...");
        otIp6SetEnabled(instance, true);
        otThreadSetEnabled(instance, true);
    } else {
        ESP_LOGW(TAG, "No Thread network in NVS -> Hold BOOT for 3s to Pair with Gateway.");
    }
    esp_openthread_lock_release();

    pair_button_start();
    xTaskCreate(relay_heartbeat_task, "relay_hb", 3072, NULL, 2, NULL);

    ESP_LOGI(TAG, "=================================================");
    ESP_LOGI(TAG, "  NODE B (Relay) READY!");
    ESP_LOGI(TAG, "  Relay GPIO: %d | LED GPIO: %d | BOOT: %d", RELAY_GPIO, STATUS_LED_GPIO, PAIR_BUTTON_GPIO);
    ESP_LOGI(TAG, "  PSKd: %s | SRP Host: %s", NODE_JOINER_PSKD, NODE_SRP_NAME);
    ESP_LOGI(TAG, "=================================================");

    // Run OpenThread main loop (blocks indefinitely)
    esp_openthread_launch_mainloop();

    // Clean up if it ever exits
    esp_openthread_netif_glue_deinit();
    esp_netif_destroy(openthread_netif);
    vTaskDelete(NULL);
}

/* ========================================================================= */
/*  app_main                                                                 */
/* ========================================================================= */

void app_main(void)
{
    esp_vfs_eventfd_config_t eventfd_config = {
        .max_fds = 3,
    };

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_vfs_eventfd_register(&eventfd_config));

    relay_gpio_init();
    s_has_gateway_addr = gateway_addr_load_nvs(&s_gateway_addr);
    status_led_init();
    xTaskCreate(status_led_task, "status_led", 2048, NULL, 2, NULL);

    xTaskCreate(ot_task_worker, "ot_worker", 10240, NULL, 5, NULL);
}
