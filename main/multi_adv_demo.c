/*
 * Simplified demo: send a single advertisement that mimics a "Wake Controller"
 * manufacturer advertisement used by Nintendo Switch 2 consoles (example).
 *
 * This file intentionally replaces the original multi-adv demo with a minimal
 * example that configures one legacy advertisement instance and broadcasts
 * a manufacturer specific data field (AD type 0xFF). The Bluetooth address
 * bytes are placeholders and should be replaced with the actual controller
 * address (in reverse byte order) when testing with a real device.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "sdkconfig.h"
#include "freertos/semphr.h"

#define LOG_TAG "WAKE_ADV_DEMO"

/* Configure these macros to set the advertiser address and the host address
 * placed in the manufacturer payload. ADV_ADDR_BYTES is used as the advertiser
 * address (6 bytes). HOST_ADDR_BYTES is the host/controller address in human
 * order (AA,BB,...). The code will store the host address in the payload in
 * reverse byte-order as required by the documentation. */
// Example defaults (replace with desired values):
#define ADV_ADDR_BYTES 0xC0, 0x12, 0x34, 0x56, 0x78, 0x9A
#define HOST_ADDR_BYTES 0x5F, 0x11, 0x85, 0xEB, 0xF1, 0x48


#define FUNC_SEND_WAIT_SEM(func, sem) do { \
        esp_err_t __err_rc = (func); \
        if (__err_rc != ESP_OK) { \
            ESP_LOGE(LOG_TAG, "%s, message send fail, error = %d", __func__, __err_rc); \
        } \
        xSemaphoreTake(sem, portMAX_DELAY); \
} while(0);

static SemaphoreHandle_t test_sem = NULL;

/* Use legacy adv params for compatibility. This example uses one instance (0).
 * If you need non-connectable legacy adv (ADV_NONCONN_IND) you can change the
 * `.type` value when the SDK provides the matching macro. For portability we
 * use LEGACY_IND here which is widely supported for demonstrating the
 * manufacturer data layout. */
static esp_ble_gap_ext_adv_params_t wake_adv_params = {
    .type = ESP_BLE_GAP_SET_EXT_ADV_PROP_LEGACY_IND,
    .interval_min = 0x45,
    .interval_max = 0x45,
    .channel_map = ADV_CHNL_ALL,
    .filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
    .primary_phy = ESP_BLE_GAP_PHY_1M,
    .max_skip = 0,
    .secondary_phy = ESP_BLE_GAP_PHY_1M,
    .sid = 0,
    .scan_req_notif = false,
    .own_addr_type = BLE_ADDR_TYPE_RANDOM,
    .tx_power = EXT_ADV_TX_PWR_NO_PREFERENCE,
};

/* Example advertisement payload taken from public research notes.
 * Format: [Flags AD][Manufacturer Specific AD]
 * Manufacturer payload bytes chosen to match the example in the referenced
 * document (Console -> Controller wake advertisement). The 6-byte address
 * here is a placeholder and should be replaced with the target controller
 * address (reverse byte order) when testing. */
static uint8_t wake_adv_data[] = {
    /* Flags: length=2, type=0x01, flags=0x06 (GeneralDiscovery | BrEdrNotSupported) */
    0x02, 0x01, 0x06,
    /* Manufacturer Specific Data AD: len=0x1B (27 = type(1) + payload(26)), type=0xFF */
    0x1B, 0xFF,
    /* Manufacturer payload (26 bytes) - "Wake Console" example */
    0x53, 0x05, 0x01, 0x00, 0x03, 0x7e, 0x05, 0x69, 0x20, 0x00, 0x01, 0x81,
    /* Host address (reverse byte-order) starts here in example: 0x5f 0x11 0x85 0xeb 0xf1 0x48 */
    0x5f, 0x11, 0x85, 0xeb, 0xf1, 0x48,
    /* remaining bytes */
    0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static esp_ble_gap_ext_adv_t ext_adv = {0, 0, 0};

/* Compile-time address arrays built from macros */
static const uint8_t COMPILETIME_ADV_ADDR[6] = { ADV_ADDR_BYTES };
static const uint8_t COMPILETIME_HOST_ADDR[6] = { HOST_ADDR_BYTES };

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_EXT_ADV_SET_RAND_ADDR_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "rand addr set, status %d, instance %u",
                 param->ext_adv_set_rand_addr.status, param->ext_adv_set_rand_addr.instance);
        break;
    case ESP_GAP_BLE_EXT_ADV_SET_PARAMS_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "params set, status %d, instance %u",
                 param->ext_adv_set_params.status, param->ext_adv_set_params.instance);
        break;
    case ESP_GAP_BLE_EXT_ADV_DATA_SET_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "adv data set, status %d, instance %u",
                 param->ext_adv_data_set.status, param->ext_adv_data_set.instance);
        break;
    case ESP_GAP_BLE_EXT_ADV_START_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "adv start, status %d, instance_num %u",
                 param->ext_adv_start.status, param->ext_adv_start.instance_num);
        break;
    default:
        break;
    }
}

void app_main(void)
{
    esp_err_t ret;

    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));
    

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret) {
        ESP_LOGE(LOG_TAG, "%s initialize controller failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret) {
        ESP_LOGE(LOG_TAG, "%s enable controller failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_bluedroid_init();
    if (ret) {
        ESP_LOGE(LOG_TAG, "%s init bluetooth failed: %s", __func__, esp_err_to_name(ret));
        return;
    }
    ret = esp_bluedroid_enable();
    if (ret) {
        ESP_LOGE(LOG_TAG, "%s enable bluetooth failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_ble_gap_register_callback(gap_event_handler);
    if (ret) {
        ESP_LOGE(LOG_TAG, "gap register error, error code = %x", ret);
        return;
    }

    /* create advertiser address for this instance from compile-time macro */
    esp_bd_addr_t adv_addr;
    memcpy(adv_addr, COMPILETIME_ADV_ADDR, 6);

    /* write compile-time host address into payload in reverse order (as documented)
     * host payload offset = 3 (flags) + 2 (len,type) + 12 (manufacturer prefix) = 17 */
    const int host_off = 3 + 2 + 12;
    for (int i = 0; i < 6; ++i) {
        wake_adv_data[host_off + i] = COMPILETIME_HOST_ADDR[5 - i];
    }

    test_sem = xSemaphoreCreateBinary();
    if (test_sem == NULL) {
        ESP_LOGE(LOG_TAG, "failed to create semaphore");
        return;
    }

    /* configure adv params, set random address, and load adv data */
    ESP_LOG_BUFFER_HEX(LOG_TAG, adv_addr, ESP_BD_ADDR_LEN);
    FUNC_SEND_WAIT_SEM(esp_ble_gap_ext_adv_set_params(0, &wake_adv_params), test_sem);
    FUNC_SEND_WAIT_SEM(esp_ble_gap_ext_adv_set_rand_addr(0, adv_addr), test_sem);
    FUNC_SEND_WAIT_SEM(esp_ble_gap_config_ext_adv_data_raw(0, sizeof(wake_adv_data), &wake_adv_data[0]), test_sem);

    /* start the single instance (count = 1) */
    FUNC_SEND_WAIT_SEM(esp_ble_gap_ext_adv_start(1, &ext_adv), test_sem);

    ESP_LOGI(LOG_TAG, "Wake advertisement started (placeholder address in payload).\n"
             "Replace the address bytes in wake_adv_data with the target controller address (reverse byte order) to test actual wake behavior.");

    return;
}
