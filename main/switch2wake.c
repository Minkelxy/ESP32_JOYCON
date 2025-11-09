/*
 * Simplified demo: send a single advertisement that mimics a "Wake Controller"
 * manufacturer advertisement used by Nintendo Switch consoles.
 *
 * This demo uses one legacy advertising instance (instance 0) with a fixed
 * random address and manufacturer-specific data.
 *
 * Compatible with ESP-IDF v5.5.1.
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
#include "driver/gpio.h"

#define LOG_TAG "WAKE_ADV_DEMO"

// ================== 配置区域 ==================
// 广播使用的随机地址（6字节）
// #define ADV_ADDR_BYTES 0xC0, 0x12, 0x34, 0x56, 0x78, 0x9A
#define ADV_ADDR_BYTES 0x78, 0x81, 0x8c, 0x06, 0x9a, 0xc4
// #define ADV_ADDR_BYTES 0xF8, 0x81, 0x8c, 0x06, 0x9a, 0xc4
// 主机地址（用于 payload，人类可读顺序，代码会自动反转）
#define HOST_ADDR_BYTES 0x78, 0x81, 0x8C, 0x16, 0x60, 0x6D

// 按钮配置（请使用安全 GPIO，避免 6-11）
#define TRIGGER_PIN          GPIO_NUM_9
#define TRIGGER_ACTIVE_LEVEL 0  // 低电平有效（按钮接地）

// ================== 宏定义 ==================
#define IS_BUTTON_PRESSED() (gpio_get_level(TRIGGER_PIN) == TRIGGER_ACTIVE_LEVEL)

#define FUNC_SEND_WAIT_SEM(func, sem) do { \
    esp_err_t __err_rc = (func); \
    if (__err_rc != ESP_OK) { \
        ESP_LOGE(LOG_TAG, "%s: %s failed, error = 0x%x", __func__, #func, __err_rc); \
    } \
    if (xSemaphoreTake(sem, pdMS_TO_TICKS(5000)) != pdTRUE) { \
        ESP_LOGE(LOG_TAG, "Timeout waiting for %s", #func); \
    } \
} while(0);

// ================== 全局变量 ==================
static SemaphoreHandle_t test_sem = NULL;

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

// 广播数据：Flags + Manufacturer Specific Data (26 bytes payload)
static uint8_t wake_adv_data[] = {
    // Flags (0x02, 0x01, 0x06)
    0x02, 0x01, 0x06,
    // Manufacturer Specific Data: length=27 (0x1B), type=0xFF
    0x1B, 0xFF,
    // Payload (26 bytes)
    0x53, 0x05, 0x01, 0x00, 0x03, 0x7e, 0x05, 0x66, 0x20, 0x00, 0x01, 0x81,
    // Host address (6 bytes, will be filled at runtime in reverse order)
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    // Remaining bytes
    0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

// 广播实例配置（用于 start）
static esp_ble_gap_ext_adv_t ext_adv_config = {
    .instance = 0,
    .duration = 0,          // 0 = no timeout (we stop manually)
};

// 编译时常量地址
static const uint8_t COMPILETIME_ADV_ADDR[6] = { ADV_ADDR_BYTES };
static const uint8_t COMPILETIME_HOST_ADDR[6] = { HOST_ADDR_BYTES };

// ================== 按钮初始化 ==================
static esp_err_t button_init(gpio_num_t pin, int active_level)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = (active_level == 0) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = (active_level == 0) ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&cfg);
}

// ================== GAP 事件回调 ==================
static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_EXT_ADV_SET_RAND_ADDR_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "Rand addr set, status %d", param->ext_adv_set_rand_addr.status);
        break;
    case ESP_GAP_BLE_EXT_ADV_SET_PARAMS_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "Params set, status %d", param->ext_adv_set_params.status);
        break;
    case ESP_GAP_BLE_EXT_ADV_DATA_SET_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "Adv data set, status %d", param->ext_adv_data_set.status);
        break;
    case ESP_GAP_BLE_EXT_ADV_START_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "Adv start, status %d", param->ext_adv_start.status);
        break;
    case ESP_GAP_BLE_EXT_ADV_STOP_COMPLETE_EVT:
        xSemaphoreGive(test_sem);
        ESP_LOGI(LOG_TAG, "Adv stop complete, status %d", param->ext_adv_stop.status);
        break;
    default:
        break;
    }
}

// ================== 主函数 ==================
void app_main(void)
{
    esp_err_t ret;

    // Initialize NVS
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Release classic BT memory
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    // Initialize BLE controller
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));

    // Initialize button
    ESP_ERROR_CHECK(button_init(TRIGGER_PIN, TRIGGER_ACTIVE_LEVEL));
    ESP_LOGI(LOG_TAG, "Button initialized on GPIO %d (active level: %d)", TRIGGER_PIN, TRIGGER_ACTIVE_LEVEL);

    // Prepare advertising address and payload
    esp_bd_addr_t adv_addr;
    memcpy(adv_addr, COMPILETIME_ADV_ADDR, 6);

    // Fill host address in reverse byte order at offset 3+2+12 = 17
    const int host_off = 17;
    for (int i = 0; i < 6; ++i) {
        wake_adv_data[host_off + i] = COMPILETIME_HOST_ADDR[5 - i];
    }

    // Create semaphore
    test_sem = xSemaphoreCreateBinary();
    if (test_sem == NULL) {
        ESP_LOGE(LOG_TAG, "Failed to create semaphore");
        return;
    }

    // Configure advertising (but don't start yet)
    ESP_LOGI(LOG_TAG, "Setting up advertising...");
    ESP_LOG_BUFFER_HEX_LEVEL(LOG_TAG, adv_addr, 6, ESP_LOG_INFO);

    FUNC_SEND_WAIT_SEM(esp_ble_gap_ext_adv_set_params(0, &wake_adv_params), test_sem);
    FUNC_SEND_WAIT_SEM(esp_ble_gap_ext_adv_set_rand_addr(0, adv_addr), test_sem);
    FUNC_SEND_WAIT_SEM(esp_ble_gap_config_ext_adv_data_raw(0, sizeof(wake_adv_data), wake_adv_data), test_sem);

    ESP_LOGI(LOG_TAG, "Ready. Press button on GPIO %d to trigger broadcast.", TRIGGER_PIN);

    // Main loop
    while (1) {
        if (IS_BUTTON_PRESSED()) {
            vTaskDelay(pdMS_TO_TICKS(20)); // Debounce
            if (IS_BUTTON_PRESSED()) {
                ESP_LOGI(LOG_TAG, "Button pressed! Starting broadcast...");

                // Start advertising
                FUNC_SEND_WAIT_SEM(esp_ble_gap_ext_adv_start(1, &ext_adv_config), test_sem);
                vTaskDelay(pdMS_TO_TICKS(1000)); // Broadcast for 1 second

                // Stop advertising
                uint8_t inst_id = 0;
                FUNC_SEND_WAIT_SEM(esp_ble_gap_ext_adv_stop(1, &inst_id), test_sem);

                ESP_LOGI(LOG_TAG, "Broadcast completed.");
            }
            // Wait for button release
            while (IS_BUTTON_PRESSED()) {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
