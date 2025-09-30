#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_codec_dev_defaults.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_vol.h"
#include "esp_heap_caps.h"

#include "config.h"

/* Display + audio logging tags */
static const char *TAG_SSD1306 = "SSD1306";
static const char *TAG_AUDIO = "ES8311";

#define I2C_MASTER_PORT       I2C_NUM_0
#define I2C_MASTER_FREQ_HZ    (400000)
#define I2C_TIMEOUT_MS        (100)
#define SSD1306_I2C_ADDR      (0x3C)

#define SSD1306_CMD_CONTROL_BYTE 0x00
#define SSD1306_DATA_CONTROL_BYTE 0x40
#define SSD1306_NUM_PAGES (DISPLAY_HEIGHT / 8)

#define I2S_PORT              I2S_NUM_0
#define AUDIO_SAMPLE_RATE     AUDIO_OUTPUT_SAMPLE_RATE
#define AUDIO_BITS_PER_SAMPLE I2S_DATA_BIT_WIDTH_16BIT
#define AUDIO_SLOT_MODE       I2S_SLOT_MODE_STEREO
#define AUDIO_MCLK_MULTIPLE   I2S_MCLK_MULTIPLE_256
#define AUDIO_RECV_BUF_SIZE   512
#define AUDIO_TASK_STACK_SIZE 4096
#define AUDIO_TASK_PRIORITY   5
#define AUDIO_VOLUME_DEFAULT  70
#define AUDIO_MIC_GAIN_DB     24

#define AUDIO_BUTTON_GPIO             BOOT_BUTTON_GPIO
#define AUDIO_BUTTON_ACTIVE_LEVEL     0
#define AUDIO_BUTTON_DEBOUNCE_MS      30
#define AUDIO_BUTTON_POLL_MS          10

#define AUDIO_BUFFER_SECONDS          1
#define AUDIO_CHANNEL_COUNT           2
#define AUDIO_BYTES_PER_SAMPLE        (sizeof(int16_t))
#define AUDIO_FRAME_BYTES             (AUDIO_CHANNEL_COUNT * AUDIO_BYTES_PER_SAMPLE)
#define AUDIO_BUFFER_BYTES            (AUDIO_SAMPLE_RATE * AUDIO_BUFFER_SECONDS * AUDIO_FRAME_BYTES)

_Static_assert(AUDIO_INPUT_SAMPLE_RATE == AUDIO_OUTPUT_SAMPLE_RATE, "Audio sample rates must match");
_Static_assert((AUDIO_BUFFER_BYTES % AUDIO_FRAME_BYTES) == 0, "Audio buffer must align to frame size");

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t ssd1306_dev = NULL;
static i2s_chan_handle_t s_i2s_tx = NULL;
static i2s_chan_handle_t s_i2s_rx = NULL;
static esp_codec_dev_handle_t s_codec_dev = NULL;

static uint8_t *s_audio_buffer = NULL;
static size_t s_audio_buffer_pos = 0;
static size_t s_audio_buffer_length = 0;

static esp_err_t init_shared_i2c_bus(void)
{
    if (!s_i2c_bus) {
        i2c_master_bus_config_t bus_cfg = {
            .i2c_port = I2C_MASTER_PORT,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = true,
                .allow_pd = false,
            },
        };
        ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_i2c_bus), TAG_SSD1306, "Failed to create I2C master bus");
    }

    if (!ssd1306_dev) {
        i2c_device_config_t ssd1306_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = SSD1306_I2C_ADDR,
            .scl_speed_hz = I2C_MASTER_FREQ_HZ,
            .scl_wait_us = 0,
            .flags = {
                .disable_ack_check = false,
            },
        };
        ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_i2c_bus, &ssd1306_cfg, &ssd1306_dev), TAG_SSD1306, "Failed to add SSD1306 to bus");
    }

    return ESP_OK;
}

static esp_err_t ssd1306_send_command(uint8_t command)
{
    uint8_t buffer[2] = {SSD1306_CMD_CONTROL_BYTE, command};
    return i2c_master_transmit(ssd1306_dev, buffer, sizeof(buffer), I2C_TIMEOUT_MS);
}

static esp_err_t ssd1306_send_command_list(const uint8_t *commands, size_t length)
{
    for (size_t i = 0; i < length; ++i) {
        ESP_RETURN_ON_ERROR(ssd1306_send_command(commands[i]), TAG_SSD1306, "Failed to send command 0x%02X", commands[i]);
    }
    return ESP_OK;
}

static esp_err_t ssd1306_send_data(const uint8_t *data, size_t length)
{
    if (length == 0) {
        return ESP_OK;
    }

    uint8_t buffer[1 + DISPLAY_WIDTH];
    size_t offset = 0;

    while (offset < length) {
        size_t chunk = length - offset;
        if (chunk > DISPLAY_WIDTH) {
            chunk = DISPLAY_WIDTH;
        }

        buffer[0] = SSD1306_DATA_CONTROL_BYTE;
        memcpy(&buffer[1], &data[offset], chunk);

        ESP_RETURN_ON_ERROR(i2c_master_transmit(ssd1306_dev, buffer, chunk + 1, I2C_TIMEOUT_MS), TAG_SSD1306, "Failed to send display data");

        offset += chunk;
    }

    return ESP_OK;
}

static esp_err_t ssd1306_set_address_window(void)
{
    const uint8_t window_cmds[] = {
        0x21, 0x00, (uint8_t)(DISPLAY_WIDTH - 1),
        0x22, 0x00, (uint8_t)(SSD1306_NUM_PAGES - 1),
    };
    return ssd1306_send_command_list(window_cmds, sizeof(window_cmds));
}

static esp_err_t ssd1306_init(void)
{
    const uint8_t init_cmds[] = {
        0xAE,
        0xD5, 0x80,
        0xA8, (uint8_t)(DISPLAY_HEIGHT - 1),
        0xD3, 0x00,
        0x40,
        (uint8_t)(DISPLAY_MIRROR_X ? 0xA1 : 0xA0),
        (uint8_t)(DISPLAY_MIRROR_Y ? 0xC8 : 0xC0),
        0xDA, 0x12,
        0x81, 0x7F,
        0xA4,
        0xA6,
        0xD9, 0xF1,
        0xDB, 0x40,
        0x8D, 0x14,
        0x20, 0x00,
    };

    const uint8_t final_cmds[] = {
        0xAF,
    };

    ESP_RETURN_ON_ERROR(ssd1306_send_command_list(init_cmds, sizeof(init_cmds)), TAG_SSD1306, "Failed to run init commands");
    ESP_RETURN_ON_ERROR(ssd1306_set_address_window(), TAG_SSD1306, "Failed to set address window");
    ESP_RETURN_ON_ERROR(ssd1306_send_command_list(final_cmds, sizeof(final_cmds)), TAG_SSD1306, "Failed to switch display on");

    return ESP_OK;
}

static esp_err_t ssd1306_fill(uint8_t pattern)
{
    uint8_t line[DISPLAY_WIDTH];
    memset(line, pattern, sizeof(line));

    for (int page = 0; page < SSD1306_NUM_PAGES; ++page) {
        uint8_t page_cmds[] = {
            (uint8_t)(0xB0 | page),
            0x00,
            0x10,
        };
        ESP_RETURN_ON_ERROR(ssd1306_send_command_list(page_cmds, sizeof(page_cmds)), TAG_SSD1306, "Failed to select page");
        ESP_RETURN_ON_ERROR(ssd1306_send_data(line, sizeof(line)), TAG_SSD1306, "Failed to write page");
    }

    return ESP_OK;
}

static void ssd1306_draw_checkerboard(void)
{
    uint8_t frame_buffer[DISPLAY_WIDTH];

    for (int y = 0; y < SSD1306_NUM_PAGES; ++y) {
        for (int x = 0; x < DISPLAY_WIDTH; ++x) {
            uint8_t pattern = ((x / 8) ^ y) & 0x01 ? 0xFF : 0x00;
            frame_buffer[x] = pattern;
        }

        uint8_t page_cmds[] = {
            (uint8_t)(0xB0 | y),
            0x00,
            0x10,
        };
        ESP_ERROR_CHECK(ssd1306_send_command_list(page_cmds, sizeof(page_cmds)));
        ESP_ERROR_CHECK(ssd1306_send_data(frame_buffer, sizeof(frame_buffer)));
    }
}

static esp_err_t audio_i2s_init(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_PORT, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg, &s_i2s_tx, &s_i2s_rx), TAG_AUDIO, "Failed to create I2S channel");

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(AUDIO_BITS_PER_SAMPLE, AUDIO_SLOT_MODE),
        .gpio_cfg = {
            .mclk = AUDIO_I2S_GPIO_MCLK,
            .bclk = AUDIO_I2S_GPIO_BCLK,
            .ws = AUDIO_I2S_GPIO_WS,
            .dout = AUDIO_I2S_GPIO_DOUT,
            .din = AUDIO_I2S_GPIO_DIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    std_cfg.clk_cfg.mclk_multiple = AUDIO_MCLK_MULTIPLE;

    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_i2s_tx, &std_cfg), TAG_AUDIO, "Failed to init TX channel");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_i2s_rx, &std_cfg), TAG_AUDIO, "Failed to init RX channel");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_i2s_tx), TAG_AUDIO, "Failed to enable TX channel");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_i2s_rx), TAG_AUDIO, "Failed to enable RX channel");
    return ESP_OK;
}

static esp_err_t audio_codec_init(void)
{
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = I2C_MASTER_PORT,
        .addr = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = s_i2c_bus,
    };
    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);
    ESP_RETURN_ON_FALSE(ctrl_if, ESP_FAIL, TAG_AUDIO, "Failed to create codec control IF");

    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = I2S_PORT,
        .rx_handle = s_i2s_rx,
        .tx_handle = s_i2s_tx,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&i2s_cfg);
    ESP_RETURN_ON_FALSE(data_if, ESP_FAIL, TAG_AUDIO, "Failed to create codec data IF");

    const audio_codec_gpio_if_t *gpio_if = audio_codec_new_gpio();
    ESP_RETURN_ON_FALSE(gpio_if, ESP_FAIL, TAG_AUDIO, "Failed to create codec GPIO IF");

    es8311_codec_cfg_t es8311_cfg = {
        .ctrl_if = ctrl_if,
        .gpio_if = gpio_if,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .master_mode = false,
        .use_mclk = AUDIO_I2S_GPIO_MCLK >= 0,
        .pa_pin = AUDIO_CODEC_PA_PIN,
        .pa_reverted = false,
        .hw_gain = {
            .pa_voltage = 5.0f,
            .codec_dac_voltage = 3.3f,
        },
        .mclk_div = AUDIO_MCLK_MULTIPLE,
    };
    const audio_codec_if_t *es8311_if = es8311_codec_new(&es8311_cfg);
    ESP_RETURN_ON_FALSE(es8311_if, ESP_FAIL, TAG_AUDIO, "Failed to create ES8311 interface");

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if = es8311_if,
        .data_if = data_if,
    };
    s_codec_dev = esp_codec_dev_new(&dev_cfg);
    ESP_RETURN_ON_FALSE(s_codec_dev, ESP_FAIL, TAG_AUDIO, "Failed to create codec device");

    esp_codec_dev_sample_info_t sample_cfg = {
        .bits_per_sample = AUDIO_BITS_PER_SAMPLE,
        .channel = AUDIO_CHANNEL_COUNT,
        .channel_mask = 0x03,
        .sample_rate = AUDIO_SAMPLE_RATE,
    };
    ESP_RETURN_ON_FALSE(esp_codec_dev_open(s_codec_dev, &sample_cfg) == ESP_CODEC_DEV_OK, ESP_FAIL, TAG_AUDIO, "Failed to open codec");

    ESP_RETURN_ON_FALSE(esp_codec_dev_set_out_vol(s_codec_dev, AUDIO_VOLUME_DEFAULT) == ESP_CODEC_DEV_OK, ESP_FAIL, TAG_AUDIO, "Failed to set output volume");
    ESP_RETURN_ON_FALSE(esp_codec_dev_set_in_gain(s_codec_dev, AUDIO_MIC_GAIN_DB) == ESP_CODEC_DEV_OK, ESP_FAIL, TAG_AUDIO, "Failed to set mic gain");

    return ESP_OK;
}

static esp_err_t audio_buffer_init(void)
{
    if (!s_audio_buffer) {
        s_audio_buffer = heap_caps_calloc(1, AUDIO_BUFFER_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        ESP_RETURN_ON_FALSE(s_audio_buffer, ESP_ERR_NO_MEM, TAG_AUDIO, "Failed to allocate audio buffer");
    }
    s_audio_buffer_pos = 0;
    s_audio_buffer_length = 0;
    return ESP_OK;
}

static esp_err_t button_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << AUDIO_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = (AUDIO_BUTTON_ACTIVE_LEVEL == 0) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = (AUDIO_BUTTON_ACTIVE_LEVEL == 0) ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&cfg);
}

static bool button_is_pressed(void)
{
    return gpio_get_level(AUDIO_BUTTON_GPIO) == AUDIO_BUTTON_ACTIVE_LEVEL;
}

static void audio_record_task(void *args)
{
    typedef enum {
        AUDIO_STATE_IDLE = 0,
        AUDIO_STATE_RECORDING,
        AUDIO_STATE_PLAYBACK,
    } audio_state_t;

    audio_state_t state = AUDIO_STATE_IDLE;

    while (true) {
        switch (state) {
        case AUDIO_STATE_IDLE:
            if (button_is_pressed()) {
                vTaskDelay(pdMS_TO_TICKS(AUDIO_BUTTON_DEBOUNCE_MS));
                if (button_is_pressed()) {
                    ESP_LOGI(TAG_AUDIO, "Recording started");
                    s_audio_buffer_pos = 0;
                    s_audio_buffer_length = 0;
                    state = AUDIO_STATE_RECORDING;
                }
            } else {
                vTaskDelay(pdMS_TO_TICKS(AUDIO_BUTTON_POLL_MS));
            }
            break;

        case AUDIO_STATE_RECORDING: {
            if (!button_is_pressed()) {
                s_audio_buffer_length = (s_audio_buffer_pos / AUDIO_FRAME_BYTES) * AUDIO_FRAME_BYTES;
                ESP_LOGI(TAG_AUDIO, "Recording stopped: %u bytes", (unsigned)s_audio_buffer_length);
                state = AUDIO_STATE_PLAYBACK;
                break;
            }

            if (s_audio_buffer_pos >= AUDIO_BUFFER_BYTES) {
                s_audio_buffer_length = AUDIO_BUFFER_BYTES;
                ESP_LOGW(TAG_AUDIO, "Audio buffer full, stopping recording");
                state = AUDIO_STATE_PLAYBACK;
                break;
            }

            size_t remaining = AUDIO_BUFFER_BYTES - s_audio_buffer_pos;
            size_t request = remaining > AUDIO_RECV_BUF_SIZE ? AUDIO_RECV_BUF_SIZE : remaining;
            size_t bytes_read = 0;
            esp_err_t err = i2s_channel_read(s_i2s_rx, s_audio_buffer + s_audio_buffer_pos, request, &bytes_read, pdMS_TO_TICKS(50));
            if (err == ESP_OK && bytes_read > 0) {
                s_audio_buffer_pos += bytes_read;
            } else if (err == ESP_ERR_TIMEOUT) {
                // Allow button polling to continue
            } else if (err != ESP_OK) {
                ESP_LOGE(TAG_AUDIO, "I2S read failed (%s)", esp_err_to_name(err));
                vTaskDelay(pdMS_TO_TICKS(AUDIO_BUTTON_POLL_MS));
            }
            break;
        }

        case AUDIO_STATE_PLAYBACK: {
            size_t playback_bytes = s_audio_buffer_length;
            if (playback_bytes == 0) {
                ESP_LOGW(TAG_AUDIO, "No audio captured, skipping playback");
                state = AUDIO_STATE_IDLE;
                break;
            }

            ESP_LOGI(TAG_AUDIO, "Playback started (%u bytes)", (unsigned)playback_bytes);
            size_t offset = 0;
            while (offset < playback_bytes) {
                size_t remaining = playback_bytes - offset;
                size_t chunk = remaining > AUDIO_RECV_BUF_SIZE ? AUDIO_RECV_BUF_SIZE : remaining;
                size_t bytes_written = 0;
                esp_err_t err = i2s_channel_write(s_i2s_tx, s_audio_buffer + offset, chunk, &bytes_written, portMAX_DELAY);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG_AUDIO, "I2S write failed (%s)", esp_err_to_name(err));
                    break;
                }
                offset += bytes_written;
            }
            ESP_LOGI(TAG_AUDIO, "Playback finished");
            s_audio_buffer_pos = 0;
            s_audio_buffer_length = 0;
            state = AUDIO_STATE_IDLE;

            while (button_is_pressed()) {
                vTaskDelay(pdMS_TO_TICKS(AUDIO_BUTTON_POLL_MS));
            }
            break;
        }

        default:
            state = AUDIO_STATE_IDLE;
            break;
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG_SSD1306, "Configuring I2C bus");
    ESP_ERROR_CHECK(init_shared_i2c_bus());

    ESP_LOGI(TAG_SSD1306, "Initializing SSD1306 display");
    ESP_ERROR_CHECK(ssd1306_init());

    ESP_LOGI(TAG_SSD1306, "Drawing checkerboard pattern");
    ssd1306_draw_checkerboard();

    ESP_LOGI(TAG_AUDIO, "Configuring record button");
    ESP_ERROR_CHECK(button_init());

    ESP_LOGI(TAG_AUDIO, "Configuring I2S driver");
    ESP_ERROR_CHECK(audio_i2s_init());

    ESP_LOGI(TAG_AUDIO, "Initializing ES8311 codec");
    ESP_ERROR_CHECK(audio_codec_init());

    ESP_LOGI(TAG_AUDIO, "Allocating audio buffer");
    ESP_ERROR_CHECK(audio_buffer_init());

    if (xTaskCreate(audio_record_task, "audio_record", AUDIO_TASK_STACK_SIZE, NULL, AUDIO_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG_AUDIO, "Failed to create audio record task");
    }

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
