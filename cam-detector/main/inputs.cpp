#include "inputs.hpp"

#include <cstdint>
#include "driver/i2c.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace inputs {
namespace {
constexpr char kTag[] = "inputs";
constexpr i2c_port_t kBus = I2C_NUM_0;

esp_err_t write_expander(uint8_t reg, uint8_t value)
{
    const uint8_t bytes[] = {reg, value};
    return i2c_master_write_to_device(kBus, 0x24, bytes, sizeof(bytes), pdMS_TO_TICKS(100));
}

esp_err_t initialize_bus()
{
    // Camera SCCB is configured to use the same legacy I2C driver.
    i2c_config_t config = {};
    config.mode = I2C_MODE_MASTER;
    config.sda_io_num = kSda;
    config.scl_io_num = kScl;
    config.sda_pullup_en = GPIO_PULLUP_ENABLE;
    config.scl_pullup_en = GPIO_PULLUP_ENABLE;
    config.master.clk_speed = 100000;
    ESP_RETURN_ON_ERROR(i2c_param_config(kBus, &config), kTag, "I2C configuration");
    ESP_RETURN_ON_ERROR(i2c_driver_install(kBus, config.mode, 0, 0, 0), kTag, "I2C install");
    // Matches Rust ControlBus: EXIO6 high, speaker amplifier low.
    ESP_RETURN_ON_ERROR(write_expander(0x03, 0x40), kTag, "expander output");
    ESP_RETURN_ON_ERROR(write_expander(0x02, 0xff), kTag, "expander mode");
    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}
} // namespace

esp_err_t initialize()
{
    ESP_RETURN_ON_ERROR(initialize_bus(), kTag, "board initialization");
    camera_config_t config = {};
    config.pin_pwdn = -1;
    config.pin_reset = -1;
    config.pin_xclk = kXclk;
    // Adopt the existing bus instead of installing another driver.
    config.pin_sccb_sda = -1;
    config.pin_sccb_scl = -1;
    config.sccb_i2c_port = kBus;
    config.pin_d0 = kData[0];
    config.pin_d1 = kData[1];
    config.pin_d2 = kData[2];
    config.pin_d3 = kData[3];
    config.pin_d4 = kData[4];
    config.pin_d5 = kData[5];
    config.pin_d6 = kData[6];
    config.pin_d7 = kData[7];
    config.pin_vsync = kVsync;
    config.pin_href = kHref;
    config.pin_pclk = kPclk;
    config.xclk_freq_hz = 20000000;
    config.ledc_timer = LEDC_TIMER_0;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.pixel_format = PIXFORMAT_RGB565;
    config.frame_size = kFrameSize;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    ESP_RETURN_ON_ERROR(esp_camera_init(&config), kTag, "camera initialization");

    sensor_t *sensor = esp_camera_sensor_get();
    if (!sensor || sensor->id.PID != 0x3660) {
        ESP_LOGE(kTag, "Expected OV3660, PID=0x%04x", sensor ? sensor->id.PID : 0);
        esp_camera_deinit();
        return ESP_ERR_NOT_SUPPORTED;
    }
    // OV3660 RGB565 high byte first, matching the existing Rust configuration.
    if (sensor->get_reg(sensor, 0x4300, 0xff) != 0x61) {
        ESP_LOGE(kTag, "Unexpected RGB565 byte order at OV3660 register 0x4300");
        esp_camera_deinit();
        return ESP_ERR_INVALID_STATE;
    }
    if (sensor->set_colorbar(sensor, 0) != 0) {
        esp_camera_deinit();
        return ESP_FAIL;
    }
    vTaskDelay(pdMS_TO_TICKS(300));
    ESP_LOGI(kTag, "OV3660: %ux%u RGB565BE, one PSRAM buffer, XCLK=20 MHz",
             static_cast<unsigned>(kWidth), static_cast<unsigned>(kHeight));
    return ESP_OK;
}

bool valid_frame(const camera_fb_t &frame)
{
    return frame.buf && frame.format == PIXFORMAT_RGB565 && frame.width == kWidth &&
           frame.height == kHeight && frame.len == kWidth * kHeight * 2;
}
} // namespace inputs
