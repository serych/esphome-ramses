#pragma once
using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0, ESP_ERR_INVALID_STATE = 1;
using gpio_num_t = int;
constexpr gpio_num_t GPIO_NUM_NC = -1;
constexpr int GPIO_MODE_OUTPUT = 1, GPIO_MODE_INPUT = 0;
inline esp_err_t gpio_reset_pin(gpio_num_t) { return ESP_OK; }
inline esp_err_t gpio_set_direction(gpio_num_t, int) { return ESP_OK; }
inline esp_err_t gpio_set_level(gpio_num_t, int) { return ESP_OK; }
