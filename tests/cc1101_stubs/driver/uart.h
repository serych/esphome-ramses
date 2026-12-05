#pragma once
#include "gpio.h"
#include "freertos/FreeRTOS.h"
#include <cstddef>
using QueueHandle_t = void *;
using UBaseType_t = unsigned;
using uart_port_t = int;
constexpr int UART_NUM_1 = 1, UART_DATA_8_BITS = 8, UART_PARITY_DISABLE = 0;
constexpr int UART_STOP_BITS_1 = 1, UART_HW_FLOWCTRL_DISABLE = 0, UART_SCLK_DEFAULT = 0;
constexpr int UART_PIN_NO_CHANGE = -1, UART_BUFFER_FULL = 1, UART_FIFO_OVF = 2;
struct uart_config_t { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, rx_flow_ctrl_thresh, source_clk; };
struct uart_event_t { int type; };
inline esp_err_t uart_param_config(uart_port_t, const uart_config_t *) { return ESP_OK; }
inline esp_err_t uart_set_pin(uart_port_t, int, int, int, int) { return ESP_OK; }
inline esp_err_t uart_driver_install(uart_port_t, int, int, int, QueueHandle_t *q, int) { *q = nullptr; return ESP_OK; }
inline esp_err_t uart_set_rx_full_threshold(uart_port_t, int) { return ESP_OK; }
inline esp_err_t uart_set_rx_timeout(uart_port_t, int) { return ESP_OK; }
inline esp_err_t uart_flush_input(uart_port_t) { return ESP_OK; }
inline esp_err_t uart_enable_rx_intr(uart_port_t) { return ESP_OK; }
inline esp_err_t uart_disable_rx_intr(uart_port_t) { return ESP_OK; }
inline int uart_read_bytes(uart_port_t, void *, size_t, unsigned) { return 0; }
inline unsigned uxQueueMessagesWaiting(QueueHandle_t) { return 0; }
inline int xQueueReceive(QueueHandle_t, void *, unsigned) { return 0; }
inline int xQueueReset(QueueHandle_t) { return 1; }
