#pragma once
#include "driver/gpio.h"
#include <cstdint>
inline int64_t test_time_us = 0;
inline bool test_timer_fail = false, test_timer_start_fail = false;
inline bool test_timer_hold = false, test_callback_dispatched = false;
inline void (*test_pending_callback)(void *) = nullptr;
inline void *test_pending_arg = nullptr;
inline uint32_t test_poll_delay_us = 500;
struct test_timer { void (*callback)(void *); void *arg; bool armed{false}; };
using esp_timer_handle_t = test_timer *;
constexpr int ESP_TIMER_TASK = 0;
struct esp_timer_create_args_t {
  void (*callback)(void *){};
  void *arg{};
  int dispatch_method{};
  const char *name{};
};
inline int64_t esp_timer_get_time() { return test_time_us; }
inline esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *t) {
  if (test_timer_fail) return 2;
  *t = new test_timer{a->callback, a->arg}; return ESP_OK;
}
inline esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t) {
  if (test_timer_start_fail) return 2;
  if (test_timer_hold) { t->armed = true; return ESP_OK; }
  if (test_callback_dispatched) {
    test_pending_callback = t->callback; test_pending_arg = t->arg;
    return ESP_OK;
  }
  test_time_us += test_poll_delay_us;
  t->callback(t->arg); return ESP_OK;
}
inline esp_err_t esp_timer_stop(esp_timer_handle_t t) {
  if (!t->armed) return ESP_ERR_INVALID_STATE;
  t->armed = false; return ESP_OK;
}
inline esp_err_t esp_timer_delete(esp_timer_handle_t t) { delete t; return ESP_OK; }
