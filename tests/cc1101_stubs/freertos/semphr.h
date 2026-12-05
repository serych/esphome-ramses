#pragma once
using SemaphoreHandle_t = bool *;
inline int test_live_semaphores = 0;
inline SemaphoreHandle_t xSemaphoreCreateBinary() { ++test_live_semaphores; return new bool(false); }
inline int xSemaphoreGive(SemaphoreHandle_t s) { *s = true; return 1; }
inline int xSemaphoreTake(SemaphoreHandle_t s, unsigned) { bool ready = *s; *s = false; return ready; }
inline void vSemaphoreDelete(SemaphoreHandle_t s) { --test_live_semaphores; delete s; }
