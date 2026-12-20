#include "health.h"

#include <stdio.h>
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HEALTH_PERIOD_US   (10 * 1000 * 1000)
#define WARN_MIN_FREE_B    (16 * 1024) // минимум свободного внутреннего heap
#define WARN_STACK_FREE_B  (1024)      // запас стека задачи main

void health_tick(uint32_t frames_total) {
    static int64_t next_us;
    static uint32_t last_frames;
    static int64_t last_us;
    int64_t now = esp_timer_get_time();
    if (now < next_us) return;
    last_us = now;
    last_frames = frames_total;
    next_us = now + HEALTH_PERIOD_US;

    size_t free_now = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    size_t free_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    size_t dma_free = heap_caps_get_free_size(MALLOC_CAP_DMA);
    size_t stack_free = uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t);
    printf("# health: heap=%uK min=%uK largest=%uK dma=%uK stack_free=%uB frames_total=%u up=%llus\n",
           (unsigned)(free_now / 1024), (unsigned)(free_min / 1024), (unsigned)(largest / 1024),
           (unsigned)(dma_free / 1024), (unsigned)stack_free, (unsigned)frames_total, (unsigned long long)(now / 1000000));
    if (free_min < WARN_MIN_FREE_B) printf("# health: WARN heap minimum %uK < %uK\n", (unsigned)(free_min / 1024), WARN_MIN_FREE_B / 1024);
    if (stack_free < WARN_STACK_FREE_B) printf("# health: WARN main stack free %uB\n", (unsigned)stack_free);
}
