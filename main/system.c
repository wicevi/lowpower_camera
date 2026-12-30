#include <sys/time.h>
#include <time.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdatomic.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_heap_caps.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "esp_netif_sntp.h"
#include "esp_heap_task_info.h"
#include "esp32s3/rom/cache.h"
#include "config.h"
#include "system.h"
#include "storage.h"
#include "wifi.h"
#include "net_module.h"
#include "board_hw.h"
#include "rtc_pcf8563.h"
#include "camera.h"

#define TAG "-->SYSTEM"  // Logging tag for system module

#define NTP_SYNC_INTERVAL_SEC   (60 * 60 * 24)
#define NTP_SYNC_TIMEOUT_MS     10000
#define NTP_SYNC_SLICE_MS       200
#define NTP_VALID_EPOCH_MIN     1577836800  /* 2020-01-01 00:00:00 UTC */

#define NTP_RUNNING_BIT         BIT(0)
#define NTP_STOP_REQ_BIT        BIT(1)
#define NTP_DONE_BIT            BIT(2)

static int time_delta = 0;    //When synchronizing time, the error time between the system and the actual time, in seconds.
static char ntp_sync_flag = 0;  //The flag indicating whether ntp is synchronized.
static RTC_NOINIT_ATTR modeSel_e g_tmpMode = MODE_UNDEFINED;
static RTC_DATA_ATTR time_t g_lastNtpSyncTime = 0;
static RTC_DATA_ATTR int8_t g_psram_selftest_status = 0; /* 0=N/A, 1=PASS, -1=FAIL */
static atomic_bool s_ntp_async_running = false;
static atomic_bool s_rtc_sync_pending = false;
static StaticEventGroup_t s_ntp_eg_buf;
static EventGroupHandle_t s_ntp_eg = NULL;
static portMUX_TYPE s_ntp_mux = portMUX_INITIALIZER_UNLOCKED;

void system_ntp_init(void)
{
    portENTER_CRITICAL(&s_ntp_mux);
    if (s_ntp_eg == NULL) {
        s_ntp_eg = xEventGroupCreateStatic(&s_ntp_eg_buf);
    }
    portEXIT_CRITICAL(&s_ntp_mux);
}

void system_mark_rtc_sync_pending(void)
{
    atomic_store(&s_rtc_sync_pending, true);
}

bool system_consume_rtc_sync_pending(void)
{
    return atomic_exchange(&s_rtc_sync_pending, false);
}

bool system_psram_selftest_failed(void)
{
    return g_psram_selftest_status < 0;
}

bool system_needs_ntp_sync(void)
{
    if (!system_is_ntp_sync_enable()) {
        return false;
    }
    time_t now = time(NULL);
    if (g_lastNtpSyncTime != 0 && now >= NTP_VALID_EPOCH_MIN &&
        now >= g_lastNtpSyncTime &&
        (now - g_lastNtpSyncTime) < NTP_SYNC_INTERVAL_SEC) {
        return false;
    }
    return true;
}

static EventGroupHandle_t ntp_get_event_group(void)
{
    if (s_ntp_eg == NULL) {
        system_ntp_init();
    }
    return s_ntp_eg;
}
/**
 * Get the current system mode
 * @return modeSel_e
 */
modeSel_e system_get_mode(void)
{
    return main_mode;
}

/**
 * Synchronize system time with NTP server
 * @param force_sync If true, force synchronization even if NTP synchronization is disabled  
 * @return ESP_OK on success, ESP_FAIL on timeout
 */
esp_err_t system_ntp_time(bool force_sync)
{
    if (!force_sync && !system_is_ntp_sync_enable()) {
        ESP_LOGI(TAG, "NTP synchronization is disabled, skip synchronization");
        return ESP_OK;
    }

    if (!force_sync) {
        if (!system_needs_ntp_sync()) {
            ESP_LOGI(TAG, "NTP synchronization is already done today, skip synchronization");
            return ESP_OK;
        }
    }

    EventGroupHandle_t eg = ntp_get_event_group();
    if (sleep_is_entering_deep_sleep() ||
        (xEventGroupGetBits(eg) & NTP_STOP_REQ_BIT)) {
        ESP_LOGI(TAG, "SNTP skipped: sleep/stop requested before init");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Initializing SNTP");
    esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG_MULTIPLE(3,
                               ESP_SNTP_SERVER_LIST("pool.ntp.org", "ntp.aliyun.com", "time.windows.com"));
    esp_err_t err = esp_netif_sntp_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init SNTP: %s", esp_err_to_name(err));
        return ESP_FAIL;
    }

    int elapsed_ms = 0;
    bool synced = false;
    bool aborted = false;
    while (elapsed_ms < NTP_SYNC_TIMEOUT_MS) {
        if (sleep_is_entering_deep_sleep() ||
            (xEventGroupGetBits(eg) & NTP_STOP_REQ_BIT)) {
            aborted = true;
            break;
        }
        if (esp_netif_sntp_sync_wait(pdMS_TO_TICKS(NTP_SYNC_SLICE_MS)) == ESP_OK) {
            synced = true;
            break;
        }
        elapsed_ms += NTP_SYNC_SLICE_MS;
        if ((elapsed_ms % 2000) == 0 && elapsed_ms < NTP_SYNC_TIMEOUT_MS) {
            ESP_LOGI(TAG, "Waiting for system time to be set... (%d/%d)",
                     elapsed_ms / 2000, NTP_SYNC_TIMEOUT_MS / 2000);
        }
    }

    esp_netif_sntp_deinit();

    if (aborted) {
        ESP_LOGI(TAG, "SNTP aborted: entering deep sleep");
        return ESP_FAIL;
    }

    if (!synced) {
        ESP_LOGE(TAG, "Failed to obtain time");
        return ESP_FAIL;
    }

    time_t now = time(NULL);
    struct tm timeinfo;
    char time_buf[32];
    localtime_r(&now, &timeinfo);
    strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", &timeinfo);
    ESP_LOGI(TAG, "The current time is: %s", time_buf);

    g_lastNtpSyncTime = now;
    ntp_sync_flag = 1;
    atomic_store(&s_rtc_sync_pending, true);
    /* In non-snapshot modes (CONFIG/SCHEDULE/UPLOAD), immediately persist NTP time
     * to external PCF8563T so a subsequent soft restart or power cycle keeps it.
     * In MODE_SNAPSHOT, sleep_start() flushes s_rtc_sync_pending after camera_close(). */
    if (main_mode != MODE_SNAPSHOT && board_has_ext_rtc() && board_rtc_online()) {
        if (rtc_sync_from_system() == ESP_OK) {
            atomic_store(&s_rtc_sync_pending, false);
        }
    }
    return ESP_OK;
}

static void ntp_async_task(void *arg)
{
    bool force_sync = (arg != NULL);
    (void)system_ntp_time(force_sync);
    EventGroupHandle_t eg = ntp_get_event_group();
    xEventGroupClearBits(eg, NTP_RUNNING_BIT);
    xEventGroupSetBits(eg, NTP_DONE_BIT);
    atomic_store(&s_ntp_async_running, false);
    vTaskDelete(NULL);
}

void system_ntp_time_async(bool force_sync)
{
    if (sleep_is_entering_deep_sleep()) {
        return;
    }
    if (!force_sync && !system_is_ntp_sync_enable()) {
        ESP_LOGI(TAG, "NTP synchronization is disabled, skip synchronization");
        return;
    }
    if (!force_sync) {
        if (!system_needs_ntp_sync()) {
            ESP_LOGI(TAG, "NTP synchronization is already done today, skip synchronization");
            return;
        }
    }
    EventGroupHandle_t eg = ntp_get_event_group();
    if (atomic_exchange(&s_ntp_async_running, true)) {
        ESP_LOGI(TAG, "Async NTP sync already in progress");
        return;
    }
    /* Prepare EventGroup BEFORE spawning task so any immediate waiter sees
     * NTP_DONE_BIT cleared and NTP_RUNNING_BIT set atomically before return. */
    xEventGroupClearBits(eg, NTP_STOP_REQ_BIT | NTP_DONE_BIT);
    xEventGroupSetBits(eg, NTP_RUNNING_BIT);
    BaseType_t ok = xTaskCreate(ntp_async_task, "ntp_sync", 4096,
                                (void *)(uintptr_t)(force_sync ? 1 : 0), 3, NULL);
    if (ok != pdPASS) {
        xEventGroupClearBits(eg, NTP_RUNNING_BIT);
        xEventGroupSetBits(eg, NTP_DONE_BIT);
        atomic_store(&s_ntp_async_running, false);
        ESP_LOGW(TAG, "Failed to spawn async NTP sync task");
    }
}

void system_ntp_stop_and_wait(uint32_t timeout_ms)
{
    EventGroupHandle_t eg = ntp_get_event_group();
    if (!atomic_load(&s_ntp_async_running) &&
        (xEventGroupGetBits(eg) & NTP_RUNNING_BIT) == 0) {
        return;
    }
    xEventGroupSetBits(eg, NTP_STOP_REQ_BIT);
    EventBits_t bits = xEventGroupWaitBits(eg, NTP_DONE_BIT, pdFALSE, pdTRUE,
                                           pdMS_TO_TICKS(timeout_ms));
    if ((bits & NTP_DONE_BIT) == 0) {
        ESP_LOGW(TAG, "Timed out waiting %lu ms for async NTP task to stop",
                 (unsigned long)timeout_ms);
    }
}

void system_ntp_wait_done(uint32_t timeout_ms)
{
    EventGroupHandle_t eg = ntp_get_event_group();
    if (!atomic_load(&s_ntp_async_running) &&
        (xEventGroupGetBits(eg) & NTP_RUNNING_BIT) == 0) {
        return;
    }
    ESP_LOGI(TAG, "Waiting up to %lu ms for async NTP sync to complete",
             (unsigned long)timeout_ms);
    (void)xEventGroupWaitBits(eg, NTP_DONE_BIT, pdFALSE, pdTRUE,
                              pdMS_TO_TICKS(timeout_ms));
}

/* Flush dirty D-Cache lines to physical Octal PSRAM and invalidate them so
 * subsequent reads MUST come from the physical PSRAM silicon, not the 32 KB
 * write-back D-Cache. Address and size are aligned to 64 B (covers both 32 B
 * and 64 B ESP32-S3 cache line configurations). */
static void psram_dcache_wb_inv(const void *ptr, size_t len)
{
    const uint32_t align = 64U;
    uint32_t start = ((uint32_t)(uintptr_t)ptr) & ~(align - 1U);
    uint32_t end = (((uint32_t)(uintptr_t)ptr) + (uint32_t)len + (align - 1U)) & ~(align - 1U);
    uint32_t sz = end - start;
    if (sz > 0U) {
        Cache_WriteBack_Addr(start, sz);
        Cache_Invalidate_Addr(start, sz);
    }
}

esp_err_t system_psram_cold_boot_selftest(void)
{
    const size_t min_expected_bytes = 8 * 1024 * 1024;
    const size_t bank_stride = 256 * 1024;
    const size_t bank_window = 4 * 1024;
    int64_t t0_us = esp_timer_get_time();

    if (!esp_psram_is_initialized()) {
        g_psram_selftest_status = -1;
        ESP_LOGE(TAG, "Cold-boot PSRAM self-test FAIL: PSRAM not initialized");
        return ESP_FAIL;
    }
    size_t psram_size = esp_psram_get_size();
    if (psram_size < min_expected_bytes) {
        g_psram_selftest_status = -1;
        ESP_LOGE(TAG, "Cold-boot PSRAM self-test FAIL: size=%zu < %zu bytes",
                 psram_size, min_expected_bytes);
        return ESP_FAIL;
    }

    /* At cold boot (before camera/mqtt/wifi allocs), nearly the full 8 MB PSRAM
     * is contiguous. Allocate a 64 B-aligned span so D-Cache WriteBack +
     * Invalidate never touches neighboring heap metadata. */
    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t span = (largest > 256 * 1024) ? (largest - 128 * 1024) : largest;
    span &= ~(bank_stride - 1);
    if (span < bank_stride) {
        span = 256 * 1024;
    }

    uint8_t *raw_buf = (uint8_t *)heap_caps_aligned_alloc(64, span, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (raw_buf == NULL) {
        g_psram_selftest_status = -1;
        ESP_LOGE(TAG, "Cold-boot PSRAM self-test FAIL: alloc %zu bytes failed", span);
        return ESP_ERR_NO_MEM;
    }

    volatile uint32_t *words_base = (volatile uint32_t *)raw_buf;
    size_t total_words = span / sizeof(uint32_t);
    esp_err_t err = ESP_OK;

    /* Phase 1: Power-of-two address-line aliasing check (covers A2..A22).
     * Write all probes, force WriteBack + Invalidate through 32 KB D-Cache,
     * then read back from physical Octal PSRAM. */
    words_base[0] = 0x13579BDFUL;
    for (size_t off = 1; off < total_words; off <<= 1) {
        words_base[off] = (uint32_t)(0xA5000000UL | (uint32_t)off);
    }
    psram_dcache_wb_inv((const void *)&words_base[0], 64);
    for (size_t off = 1; off < total_words; off <<= 1) {
        psram_dcache_wb_inv((const void *)&words_base[off], 64);
    }
    if (words_base[0] != 0x13579BDFUL) {
        ESP_LOGE(TAG, "Cold-boot PSRAM self-test FAIL (addr alias at 0): got 0x%08lx",
                 (unsigned long)words_base[0]);
        err = ESP_FAIL;
        goto done;
    }
    for (size_t off = 1; off < total_words; off <<= 1) {
        uint32_t exp = (uint32_t)(0xA5000000UL | (uint32_t)off);
        if (words_base[off] != exp) {
            ESP_LOGE(TAG, "Cold-boot PSRAM self-test FAIL (addr line word 0x%zx): exp 0x%08lx got 0x%08lx",
                     off, (unsigned long)exp, (unsigned long)words_base[off]);
            err = ESP_FAIL;
            goto done;
        }
    }

    /* Phase 2: Cross-bank multi-pass test (31 banks x 4 KB = 124 KB > 32 KB D-Cache).
     * For every pass: write ALL banks first -> D-Cache WriteBack + Invalidate
     * every bank window -> read back and verify ALL banks from physical PSRAM. */
    size_t banks_tested = span / bank_stride;
    size_t window_words = bank_window / sizeof(uint32_t);
    const uint32_t patterns[2] = {0x55555555UL, 0xAAAAAAAAUL};
    for (int p = 0; p < 2; p++) {
        uint32_t pat = patterns[p];
        for (size_t offset = 0; offset + bank_window <= span; offset += bank_stride) {
            volatile uint32_t *blk = (volatile uint32_t *)(raw_buf + offset);
            for (size_t i = 0; i < window_words; i++) {
                blk[i] = pat;
            }
            psram_dcache_wb_inv(raw_buf + offset, bank_window);
        }
        for (size_t offset = 0; offset + bank_window <= span; offset += bank_stride) {
            volatile uint32_t *blk = (volatile uint32_t *)(raw_buf + offset);
            for (size_t i = 0; i < window_words; i++) {
                if (blk[i] != pat) {
                    ESP_LOGE(TAG, "Cold-boot PSRAM self-test FAIL (0x%08lx) at offset 0x%zx+%zu",
                             (unsigned long)pat, offset, i * 4);
                    err = ESP_FAIL;
                    goto done;
                }
            }
        }
    }

    /* Pass 3: Cross-bank unique address-dependent pattern (detects bank aliasing) */
    for (size_t offset = 0; offset + bank_window <= span; offset += bank_stride) {
        volatile uint32_t *blk = (volatile uint32_t *)(raw_buf + offset);
        for (size_t i = 0; i < window_words; i++) {
            blk[i] = (uint32_t)((offset + i * 4) ^ 0xA5A55A5AUL);
        }
        psram_dcache_wb_inv(raw_buf + offset, bank_window);
    }
    for (size_t offset = 0; offset + bank_window <= span; offset += bank_stride) {
        volatile uint32_t *blk = (volatile uint32_t *)(raw_buf + offset);
        for (size_t i = 0; i < window_words; i++) {
            uint32_t exp = (uint32_t)((offset + i * 4) ^ 0xA5A55A5AUL);
            if (blk[i] != exp) {
                ESP_LOGE(TAG, "Cold-boot PSRAM self-test FAIL (addr) at offset 0x%zx+%zu",
                         offset, i * 4);
                err = ESP_FAIL;
                goto done;
            }
        }
    }

done:
    heap_caps_free(raw_buf);
    int64_t elapsed_ms = (esp_timer_get_time() - t0_us) / 1000;
    g_psram_selftest_status = (err == ESP_OK) ? 1 : -1;
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Cold-boot PSRAM self-test PASS (D-Cache WB+Inv): size=%zu MB, span=%u KB (%u banks x %u KB + A2..A22) in %lld ms",
                 psram_size / (1024 * 1024),
                 (unsigned)(span / 1024),
                 (unsigned)banks_tested,
                 (unsigned)(bank_window / 1024),
                 (long long)elapsed_ms);
    }
    return err;
}

const char *system_get_psram_selftest_str(void)
{
    if (g_psram_selftest_status > 0) {
        return "PASS";
    }
    if (g_psram_selftest_status < 0) {
        return "FAIL";
    }
    return "N/A";
}

/**
 * System get time delta.
 */
int system_get_time_delta()
{
    return time_delta;
}

/**
 * System get ntp sync flag.
 */
int system_get_ntp_sync_flag()
{
    return ntp_sync_flag;
}

/**
 * Set system time and timezone
 * @param tAttr Time attributes containing timestamp and timezone
 * @return ESP_OK on success
 */
esp_err_t system_set_time(timeAttr_t *tAttr)
{
    time_t t_of_day = tAttr->ts;
    char buf[64];

    // Get timezone from config if not provided
    if (strlen(tAttr->tz) == 0) {
        cfg_get_timezone(tAttr->tz);
    }
    
    ESP_LOGI(TAG, "set timezone: %s", tAttr->tz);
    if (system_set_timezone(tAttr->tz) == ESP_OK) {
        cfg_set_timezone(tAttr->tz);  // Persist timezone to config
    }

    // Set system time
    struct timeval epoch = {t_of_day, 0};
    settimeofday(&epoch, NULL);

    /* Keep external PCF8563T (hw-v2.0) synchronized immediately so soft restart,
     * power loss, or timezone changes never roll back manual/browser time. */
    atomic_store(&s_rtc_sync_pending, true);
    if (board_has_ext_rtc() && board_rtc_online()) {
        if (rtc_sync_from_system() == ESP_OK) {
            atomic_store(&s_rtc_sync_pending, false);
        }
    }

    // Log the new time
    struct tm tm_now;
    localtime_r(&t_of_day, &tm_now);
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm_now);
    ESP_LOGI(TAG, "Sync clock to: %s", buf);
    return ESP_OK;
}

/**
 * Get current system time and timezone
 * @param tAttr Output parameter for time attributes
 * @return ESP_OK
 */
esp_err_t system_get_time(timeAttr_t *tAttr)
{
    char *tz = getenv("TZ");
    memset(tAttr, 0, sizeof(timeAttr_t));
    tAttr->ts = time(NULL);  // Get current timestamp
    
    // Copy timezone if set
    if (tz) {
        strncpy(tAttr->tz, tz, sizeof(tAttr->tz));
    }
    return ESP_OK;
}

/**
 * Set system timezone
 * @param tz Timezone string in POSIX format
 * @return ESP_OK
 */
esp_err_t system_set_timezone(const char *tz)
{
    setenv("TZ", tz, 1);  // Set timezone environment variable
    tzset();              // Apply timezone change
    return ESP_OK;
}

/**
 * Get firmware version string
 * @return Version string from app description
 */
const char *system_get_version()
{
    const esp_app_desc_t *desc = esp_app_get_description();
    return desc->version;
}

/**
 * Reset system configuration and storage
 * Erases all user settings and formats storage
 */
void system_reset()
{
    cfg_user_erase_all();  // Clear all configuration
    storage_clear_jpg_file(); // Clear jpg files
}

/**
 * Restart the system
 */
void system_restart()
{
    system_ntp_stop_and_wait(1000);
    if (board_has_ext_rtc() && board_rtc_online() &&
        (atomic_exchange(&s_rtc_sync_pending, false) || ntp_sync_flag != 0)) {
        camera_close();
        (void)rtc_sync_from_system();
    }
    esp_restart();  // ESP32 system restart
}

/**
 * Get system restart reason
 * @return Restart reason code
 */
rstReason_e system_restart_reasons()
{
    int reason = esp_reset_reason();
    switch (reason) {
        case ESP_RST_POWERON:
            return RST_POWER_ON;     // Power-on reset
        case ESP_RST_SW:
            return RST_SOFTWARE;     // Software reset
        case ESP_RST_DEEPSLEEP:
            return RST_DEEP_SLEEP;   // Wake from deep sleep
        default:
            ESP_LOGW(TAG, "unknown wakeup reason [%d]", reason);
            return RST_POWER_ON;     // Default to power-on
    }
}

/**
 * Print memory usage information
 * Shows both internal and SPI RAM heap usage
 */
void system_show_meminfo()
{
    ESP_LOGI(TAG, "show meminfo:");
    heap_caps_print_heap_info(MALLOC_CAP_INTERNAL);  // Internal RAM
    heap_caps_print_heap_info(MALLOC_CAP_SPIRAM);    // SPI RAM
}

/**
 * Print RTOS task information
 * Shows heap summary and per-task stack high water mark, priority, run time and CPU ratio
 */
void system_show_taskinfo()
{
    /* Same heap as xPortGetFreeHeapSize(): internal RAM only, no SPI RAM */
    const uint32_t heap_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    uint32_t total_run_time = 0;
    UBaseType_t task_num = uxTaskGetNumberOfTasks();
    TaskStatus_t *status = malloc(task_num * sizeof(TaskStatus_t));

    if (status == NULL) {
        ESP_LOGE(TAG, "task info: no memory for %u tasks", (unsigned)task_num);
        return;
    }
    /* Returns 0 when a task was created between the count and the snapshot */
    task_num = uxTaskGetSystemState(status, task_num, &total_run_time);
    if (task_num == 0) {
        ESP_LOGE(TAG, "task info: task list changed, retry");
        free(status);
        return;
    }

    /* Sort by task number so tasks are listed in creation order */
    for (UBaseType_t i = 1; i < task_num; i++) {
        TaskStatus_t cur = status[i];
        UBaseType_t j = i;
        for (; j > 0 && status[j - 1].xTaskNumber > cur.xTaskNumber; j--) {
            status[j] = status[j - 1];
        }
        status[j] = cur;
    }

    printf("   ###############################System Status###############################\n");
    printf("   [TotalRam:%u Byte  RemainRam:%u Byte  MinRam:%u Byte  TaskNum:%u  RunTime:%ums]\n",
           (unsigned)heap_caps_get_total_size(heap_caps), (unsigned)heap_caps_get_free_size(heap_caps),
           (unsigned)heap_caps_get_minimum_free_size(heap_caps), (unsigned)task_num,
           (unsigned)(total_run_time / 1000));
    printf("   %-16s  %-15s  %-8s  %-11s  %s\n",
           "TaskName", "MinStack(Byte)", "Priority", "RunTime(ms)", "Ratio(%)");
    for (UBaseType_t i = 0; i < task_num; i++) {
        printf("   %-16s  %-15u  %-8u  %-11u  %.2f %%\n", status[i].pcTaskName,
               (unsigned)status[i].usStackHighWaterMark, (unsigned)status[i].uxCurrentPriority,
               (unsigned)(status[i].ulRunTimeCounter / 1000),
               total_run_time ? (double)status[i].ulRunTimeCounter * 100.0 / total_run_time : 0.0);
    }
#if !CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    printf("   RunTime/Ratio unavailable: CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS is off\n");
#else
    /* The run time counter is a 32-bit us tick, it wraps about 71.6 minutes after boot */
    if (esp_timer_get_time() >> 32) {
        printf("   RunTime/Ratio counters have overflowed (uptime > 71.6 min), reboot for accurate values\n");
    }
#endif
    printf("   ###########################################################################\n");

    free(status);
}

/**
 * Print heap usage summary, optionally attributed per owning task
 * @param by_task Also print per-task allocation totals (needs CONFIG_HEAP_TASK_TRACKING)
 */
void system_show_heapinfo(bool by_task)
{
    const uint32_t heap_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

    printf("   [Internal] total:%u  free:%u  min:%u  largest:%u\n",
           (unsigned)heap_caps_get_total_size(heap_caps), (unsigned)heap_caps_get_free_size(heap_caps),
           (unsigned)heap_caps_get_minimum_free_size(heap_caps), (unsigned)heap_caps_get_largest_free_block(heap_caps));
    printf("   [DMA]      total:%u  free:%u  min:%u  largest:%u\n",
           (unsigned)heap_caps_get_total_size(MALLOC_CAP_DMA), (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_DMA), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
    printf("   [SPIRAM]   total:%u  free:%u  min:%u  largest:%u\n",
           (unsigned)heap_caps_get_total_size(MALLOC_CAP_SPIRAM), (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));

#if !CONFIG_HEAP_TASK_TRACKING
    if (by_task) {
        printf("   per-task heap stats unavailable: CONFIG_HEAP_TASK_TRACKING is off\n");
    }
#else
    if (!by_task) {
        return;
    }

    /* +8 slack: totals also track tasks that allocated before the scheduler */
    size_t capacity = uxTaskGetNumberOfTasks() + 8;
    heap_task_totals_t *totals = malloc(capacity * sizeof(*totals));
    if (totals == NULL) {
        ESP_LOGE(TAG, "heap info: no memory for %u totals", (unsigned)capacity);
        return;
    }
    memset(totals, 0, capacity * sizeof(*totals));

    size_t num_totals = 0;
    heap_task_info_params_t params = {
        /* first-match partitioning: [0] internal, [1] SPIRAM */
        .caps = { MALLOC_CAP_INTERNAL, MALLOC_CAP_SPIRAM, 0, 0 },
        .mask = { MALLOC_CAP_INTERNAL, MALLOC_CAP_SPIRAM, 0, 0 },
        .totals = totals,
        .num_totals = &num_totals,
        .max_totals = capacity,
    };
    heap_caps_get_per_task_info(&params);

    /* Sort by internal usage descending so the biggest consumer comes first */
    for (size_t i = 1; i < num_totals; i++) {
        heap_task_totals_t cur = totals[i];
        size_t j = i;
        for (; j > 0 && totals[j - 1].size[0] < cur.size[0]; j--) {
            totals[j] = totals[j - 1];
        }
        totals[j] = cur;
    }

    printf("   %-16s  %12s  %7s  %12s  %7s\n",
           "TaskName", "Internal(B)", "Blocks", "SPIRAM(B)", "Blocks");
    for (size_t i = 0; i < num_totals; i++) {
        if (totals[i].size[0] == 0 && totals[i].size[1] == 0) {
            continue; /* task owns nothing */
        }
        printf("   %-16s  %12u  %7u  %12u  %7u\n",
               totals[i].task ? pcTaskGetName(totals[i].task) : "Pre-Scheduler",
               (unsigned)totals[i].size[0], (unsigned)totals[i].count[0],
               (unsigned)totals[i].size[1], (unsigned)totals[i].count[1]);
    }
    free(totals);
#endif
}

/**
 * Execute scheduled system tasks
 * Performs time sync, firmware updates, and cloud platform operations
 * based on current platform configuration
 */
void system_schedule_todo()
{
    if (wifi_sta_is_connected() || netModule_is_cat1()) {
        ESP_LOGI(TAG, "NTP Synchronizing");
        if (system_ntp_time(true) == ESP_FAIL) {
            ESP_LOGI(TAG, "NTP Failed");
        }
    }
    sleep_set_last_schedule_time(time(NULL));
    sleep_set_event_bits(SLEEP_SCHEDULE_DONE_BIT);  // Signal completion
}

/**
 * Execute upload tasks
 * Triggers storage upload process for scheduled upload mode
 */
void system_upload_todo()
{
    uploadAttr_t upload;
    esp_err_t ret = cfg_get_upload_attr(&upload);
    
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get upload configuration: %s", esp_err_to_name(ret));
        return;
    }
    
    ESP_LOGI(TAG, "Upload task - Mode: %d, TimedCount: %d", 
             upload.uploadMode, upload.timedCount);
    
    switch (upload.uploadMode) {
        case 0:
            // Instant upload mode - uploads happen immediately after capture
            ESP_LOGI(TAG, "Instant upload mode - no scheduled action needed");
            break;
            
        case 1:
            // Scheduled upload mode - trigger storage upload
            ESP_LOGI(TAG, "Triggering scheduled storage upload");
            storage_upload_start();
            // Update last upload time
            sleep_set_last_upload_time(time(NULL));
            break;
            
        default:
            ESP_LOGW(TAG, "Unknown upload mode: %d", upload.uploadMode);
            break;
    }
}

esp_err_t system_set_ntp_sync(ntpSync_t *ntp_sync)
{
    cfg_set_ntp_sync(ntp_sync->enable);
    return ESP_OK;
}

esp_err_t system_get_ntp_sync(ntpSync_t *ntp_sync)
{
    cfg_get_ntp_sync(&ntp_sync->enable);
    return ESP_OK;
}

bool system_is_ntp_sync_enable()
{
    ntpSync_t ntp_sync;
    system_get_ntp_sync(&ntp_sync);
    return ntp_sync.enable == 1;
}


/* *
 * Set temporary mode
 * @param mode Mode to set
 */
void system_set_temporary_mode(modeSel_e mode)
{
    g_tmpMode = mode;
}

void system_set_temporary_mode_and_restart(modeSel_e mode)
{
    system_set_temporary_mode(mode);
    system_restart();
}
/**
 * Get temporary mode
 * @return Temporary mode
 */
modeSel_e system_get_temporary_mode(void)
{
    modeSel_e mode = g_tmpMode;
    g_tmpMode = MODE_UNDEFINED;
    return mode;
}
