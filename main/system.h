#ifndef __SYSTEM_H__
#define __SYSTEM_H__

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "sleep.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CAPTURE_ERROR_THRESHOLD_S 60 // The allowed capture error time value, in seconds
/**
 * System operation modes
 */
typedef enum modeSel {
    MODE_UNDEFINED = -1, ///< Undefined mode
    MODE_SLEEP = 0,    ///< Low-power sleep mode
    MODE_SNAPSHOT,     ///< Snapshot mode
    MODE_CONFIG,       ///< Configuration mode
    MODE_SCHEDULE,     ///< Scheduled tasks mode
    MODE_UPLOAD,       ///< Upload mode
} modeSel_e;

/**
 * System restart reasons
 */
typedef enum rstReason {
    RST_POWER_ON = 0,  ///< Power-on reset
    RST_SOFTWARE,      ///< Software-triggered reset
    RST_DEEP_SLEEP,    ///< Wake from deep sleep
} rstReason_e;

/**
 * Snapshot trigger types
 */
typedef enum snapType {
    SNAP_UNDEFINED = 'U',  ///< Undefined snapshot type
    SNAP_TIMER = 'T',      ///< Timer-triggered snapshot
    SNAP_BUTTON = 'B',     ///< Button-triggered snapshot
    SNAP_ALARMIN = 'A',    ///< Alarm-triggered snapshot
    SNAP_PIR = 'P',        ///< PIR-triggered snapshot
    SNAP_DEBUG = 'D',      ///< Debug-triggered snapshot
} snapType_e;

/**
 * Data source types
 */
typedef enum cameaFrom {
    FROM_CAMERA = 0,   ///< Data from camera
    FROM_STORAGE = 1,  ///< Data from storage
    FROM_UNDEFINED,    ///< Unknown data source
} cameaFrom_e;

/**
 * Node event status
 */
typedef enum nodeEvent {
    EVENT_FAIL = -1,   ///< Operation failed
    EVENT_OK = 0,      ///< Operation succeeded
} nodeEvent_e;

/**
 * Queue node structure for inter-task communication
 */
typedef struct queueNode {
    snapType_e type;           ///< Snapshot type
    cameaFrom_e from;          ///< Data source
    uint64_t pts;              ///< Timestamp in milliseconds
    void (*free_handler)(struct queueNode *node, nodeEvent_e event); ///< Cleanup handler
    void *data;                ///< Data pointer
    size_t len;                ///< Data length
    char ntp_sync_flag;        ///< Check whether there is a flag for ntp synchronization. If not, the timestamp will be corrected during upload.
} queueNode_t;

/**
 * Time attributes structure
 */
typedef struct timeAttr {
    char tz[64];       ///< Timezone in POSIX format
    uint64_t ts;       ///< UTC timestamp in seconds
} timeAttr_t;

/**
 * NTP synchronization attributes structure
 */
typedef struct ntpSync {
    uint8_t enable;
} ntpSync_t;

extern modeSel_e main_mode;
/**
 * Set system time
 * @param tAttr Time attributes to set
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t system_set_time(timeAttr_t *tAttr);

/**
 * System get time delta.
 */
int system_get_time_delta();

/**
 * Initialize NTP synchronization primitives (call single-threaded in common_init).
 */
void system_ntp_init(void);

/**
 * Check whether periodic NTP sync is currently enabled and due.
 */
bool system_needs_ntp_sync(void);

/**
 * Mark external PCF8563T RTC as needing sync from system clock.
 */
void system_mark_rtc_sync_pending(void);

/**
 * Atomically read and clear the pending external-RTC sync flag.
 */
bool system_consume_rtc_sync_pending(void);

/**
 * Returns true if cold-boot PSRAM self-test explicitly failed.
 */
bool system_psram_selftest_failed(void);

/**
 * System get ntp sync flag.
 */
int system_get_ntp_sync_flag();

/**
 * Get current system time
 * @param tAttr Output parameter for time attributes
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t system_get_time(timeAttr_t *tAttr);

/**
 * Set system timezone
 * @param tz Timezone string in POSIX format
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t system_set_timezone(const char *tz);

/**
 * Sync time with NTP server
 * @param force_sync If true, force synchronization even if NTP synchronization is disabled  
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t system_ntp_time(bool force_sync);

/**
 * Trigger NTP time synchronization asynchronously without blocking the caller
 * (e.g. ip_event_handler). Returns immediately if NTP is disabled or already
 * synchronized within the last 24h.
 * @param force_sync If true, force synchronization even if NTP synchronization is disabled
 */
void system_ntp_time_async(bool force_sync);

/**
 * Request any in-flight async NTP sync task to stop and wait until it has
 * deinitialized SNTP and exited. Returns immediately if no async NTP task is running.
 */
void system_ntp_stop_and_wait(uint32_t timeout_ms);

/**
 * Wait for an in-flight async NTP sync task to finish naturally (without aborting it).
 * Used when network was brought up specifically for NTP sync (e.g. uploadMode == 1).
 */
void system_ntp_wait_done(uint32_t timeout_ms);

/**
 * Run a non-destructive cold-boot PSRAM self-test covering initialization,
 * capacity (>= 8 MB), power-of-two address-line aliasing (A0..A22), and
 * multi-bank stride write/readback verification. Result is persisted in RTC RAM.
 * @return ESP_OK on pass, error code otherwise
 */
esp_err_t system_psram_cold_boot_selftest(void);

/**
 * Human-readable status of the cold-boot PSRAM self-test ("PASS", "FAIL", "N/A").
 */
const char *system_get_psram_selftest_str(void);

/**
 * Get firmware version string
 * @return Version string
 */
const char *system_get_version();

/**
 * Reset the system
 */
void system_reset();

/**
 * Restart the system
 */
void system_restart();

/**
 * Get system restart reason
 * @return Restart reason code
 */
rstReason_e system_restart_reasons();

/**
 * Print memory usage information
 */
void system_show_meminfo();

/**
 * Print RTOS task information
 * Shows heap summary and per-task stack high water mark, priority, run time and CPU ratio
 */
void system_show_taskinfo();

/**
 * Print heap usage summary
 * @param by_task Also print per-task allocation totals (needs CONFIG_HEAP_TASK_TRACKING)
 */
void system_show_heapinfo(bool by_task);

/**
 * Execute scheduled tasks
 */
void system_schedule_todo();

/**
 * Execute upload tasks
 */
void system_upload_todo();

/**
 * Add ping command to console
 */
void add_ping_cmd(void);

/**
 * Get the current system mode
 * @return modeSel_e
 */
modeSel_e system_get_mode(void);

/**
 * Set NTP synchronization
 * @param ntp_sync NTP synchronization attributes
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t system_set_ntp_sync(ntpSync_t *ntp_sync);

/**
 * Get NTP synchronization
 * @param ntp_sync NTP synchronization attributes
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t system_get_ntp_sync(ntpSync_t *ntp_sync);

/**
 * Check if NTP synchronization is enabled
 * @return true if enabled, false otherwise
 */
bool system_is_ntp_sync_enable();

/**
 * Set temporary mode
 * @param mode Mode to set
 */
void system_set_temporary_mode(modeSel_e mode);

/**
 * Get temporary mode
 * @return Temporary mode
 */

modeSel_e system_get_temporary_mode(void);

/**
 * Set temporary mode and restart
 * @param mode Mode to set
 */
void system_set_temporary_mode_and_restart(modeSel_e mode);
#ifdef __cplusplus
}
#endif

#endif /* __SYSTEM_H__ */
