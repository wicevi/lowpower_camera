/**
 * @file board_hw.c
 * @brief Runtime board hardware revision detection (Policy A: dev:hardVer single source of truth)
 *
 * Detection state machine:
 * - Layer 1 (Deep-sleep RTC cache): ESP_RST_DEEPSLEEP + valid magic/checksum -> 0ms reuse
 * - Layer 2 (dev:hardVer classification):
 *   - MAJOR_2 (v2/V2/2.): trust permanently as hw-v2.0 (rtc_online=true), zero probe, never downgrade
 *   - MAJOR_1 (calibrated V1.x other than generic V1.0) & rst != ESP_RST_POWERON:
 *     always run GPIO3 high-Z pre-check (~5ms, zero GPIO42 power); fast-trust hw-v1.2 ONLY if IO3=LOW;
 *     if IO3=HIGH, immediately fall through to full PCF8563T probe & hw-v2.0 correction/safeguard
 *   - UNSPECIFIED (empty / "undefined" / generic "V1.0" / "1.0") / CUSTOM_OTHER / (MAJOR_1 & ESP_RST_POWERON):
 *     run full safe probe (IO3 high-Z + IO42 20ms + PCF8563T I2C)
 *     - PCF8563T found -> hw-v2.0 (rtc_online=true); populate/correct dev:hardVer="V2.0" for UNSPECIFIED/MAJOR_1
 *     - PCF8563T not found & IO3=HIGH -> safe lock hw-v2.0 (rtc_online=false), never drive GPIO3 HIGH, never write "V1.2"
 *     - PCF8563T not found & IO3=LOW  -> hw-v1.2 (rtc_online=false); populate/normalize dev:hardVer="V1.2" if UNSPECIFIED
 */

#include "board_hw.h"

#include <ctype.h>
#include <string.h>
#include <strings.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_log.h"
#include "esp_system.h"
#include "config.h"
#include "rtc_pcf8563.h"

#define TAG "-->BOARD_HW"

/* Fixed probe pins derived from ACM12-01-V2_0 schematic */
#define PROBE_IO3_PIN           GPIO_NUM_3
#define PROBE_CAM_PWR_V2_PIN    GPIO_NUM_42
#define PROBE_RTC_SDA_PIN       GPIO_NUM_4
#define PROBE_RTC_SCL_PIN       GPIO_NUM_5
#define PROBE_IO3_SETTLE_MS     5
#define PROBE_CAM_PWR_RAMP_MS   20

#if CONFIG_SCCB_HARDWARE_I2C_PORT1
#define BOARD_RTC_I2C_PORT      I2C_NUM_1
#else
#define BOARD_RTC_I2C_PORT      I2C_NUM_0
#endif

/* Layer-1 deep sleep RTC memory cache */
#define BOARD_HW_RTC_MAGIC      0x4E453130UL /* "NE10" */

typedef enum {
    HARDVER_UNSPECIFIED = 0,
    HARDVER_MAJOR_1,
    HARDVER_MAJOR_2,
    HARDVER_CUSTOM_OTHER,
} hardver_class_t;

typedef enum {
    DETECT_REASON_UNKNOWN = 0,
    DETECT_REASON_DEEPSLEEP_CACHE,
    DETECT_REASON_HARDVER_V2_TRUST,
    DETECT_REASON_HARDVER_V1_FAST,
    DETECT_REASON_PCF8563_PROBE,
    DETECT_REASON_V2_SAFEGUARD_IO3_HIGH,
    DETECT_REASON_V1_2_CONFIRMED,
} board_detect_reason_t;

typedef struct {
    uint32_t magic;
    uint32_t hw_ver;
    uint32_t rtc_online;
    uint32_t reason;
    uint32_t inv_checksum;
} board_hw_rtc_cache_t;

static RTC_DATA_ATTR board_hw_rtc_cache_t s_rtc_cache;

/*
 * Safe boot default: hw-v2.0 pinout with rtc_online=false so GPIO3 can never
 * be driven as push-pull output even if an accessor is called prematurely.
 */
static board_hw_config_t s_board_hw = {
    .version          = HW_VER_V2_0,
    .has_ext_rtc      = true,
    .rtc_online       = false,
    .sensor_power_io  = 42,
    .camera_power_io  = 42,
    .light_power_io   = 42,
    .battery_power_io = 42,
    .tf_power_io      = 48,
    .usb_power_io     = 42,
    .rtc_int_io       = 3,
    .rtc_sda_io       = 4,
    .rtc_scl_io       = 5,
    .rtc_i2c_port     = BOARD_RTC_I2C_PORT,
};

static board_detect_reason_t s_detect_reason = DETECT_REASON_UNKNOWN;

static uint32_t rtc_cache_calc_inv_checksum(const board_hw_rtc_cache_t *c)
{
    return ~(c->magic ^ c->hw_ver ^ c->rtc_online ^ c->reason);
}

static bool rtc_cache_is_valid(const board_hw_rtc_cache_t *c)
{
    if (c->magic != BOARD_HW_RTC_MAGIC) {
        return false;
    }
    if (c->hw_ver != HW_VER_V1_2 && c->hw_ver != HW_VER_V2_0) {
        return false;
    }
    if (c->rtc_online > 1U) {
        return false;
    }
    return (c->inv_checksum == rtc_cache_calc_inv_checksum(c));
}

static void rtc_cache_store(board_hw_ver_t ver, bool rtc_online, board_detect_reason_t reason)
{
    s_rtc_cache.magic = BOARD_HW_RTC_MAGIC;
    s_rtc_cache.hw_ver = (uint32_t)ver;
    s_rtc_cache.rtc_online = rtc_online ? 1U : 0U;
    s_rtc_cache.reason = (uint32_t)reason;
    s_rtc_cache.inv_checksum = rtc_cache_calc_inv_checksum(&s_rtc_cache);
}

static void apply_board_profile(board_hw_ver_t ver, bool rtc_online)
{
    if (ver == HW_VER_V1_2) {
        s_board_hw.version          = HW_VER_V1_2;
        s_board_hw.has_ext_rtc      = false;
        s_board_hw.rtc_online       = false;
        s_board_hw.sensor_power_io  = 3;
        s_board_hw.camera_power_io  = 3;
        s_board_hw.light_power_io   = 3;
        s_board_hw.battery_power_io = 3;
        s_board_hw.tf_power_io      = 42;
        s_board_hw.usb_power_io     = 3;
        s_board_hw.rtc_int_io       = -1;
        s_board_hw.rtc_sda_io       = -1;
        s_board_hw.rtc_scl_io       = -1;
        s_board_hw.rtc_i2c_port     = BOARD_RTC_I2C_PORT;
    } else {
        s_board_hw.version          = HW_VER_V2_0;
        s_board_hw.has_ext_rtc      = true;
        s_board_hw.rtc_online       = rtc_online;
        s_board_hw.sensor_power_io  = 42;
        s_board_hw.camera_power_io  = 42;
        s_board_hw.light_power_io   = 42;
        s_board_hw.battery_power_io = 42;
        s_board_hw.tf_power_io      = 48;
        s_board_hw.usb_power_io     = 42;
        s_board_hw.rtc_int_io       = 3;
        s_board_hw.rtc_sda_io       = 4;
        s_board_hw.rtc_scl_io       = 5;
        s_board_hw.rtc_i2c_port     = BOARD_RTC_I2C_PORT;
    }
}

/*
 * Check whether hw_str contains major version token "<v|V><digit>" or standalone "<digit>."
 * not preceded by a digit or '.' (e.g. "V1.2.0" matches major '1', NOT major '2').
 */
static bool hardver_matches_major(const char *hw_str, char major_digit)
{
    for (size_t i = 0; hw_str[i] != '\0'; i++) {
        if ((hw_str[i] == 'v' || hw_str[i] == 'V') && hw_str[i + 1] == major_digit) {
            return true;
        }
        if (hw_str[i] == major_digit && hw_str[i + 1] == '.') {
            if (i == 0 || (!isdigit((unsigned char)hw_str[i - 1]) && hw_str[i - 1] != '.')) {
                return true;
            }
        }
    }
    return false;
}

static bool hardver_is_generic_v1_0(const char *hw_str)
{
    while (*hw_str == ' ' || *hw_str == '\t') {
        hw_str++;
    }
    if (*hw_str == 'v' || *hw_str == 'V') {
        hw_str++;
    }
    if (hw_str[0] == '1' && hw_str[1] == '.' && hw_str[2] == '0') {
        const char *tail = hw_str + 3;
        while (*tail == ' ' || *tail == '\t') {
            tail++;
        }
        return (*tail == '\0');
    }
    return false;
}

static hardver_class_t classify_hardver(const char *hw_str)
{
    if (!hw_str || hw_str[0] == '\0' || strcasecmp(hw_str, "undefined") == 0 ||
        hardver_is_generic_v1_0(hw_str)) {
        return HARDVER_UNSPECIFIED;
    }
    if (hardver_matches_major(hw_str, '2')) {
        return HARDVER_MAJOR_2;
    }
    if (hardver_matches_major(hw_str, '1')) {
        return HARDVER_MAJOR_1;
    }
    return HARDVER_CUSTOM_OTHER;
}

/*
 * Safe probe Step A: High-Z pre-check of GPIO3 before driving any power rail.
 * - hw-v2.0: GPIO3 has external 1M ohm pull-up (R99) to constant 3V3 -> reads HIGH when /INT idle
 * - hw-v1.2: GPIO3 has external ~33.3k ohm pull-down to GND -> reads LOW
 * Internal pull-up and pull-down MUST both be disabled so internal ~45k pulldown cannot
 * overpower the 1M external pull-up on hw-v2.0.
 */
static bool probe_io3_high_z(void)
{
    rtc_gpio_hold_dis(PROBE_IO3_PIN);
    rtc_gpio_pullup_dis(PROBE_IO3_PIN);
    rtc_gpio_pulldown_dis(PROBE_IO3_PIN);
    rtc_gpio_deinit(PROBE_IO3_PIN);

    gpio_config_t io3_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = BIT64(PROBE_IO3_PIN),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&io3_cfg);

    vTaskDelay(pdMS_TO_TICKS(PROBE_IO3_SETTLE_MS));
    int level = gpio_get_level(PROBE_IO3_PIN);
    return (level != 0);
}

/*
 * Safe probe Step B: Power IO42 HIGH for 20ms (3V3_DOVDD slow-start), run safe
 * short-timeout PCF8563T probe on I2C1 (with 9-clock recovery and dual-low fast-fail),
 * then immediately drive IO42 LOW (I2C driver already uninstalled inside probe).
 */
static bool probe_pcf8563_with_io42_power(void)
{
    gpio_config_t pwr_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = BIT64(PROBE_CAM_PWR_V2_PIN),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&pwr_cfg);
    gpio_set_level(PROBE_CAM_PWR_V2_PIN, 1);

    /* Wait for 3V3_DOVDD slow-start (R36=10k, C31=0.1uF) to power I2C pull-ups R21/R22 */
    vTaskDelay(pdMS_TO_TICKS(PROBE_CAM_PWR_RAMP_MS));

    esp_err_t probe_ret = rtc_pcf8563_probe(BOARD_RTC_I2C_PORT, PROBE_RTC_SDA_PIN, PROBE_RTC_SCL_PIN);

    /* Always power down IO42 immediately after probe */
    gpio_set_level(PROBE_CAM_PWR_V2_PIN, 0);

    return (probe_ret == ESP_OK);
}

const char *board_hw_version_str(void)
{
    switch (s_board_hw.version) {
        case HW_VER_V1_2:
            return "hw-v1.2";
        case HW_VER_V2_0:
            return "hw-v2.0";
        default:
            return "unknown";
    }
}

const char *board_hw_detect_reason_str(void)
{
    switch (s_detect_reason) {
        case DETECT_REASON_DEEPSLEEP_CACHE:
            return "rtc_deepsleep_cache";
        case DETECT_REASON_HARDVER_V2_TRUST:
            return "dev_hardVer_v2_trust";
        case DETECT_REASON_HARDVER_V1_FAST:
            return "dev_hardVer_v1_fast";
        case DETECT_REASON_PCF8563_PROBE:
            return "pcf8563_i2c_probe";
        case DETECT_REASON_V2_SAFEGUARD_IO3_HIGH:
            return "v2_safeguard_io3_high";
        case DETECT_REASON_V1_2_CONFIRMED:
            return "v1.2_no_rtc_confirmed";
        default:
            return "unknown";
    }
}

static StaticSemaphore_t s_i2c1_mutex_buf;
static SemaphoreHandle_t s_i2c1_mutex = NULL;
static portMUX_TYPE s_i2c1_init_mux = portMUX_INITIALIZER_UNLOCKED;

static void board_i2c1_mutex_ensure(void)
{
    if (s_i2c1_mutex == NULL) {
        portENTER_CRITICAL(&s_i2c1_init_mux);
        if (s_i2c1_mutex == NULL) {
            s_i2c1_mutex = xSemaphoreCreateMutexStatic(&s_i2c1_mutex_buf);
        }
        portEXIT_CRITICAL(&s_i2c1_init_mux);
    }
}

void board_i2c1_lock(void)
{
    board_i2c1_mutex_ensure();
    if (s_i2c1_mutex != NULL) {
        xSemaphoreTake(s_i2c1_mutex, portMAX_DELAY);
    }
}

void board_i2c1_unlock(void)
{
    if (s_i2c1_mutex != NULL) {
        xSemaphoreGive(s_i2c1_mutex);
    }
}

void board_hw_init(void)
{
    board_i2c1_mutex_ensure();
    esp_reset_reason_t rst = esp_reset_reason();

    /* Layer 1: Deep-sleep RTC memory cache hit (0ms, zero NVS/I2C/GPIO42) */
    if (rst == ESP_RST_DEEPSLEEP && rtc_cache_is_valid(&s_rtc_cache)) {
        board_hw_ver_t cached_ver = (board_hw_ver_t)s_rtc_cache.hw_ver;
        bool cached_rtc_online = (s_rtc_cache.rtc_online != 0U);
        apply_board_profile(cached_ver, cached_rtc_online);
        s_detect_reason = DETECT_REASON_DEEPSLEEP_CACHE;

        ESP_LOGI(TAG, "Board HW: %s (cache hit, rtc_online=%s, sensor_pwr=GPIO%d, tf_pwr=GPIO%d, rtc_int=%d)",
                 board_hw_version_str(),
                 s_board_hw.rtc_online ? "true" : "false",
                 s_board_hw.sensor_power_io,
                 s_board_hw.tf_power_io,
                 s_board_hw.rtc_int_io);
        return;
    }

    /* Layer 2: Read and classify factory dev:hardVer (single source of truth) */
    deviceInfo_t device;
    cfg_get_device_info(&device);
    hardver_class_t ver_class = classify_hardver(device.hardVersion);

    board_hw_ver_t detected_ver = HW_VER_V2_0;
    bool rtc_online = false;
    board_detect_reason_t reason = DETECT_REASON_UNKNOWN;
    bool probed = false;
    bool io3_high = false;

    bool need_full_probe = false;
    bool io3_checked = false;

    if (ver_class == HARDVER_MAJOR_2) {
        /* Permanently trust V2.x: zero probe, never downgrade, keep original factory string */
        detected_ver = HW_VER_V2_0;
        rtc_online = true;
        reason = DETECT_REASON_HARDVER_V2_TRUST;
    } else if (ver_class == HARDVER_MAJOR_1 && rst != ESP_RST_POWERON) {
        /*
         * Calibrated V1.x (non-V1.0) on soft/OTA reboot:
         * Always run GPIO3 high-Z pre-check (~5ms, zero GPIO42 power).
         * Fast-trust hw-v1.2 ONLY if GPIO3 reads LOW; if HIGH, escalate to full probe.
         */
        io3_high = probe_io3_high_z();
        io3_checked = true;
        if (!io3_high) {
            detected_ver = HW_VER_V1_2;
            rtc_online = false;
            reason = DETECT_REASON_HARDVER_V1_FAST;
        } else {
            ESP_LOGW(TAG, "dev:hardVer='%s' on non-cold boot but GPIO3=HIGH -> escalating to full RTC probe",
                     device.hardVersion);
            need_full_probe = true;
        }
    } else {
        /* UNSPECIFIED (empty/undefined/V1.0) / CUSTOM_OTHER / (MAJOR_1 on cold power-on) */
        need_full_probe = true;
    }

    if (need_full_probe) {
        probed = true;
        if (!io3_checked) {
            io3_high = probe_io3_high_z();
        }
        bool rtc_probe_ok = probe_pcf8563_with_io42_power();

        if (rtc_probe_ok) {
            detected_ver = HW_VER_V2_0;
            rtc_online = true;
            reason = DETECT_REASON_PCF8563_PROBE;

            if (ver_class == HARDVER_UNSPECIFIED || ver_class == HARDVER_MAJOR_1) {
                char prev_ver[MAX_LEN_16];
                strncpy(prev_ver, device.hardVersion, sizeof(prev_ver) - 1);
                prev_ver[sizeof(prev_ver) - 1] = '\0';
                bool was_empty = (prev_ver[0] == '\0' || strcasecmp(prev_ver, "undefined") == 0);
                esp_err_t err = cfg_set_device_hardver("V2.0");
                if (err == ESP_OK) {
                    strncpy(device.hardVersion, "V2.0", sizeof(device.hardVersion) - 1);
                    device.hardVersion[sizeof(device.hardVersion) - 1] = '\0';
                    if (was_empty) {
                        ESP_LOGI(TAG, "Auto-populated dev:hardVer = 'V2.0' (PCF8563T detected)");
                    } else {
                        ESP_LOGW(TAG, "Corrected dev:hardVer '%s' -> 'V2.0' (PCF8563T physically detected)",
                                 prev_ver);
                    }
                } else {
                    ESP_LOGW(TAG, "Failed to write dev:hardVer='V2.0' (was '%s'): %s",
                             prev_ver, esp_err_to_name(err));
                }
            } else {
                ESP_LOGI(TAG, "PCF8563T detected; keeping custom dev:hardVer '%s'", device.hardVersion);
            }
        } else if (io3_high) {
            /*
             * CRITICAL SAFETY GUARD:
             * PCF8563T probe failed, but GPIO3 reads HIGH (contradicts v1.2 33.3k pulldown).
             * Force hw-v2.0 with rtc_online=false so GPIO3 is NEVER driven push-pull HIGH
             * and dev:hardVer is NEVER overwritten with "V1.2".
             */
            detected_ver = HW_VER_V2_0;
            rtc_online = false;
            reason = DETECT_REASON_V2_SAFEGUARD_IO3_HIGH;

            ESP_LOGE(TAG,
                     "PCF8563T probe FAILED but GPIO3=HIGH (dev:hardVer='%s') -> locking hw-v2.0 safe mode "
                     "(rtc_online=false)! GPIO3 protected from push-pull HIGH; sleep will fall back to internal timer.",
                     device.hardVersion);
        } else {
            detected_ver = HW_VER_V1_2;
            rtc_online = false;
            reason = DETECT_REASON_V1_2_CONFIRMED;

            if (ver_class == HARDVER_UNSPECIFIED) {
                char prev_ver[MAX_LEN_16];
                strncpy(prev_ver, device.hardVersion, sizeof(prev_ver) - 1);
                prev_ver[sizeof(prev_ver) - 1] = '\0';
                esp_err_t err = cfg_set_device_hardver("V1.2");
                if (err == ESP_OK) {
                    strncpy(device.hardVersion, "V1.2", sizeof(device.hardVersion) - 1);
                    device.hardVersion[sizeof(device.hardVersion) - 1] = '\0';
                    ESP_LOGI(TAG, "Auto-populated dev:hardVer = 'V1.2' (was '%s', no RTC, IO3=LOW)", prev_ver);
                } else {
                    ESP_LOGW(TAG, "Failed to write dev:hardVer='V1.2': %s", esp_err_to_name(err));
                }
            }
        }
    }

    apply_board_profile(detected_ver, rtc_online);
    s_detect_reason = reason;
    rtc_cache_store(detected_ver, rtc_online, reason);

    ESP_LOGI(TAG,
             "Board HW: %s | reason=%s | dev:hardVer='%s' | rtc_online=%s | probed=%d io3_high=%d | "
             "sensor_pwr=GPIO%d tf_pwr=GPIO%d rtc_int=%d",
             board_hw_version_str(),
             board_hw_detect_reason_str(),
             device.hardVersion,
             s_board_hw.rtc_online ? "true" : "false",
             probed ? 1 : 0,
             io3_high ? 1 : 0,
             s_board_hw.sensor_power_io,
             s_board_hw.tf_power_io,
             s_board_hw.rtc_int_io);
}

const board_hw_config_t *board_hw_get(void)
{
    return &s_board_hw;
}

board_hw_ver_t board_hw_get_version(void)
{
    return s_board_hw.version;
}

bool board_has_ext_rtc(void)
{
    return s_board_hw.has_ext_rtc;
}

bool board_rtc_online(void)
{
    return s_board_hw.rtc_online;
}

int board_hw_sensor_power_io(void)
{
    return s_board_hw.sensor_power_io;
}

int board_hw_camera_power_io(void)
{
    return s_board_hw.camera_power_io;
}

int board_hw_light_power_io(void)
{
    return s_board_hw.light_power_io;
}

int board_hw_battery_power_io(void)
{
    return s_board_hw.battery_power_io;
}

int board_hw_tf_power_io(void)
{
    return s_board_hw.tf_power_io;
}

int board_hw_usb_power_io(void)
{
    return s_board_hw.usb_power_io;
}

int board_hw_rtc_int_io(void)
{
    return s_board_hw.rtc_int_io;
}

int board_hw_rtc_sda_io(void)
{
    return s_board_hw.rtc_sda_io;
}

int board_hw_rtc_scl_io(void)
{
    return s_board_hw.rtc_scl_io;
}

i2c_port_t board_hw_rtc_i2c_port(void)
{
    return s_board_hw.rtc_i2c_port;
}
