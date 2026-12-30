/*
 * PCF8563T External RTC Library (NE101 hw-v2.0)
 *
 * Complete Real-Time Clock driver for PCF8563T using ESP-IDF I2C master driver.
 * All GPIO and I2C pin assignments are resolved at runtime via board_hw.
 *
 * Hardware connections (ACM12-01-V2_0 schematic):
 *   - SDA:   GPIO4 (shared with camera sensor SCCB, 4.7k pull-up R21 to 3V3_DOVDD)
 *   - SCL:   GPIO5 (shared with camera sensor SCCB, 4.7k pull-up R22 to 3V3_DOVDD)
 *   - /INT:  GPIO3 (active-low open-drain, 1M pull-up R99 to constant 3V3)
 *   - Power: PCF8563T VDD on constant 3V3 (via D8); I2C pull-ups on 3V3_DOVDD
 *            controlled by CAMERA_POWER_IO (GPIO42 on hw-v2.0, slow-start RC).
 */

#include "rtc_pcf8563.h"

#include <string.h>
#include <sys/time.h>
#include <inttypes.h>
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"
#include "board_hw.h"
#include "misc.h"
#include "system.h"
#include "esp_err.h"

/* Register map */
#define REG_CTRL_STATUS1        0x00
#define REG_CTRL_STATUS2        0x01
#define REG_VL_SECONDS          0x02
#define REG_MINUTES             0x03
#define REG_HOURS               0x04
#define REG_DAYS                0x05
#define REG_WEEKDAYS            0x06
#define REG_CENT_MONTHS         0x07
#define REG_YEARS               0x08
#define REG_ALARM_MIN           0x09
#define REG_ALARM_HOUR          0x0A
#define REG_ALARM_DAY           0x0B
#define REG_ALARM_WDAY          0x0C

/* Bits in CTRL_STATUS2 */
#define BIT_AIE                 (1 << 1)    /* Alarm interrupt enable */
#define BIT_AF                  (1 << 3)    /* Alarm flag */

/* Valid epoch lower bound (2000-01-01 00:00:00 UTC) */
#define RTC_MIN_VALID_EPOCH     946684800

/* Probe parameters */
#define PCF8563_PROBE_TIMEOUT_MS    50
#define PCF8563_PROBE_MAX_RETRIES   3
#define PCF8563_PWR_RAMP_MS         20

static bool g_is_initialized = false;
static bool g_i2c_owned = false;
static bool g_pwr_was_on = false;
static bool g_rtc_synced_this_boot = false;

static const char *TAG = "-->RTC";

static inline void rtc_lock(void)
{
    board_i2c1_lock();
}

static inline void rtc_unlock(void)
{
    board_i2c1_unlock();
}

/* BCD conversion helpers */
static inline uint8_t bin2bcd(uint8_t val)
{
    return (uint8_t)(((val / 10) << 4) | (val % 10));
}

static inline uint8_t bcd2bin(uint8_t val)
{
    return (uint8_t)(((val >> 4) * 10) + (val & 0x0F));
}

/*
 * Check if SDA or SCL is stuck LOW and, if so, run a standard 9-clock I2C bus
 * recovery sequence followed by a STOP condition using open-drain GPIOs.
 * Returns true if BOTH SDA and SCL remain LOW with internal pull-ups disabled
 * (signature of unpowered external 4.7k pull-ups on hw-v1.2).
 */
static bool i2c_bus_recover_and_check_both_low(int sda_io, int scl_io)
{
    gpio_config_t in_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = BIT64(sda_io) | BIT64(scl_io),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&in_cfg);
    esp_rom_delay_us(50);

    int sda_lvl = gpio_get_level((gpio_num_t)sda_io);
    int scl_lvl = gpio_get_level((gpio_num_t)scl_io);
    if (sda_lvl != 0 && scl_lvl != 0) {
        return false;
    }

    ESP_LOGW(TAG, "I2C bus stuck low (SDA=%d, SCL=%d), executing 9-clock recovery", sda_lvl, scl_lvl);

    gpio_config_t od_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pin_bit_mask = BIT64(sda_io) | BIT64(scl_io),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&od_cfg);

    /* Release SDA high and toggle SCL 9 times at ~100kHz */
    gpio_set_level((gpio_num_t)sda_io, 1);
    gpio_set_level((gpio_num_t)scl_io, 1);
    esp_rom_delay_us(5);

    for (int i = 0; i < 9; i++) {
        gpio_set_level((gpio_num_t)scl_io, 0);
        esp_rom_delay_us(5);
        gpio_set_level((gpio_num_t)scl_io, 1);
        esp_rom_delay_us(5);
    }

    /* Generate STOP condition: SDA low -> SCL high -> SDA high */
    gpio_set_level((gpio_num_t)scl_io, 0);
    esp_rom_delay_us(5);
    gpio_set_level((gpio_num_t)sda_io, 0);
    esp_rom_delay_us(5);
    gpio_set_level((gpio_num_t)scl_io, 1);
    esp_rom_delay_us(5);
    gpio_set_level((gpio_num_t)sda_io, 1);
    esp_rom_delay_us(10);

    /* Re-read bus levels with internal pull-ups disabled to detect unpowered pull-up rail */
    gpio_config(&in_cfg);
    esp_rom_delay_us(50);
    sda_lvl = gpio_get_level((gpio_num_t)sda_io);
    scl_lvl = gpio_get_level((gpio_num_t)scl_io);

    ESP_LOGI(TAG, "I2C recovery done (SDA=%d, SCL=%d)", sda_lvl, scl_lvl);
    return (sda_lvl == 0 && scl_lvl == 0);
}

/*
 * Validate BCD byte within [min_val, max_val].
 */
static bool bcd_is_valid_range(uint8_t bcd, uint8_t min_val, uint8_t max_val)
{
    uint8_t tens = (bcd >> 4) & 0x0FU;
    uint8_t ones = bcd & 0x0FU;
    if (tens > 9U || ones > 9U) {
        return false;
    }
    uint8_t val = (uint8_t)(tens * 10U + ones);
    return (val >= min_val && val <= max_val);
}

/*
 * Validate REG 0x00..0x08 (9 bytes) read from PCF8563T:
 * - Do NOT reject reserved/unused bits in REG 0x00 / REG 0x01 (real silicon can return e.g. 08 82 A9).
 * - Reject bus-stuck patterns (all 0x00 or all 0xFF).
 * - If VL (REG 0x02 bit 7) == 0, validate BCD ranges for sec/min/hour/day/month.
 * - If VL == 1, I2C ACK + non-trivial register content confirms a real PCF8563T.
 */
static bool pcf8563_validate_probe_regs(const uint8_t regs[9])
{
    bool all_zero = true;
    bool all_ff = true;
    for (int i = 0; i < 9; i++) {
        if (regs[i] != 0x00U) {
            all_zero = false;
        }
        if (regs[i] != 0xFFU) {
            all_ff = false;
        }
    }
    if (all_zero || all_ff) {
        return false;
    }

    if ((regs[2] & 0x80U) == 0U) {
        if (!bcd_is_valid_range(regs[2] & 0x7FU, 0U, 59U) ||  /* seconds 00..59 */
            !bcd_is_valid_range(regs[3] & 0x7FU, 0U, 59U) ||  /* minutes 00..59 */
            !bcd_is_valid_range(regs[4] & 0x3FU, 0U, 23U) ||  /* hours   00..23 */
            !bcd_is_valid_range(regs[5] & 0x3FU, 1U, 31U) ||  /* days    01..31 */
            !bcd_is_valid_range(regs[7] & 0x1FU, 1U, 12U)) {  /* months  01..12 */
            return false;
        }
    } else {
        ESP_LOGW(TAG, "PCF8563T probe: VL bit set (oscillator/power-loss flag, reg2=0x%02X)", regs[2]);
    }

    return true;
}

esp_err_t rtc_pcf8563_probe(i2c_port_t i2c_port, int sda_io, int scl_io)
{
    if (sda_io < 0 || scl_io < 0) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Check bus idle levels and run 9-clock recovery if needed.
     * Fast-fail when BOTH SDA and SCL remain LOW (hw-v1.2 unpowered pull-up rail). */
    if (i2c_bus_recover_and_check_both_low(sda_io, scl_io)) {
        ESP_LOGI(TAG, "I2C SDA and SCL both LOW after recovery (no pull-up rail), skipping I2C probe");
        return ESP_ERR_NOT_FOUND;
    }

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = sda_io,
        .scl_io_num = scl_io,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = PCF8563_I2C_FREQ_HZ,
    };

    esp_err_t ret = i2c_param_config(i2c_port, &conf);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Probe i2c_param_config failed: %s", esp_err_to_name(ret));
        return ret;
    }

    bool driver_installed = false;
    ret = i2c_driver_install(i2c_port, conf.mode, 0, 0, 0);
    if (ret == ESP_OK) {
        driver_installed = true;
    } else if (ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "Probe i2c_driver_install failed: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_err_t probe_res = ESP_ERR_NOT_FOUND;
    uint8_t regs[9] = {0};

    for (int attempt = 0; attempt < PCF8563_PROBE_MAX_RETRIES; attempt++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        if (!cmd) {
            probe_res = ESP_ERR_NO_MEM;
            break;
        }

        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (PCF8563_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, REG_CTRL_STATUS1, true);

        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (PCF8563_I2C_ADDR << 1) | I2C_MASTER_READ, true);
        i2c_master_read(cmd, regs, 8, I2C_MASTER_ACK);
        i2c_master_read_byte(cmd, &regs[8], I2C_MASTER_NACK);
        i2c_master_stop(cmd);

        ret = i2c_master_cmd_begin(i2c_port, cmd, pdMS_TO_TICKS(PCF8563_PROBE_TIMEOUT_MS));
        i2c_cmd_link_delete(cmd);

        if (ret == ESP_OK) {
            if (pcf8563_validate_probe_regs(regs)) {
                ESP_LOGI(TAG, "PCF8563T probe OK on attempt %d (regs 0x00..0x08: %02X %02X %02X %02X %02X %02X %02X %02X %02X)",
                         attempt + 1, regs[0], regs[1], regs[2], regs[3], regs[4], regs[5], regs[6], regs[7], regs[8]);
                probe_res = ESP_OK;
                break;
            } else {
                ESP_LOGW(TAG, "PCF8563T probe attempt %d invalid regs: %02X %02X %02X %02X %02X %02X %02X %02X %02X",
                         attempt + 1, regs[0], regs[1], regs[2], regs[3], regs[4], regs[5], regs[6], regs[7], regs[8]);
                probe_res = ESP_ERR_INVALID_RESPONSE;
            }
        } else {
            ESP_LOGD(TAG, "PCF8563T probe attempt %d failed: %s", attempt + 1, esp_err_to_name(ret));
            probe_res = ret;
        }

        if (attempt < PCF8563_PROBE_MAX_RETRIES - 1) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    if (driver_installed) {
        i2c_driver_delete(i2c_port);
    }

    return probe_res;
}

/* I2C write operation with retry */
static esp_err_t pcf8563_write_reg(uint8_t reg, const uint8_t *data, size_t len)
{
    const int max_retries = 3;
    i2c_port_t i2c_port = board_hw_rtc_i2c_port();

    for (int retry = 0; retry < max_retries; retry++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        if (!cmd) {
            return ESP_ERR_NO_MEM;
        }

        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (PCF8563_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, reg, true);
        if (len > 0 && data) {
            i2c_master_write(cmd, (uint8_t *)data, len, true);
        }
        i2c_master_stop(cmd);

        esp_err_t ret = i2c_master_cmd_begin(i2c_port, cmd, pdMS_TO_TICKS(500));
        i2c_cmd_link_delete(cmd);

        if (ret == ESP_OK) {
            return ESP_OK;
        }

        if (ret == ESP_ERR_INVALID_STATE) {
            return ret;
        }

        if (retry < max_retries - 1) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    return ESP_ERR_TIMEOUT;
}

/* I2C read operation with retry */
static esp_err_t pcf8563_read_reg(uint8_t reg, uint8_t *data, size_t len)
{
    if (!data || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    const int max_retries = 3;
    i2c_port_t i2c_port = board_hw_rtc_i2c_port();

    for (int retry = 0; retry < max_retries; retry++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        if (!cmd) {
            return ESP_ERR_NO_MEM;
        }

        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (PCF8563_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, reg, true);

        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (PCF8563_I2C_ADDR << 1) | I2C_MASTER_READ, true);

        if (len > 1) {
            i2c_master_read(cmd, data, len - 1, I2C_MASTER_ACK);
        }
        i2c_master_read_byte(cmd, data + len - 1, I2C_MASTER_NACK);
        i2c_master_stop(cmd);

        esp_err_t ret = i2c_master_cmd_begin(i2c_port, cmd, pdMS_TO_TICKS(500));
        i2c_cmd_link_delete(cmd);

        if (ret == ESP_OK) {
            return ESP_OK;
        }

        if (ret == ESP_ERR_INVALID_STATE) {
            return ret;
        }

        if (retry < max_retries - 1) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    return ESP_ERR_TIMEOUT;
}

static esp_err_t install_i2c_driver(void)
{
    i2c_port_t i2c_port = board_hw_rtc_i2c_port();
    int sda_io = board_hw_rtc_sda_io();
    int scl_io = board_hw_rtc_scl_io();

    if (sda_io < 0 || scl_io < 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = sda_io,
        .scl_io_num = scl_io,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = PCF8563_I2C_FREQ_HZ,
    };

    esp_err_t ret = i2c_driver_install(i2c_port, conf.mode, 0, 0, 0);
    if (ret == ESP_OK) {
        g_i2c_owned = true;
        ret = i2c_param_config(i2c_port, &conf);
        if (ret != ESP_OK) {
            i2c_driver_delete(i2c_port);
            g_i2c_owned = false;
            ESP_LOGE(TAG, "I2C param config failed: %s", esp_err_to_name(ret));
            return ret;
        }
    } else if (ret == ESP_ERR_INVALID_STATE || ret == ESP_FAIL) {
        /* ESP-IDF v5.1 returns ESP_FAIL when p_i2c_obj[port] is already installed
         * (e.g. shared with camera SCCB). Reuse the active driver without
         * clobbering bus config; i2c_master_cmd_begin() serializes access via cmd_mux. */
        g_i2c_owned = false;
    } else {
        ESP_LOGW(TAG, "I2C driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGD(TAG, "I2C driver ready for RTC (owned=%d)", g_i2c_owned ? 1 : 0);
    return ESP_OK;
}

static time_t calculate_alarm_time(time_t rtc_now, uint32_t seconds_from_now)
{
    time_t target = rtc_now + seconds_from_now;
    struct tm target_tm;
    localtime_r(&target, &target_tm);

    if (target_tm.tm_sec >= 30) {
        target += 60 - target_tm.tm_sec;
    } else {
        target -= target_tm.tm_sec;
    }

    /* Require at least 5s margin before the minute edge so I2C register writes
     * and deep-sleep entry never cross the alarm minute and miss by 30 days. */
    if (target < rtc_now + 5) {
        ESP_LOGW(TAG, "Calculated alarm too close/past (%lds), advancing by 1 minute",
                 (long)(target - rtc_now));
        target += 60;
    }

    return target;
}

static esp_err_t program_alarm_registers(time_t alarm_time)
{
    struct tm alarm_tm;
    localtime_r(&alarm_time, &alarm_tm);
    esp_err_t ret;

    /* STEP 1: Disable alarm interrupt and clear flag */
    uint8_t status2 = 0;
    ret = pcf8563_read_reg(REG_CTRL_STATUS2, &status2, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read CTRL_STATUS2: %s", esp_err_to_name(ret));
        return ret;
    }

    status2 &= ~(BIT_AIE | BIT_AF);
    ret = pcf8563_write_reg(REG_CTRL_STATUS2, &status2, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to disable alarm: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(5));

    /* STEP 2: Program alarm registers (minute, hour, day with AE=0; weekday disabled AE_W=1) */
    uint8_t alarm_regs[4];
    alarm_regs[0] = bin2bcd((uint8_t)alarm_tm.tm_min) & 0x7F;
    alarm_regs[1] = bin2bcd((uint8_t)alarm_tm.tm_hour) & 0x3F;
    alarm_regs[2] = bin2bcd((uint8_t)alarm_tm.tm_mday) & 0x3F;
    alarm_regs[3] = 0x80; /* AE_W=1: disable weekday match to avoid VL/mktime tm_wday mismatch */
    ESP_LOGD(TAG, "Alarm registers: %02X, %02X, %02X, %02X (AE_W=1)",
             alarm_regs[0], alarm_regs[1], alarm_regs[2], alarm_regs[3]);

    ret = pcf8563_write_reg(REG_ALARM_MIN, alarm_regs, 4);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write alarm registers: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(5));

    /* STEP 3: Enable alarm interrupt with flag cleared */
    ret = pcf8563_read_reg(REG_CTRL_STATUS2, &status2, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read CTRL_STATUS2: %s", esp_err_to_name(ret));
        return ret;
    }

    status2 &= ~BIT_AF;
    status2 |= BIT_AIE;
    ret = pcf8563_write_reg(REG_CTRL_STATUS2, &status2, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable alarm: %s", esp_err_to_name(ret));
        return ret;
    }

    return ESP_OK;
}

static esp_err_t pcf8563_init(void)
{
    if (!board_has_ext_rtc() || !board_rtc_online()) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (g_is_initialized) {
        return ESP_OK;
    }

    bool pwr_was_on = misc_sensor_power_is_on();
    misc_sensor_power_on(PCF8563_PWR_RAMP_MS);

    esp_err_t ret = install_i2c_driver();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to install I2C driver: %s", esp_err_to_name(ret));
        if (!pwr_was_on) {
            misc_sensor_power_off();
        }
        return ret;
    }

    ESP_LOGI(TAG, "RTC initialized (I2C port %d, SDA=%d, SCL=%d, INT=%d, PWR=GPIO%d)",
             board_hw_rtc_i2c_port(), board_hw_rtc_sda_io(),
             board_hw_rtc_scl_io(), board_hw_rtc_int_io(), board_hw_camera_power_io());
    g_pwr_was_on = pwr_was_on;
    g_is_initialized = true;
    return ESP_OK;
}

static esp_err_t pcf8563_deinit_ex(bool keep_power_on)
{
    if (!g_is_initialized) {
        return ESP_OK;
    }

    esp_err_t ret = ESP_OK;
    bool owned = g_i2c_owned;
    bool pwr_was_on = g_pwr_was_on;
    g_is_initialized = false;
    g_i2c_owned = false;
    g_pwr_was_on = false;

    if (owned) {
        ret = i2c_driver_delete(board_hw_rtc_i2c_port());
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to delete I2C driver: %s", esp_err_to_name(ret));
        }
        if (!keep_power_on && !pwr_was_on) {
            misc_sensor_power_off();
        }
    }

    return ret;
}

static esp_err_t pcf8563_deinit(void)
{
    return pcf8563_deinit_ex(false);
}

static esp_err_t pcf8563_get_time_ex(time_t *t, bool *vl_set)
{
    uint8_t data[7];
    esp_err_t ret = pcf8563_read_reg(REG_VL_SECONDS, data, 7);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read time: %s", esp_err_to_name(ret));
        return ret;
    }

    bool vl = ((data[0] & 0x80U) != 0U);
    if (vl_set) {
        *vl_set = vl;
    }
    if (vl) {
        ESP_LOGW(TAG, "PCF8563T VL flag set (clock integrity not guaranteed)");
    }

    if (!bcd_is_valid_range(data[0] & 0x7FU, 0U, 59U) ||
        !bcd_is_valid_range(data[1] & 0x7FU, 0U, 59U) ||
        !bcd_is_valid_range(data[2] & 0x3FU, 0U, 23U) ||
        !bcd_is_valid_range(data[3] & 0x3FU, 1U, 31U) ||
        !bcd_is_valid_range(data[5] & 0x1FU, 1U, 12U) ||
        !bcd_is_valid_range(data[6], 0U, 99U)) {
        ESP_LOGW(TAG, "PCF8563T invalid BCD time regs: %02X %02X %02X %02X %02X %02X %02X",
                 data[0], data[1], data[2], data[3], data[4], data[5], data[6]);
        return ESP_ERR_INVALID_RESPONSE;
    }

    struct tm tm_time = {0};
    tm_time.tm_sec = bcd2bin(data[0] & 0x7F);
    tm_time.tm_min = bcd2bin(data[1] & 0x7F);
    tm_time.tm_hour = bcd2bin(data[2] & 0x3F);
    tm_time.tm_mday = bcd2bin(data[3] & 0x3F);
    tm_time.tm_wday = data[4] & 0x07;
    tm_time.tm_mon = bcd2bin(data[5] & 0x1F) - 1;
    uint8_t year_bcd = bcd2bin(data[6]);
    tm_time.tm_year = year_bcd + 100;
    tm_time.tm_isdst = -1;

    *t = mktime(&tm_time);
    return ESP_OK;
}

static esp_err_t pcf8563_set_time(time_t t)
{
    if (t < RTC_MIN_VALID_EPOCH) {
        ESP_LOGW(TAG, "Refusing to write invalid epoch (%lld < 2000-01-01) to PCF8563T",
                 (long long)t);
        return ESP_ERR_INVALID_ARG;
    }

    struct tm tm_time;
    localtime_r(&t, &tm_time);
    if (tm_time.tm_year < 100 || tm_time.tm_year > 199) {
        ESP_LOGW(TAG, "Refusing out-of-range year (%d) for PCF8563T", tm_time.tm_year + 1900);
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t data[7];
    data[0] = bin2bcd((uint8_t)tm_time.tm_sec) & 0x7F;   /* VL=0 */
    data[1] = bin2bcd((uint8_t)tm_time.tm_min) & 0x7F;
    data[2] = bin2bcd((uint8_t)tm_time.tm_hour) & 0x3F;
    data[3] = bin2bcd((uint8_t)tm_time.tm_mday) & 0x3F;
    data[4] = (uint8_t)(tm_time.tm_wday & 0x07);
    data[5] = bin2bcd((uint8_t)(tm_time.tm_mon + 1)) & 0x1F;
    data[6] = bin2bcd((uint8_t)(tm_time.tm_year % 100));

    esp_err_t ret = pcf8563_write_reg(REG_VL_SECONDS, data, 7);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write time: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "RTC time set to: %04d-%02d-%02d %02d:%02d:%02d",
             tm_time.tm_year + 1900, tm_time.tm_mon + 1, tm_time.tm_mday,
             tm_time.tm_hour, tm_time.tm_min, tm_time.tm_sec);
    return ESP_OK;
}

static esp_err_t pcf8563_sync_from_system_if_diff(time_t sys_time)
{
    time_t rtc_time = 0;
    bool vl_set = false;
    bool force_sync = system_consume_rtc_sync_pending() || (system_get_ntp_sync_flag() != 0);
    esp_err_t ret = pcf8563_get_time_ex(&rtc_time, &vl_set);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "RTC read failed: %s", esp_err_to_name(ret));
        return ret;
    }
    if (vl_set) {
        ESP_LOGW(TAG, "PCF8563T VL=1 detected before alarm, forcing RTC sync from system to clear VL");
        return pcf8563_set_time(sys_time);
    }
    if (force_sync) {
        ESP_LOGI(TAG, "Time updated this boot (NTP/manual), syncing exact time to PCF8563T");
        return pcf8563_set_time(sys_time);
    }
    if (sys_time - rtc_time > 10 || rtc_time - sys_time > 10) {
        ESP_LOGW(TAG, "RTC time differs from system time by >10s, syncing from system");
        return pcf8563_set_time(sys_time);
    }

    return ESP_OK;
}

bool rtc_is_synced_this_boot(void)
{
    return g_rtc_synced_this_boot;
}

static esp_err_t pcf8563_sync_to_system_locked(void)
{
    g_rtc_synced_this_boot = true;

    time_t rtc_time = 0;
    bool vl_set = false;
    esp_err_t ret = pcf8563_get_time_ex(&rtc_time, &vl_set);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "RTC read failed: %s", esp_err_to_name(ret));
        ESP_LOGW(TAG, "System will use default time until NTP sync");
        return ret;
    }

    if (vl_set) {
        ESP_LOGW(TAG, "PCF8563T VL=1 (oscillator power loss), skipping settimeofday until NTP/Web sync");
        return ESP_ERR_INVALID_STATE;
    }

    if (rtc_time < RTC_MIN_VALID_EPOCH) {
        ESP_LOGW(TAG, "RTC time (%lld) invalid (< 2000-01-01), skipping settimeofday", (long long)rtc_time);
        return ESP_ERR_INVALID_STATE;
    }

    struct timeval tv = {
        .tv_sec = rtc_time,
        .tv_usec = 0,
    };
    settimeofday(&tv, NULL);

    struct tm tm_time;
    localtime_r(&rtc_time, &tm_time);
    ESP_LOGI(TAG, "System time synchronized from RTC: %04d-%02d-%02d %02d:%02d:%02d",
             tm_time.tm_year + 1900, tm_time.tm_mon + 1, tm_time.tm_mday,
             tm_time.tm_hour, tm_time.tm_min, tm_time.tm_sec);
    return ESP_OK;
}

static void pcf8563_clear_alarm_locked(void)
{
    uint8_t status2 = 0;
    esp_err_t ret = pcf8563_read_reg(REG_CTRL_STATUS2, &status2, 1);
    if (ret != ESP_OK) {
        ESP_LOGD(TAG, "Failed to read CTRL_STATUS2 for alarm clear: %s",
                 esp_err_to_name(ret));
        return;
    }

    if (status2 & BIT_AF) {
        status2 &= ~BIT_AF;
        ret = pcf8563_write_reg(REG_CTRL_STATUS2, &status2, 1);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Alarm flag cleared (was set)");
        } else {
            ESP_LOGW(TAG, "Failed to clear alarm flag: %s", esp_err_to_name(ret));
        }
    } else {
        ESP_LOGD(TAG, "Alarm flag already clear");
    }
}

esp_err_t rtc_sync_to_system_ex(bool keep_power_on)
{
    if (!board_has_ext_rtc() || !board_rtc_online()) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    rtc_lock();
    esp_err_t ret = pcf8563_init();
    if (ret != ESP_OK) {
        rtc_unlock();
        return ret;
    }

    ret = pcf8563_sync_to_system_locked();
    pcf8563_deinit_ex(keep_power_on);
    rtc_unlock();
    return ret;
}

esp_err_t rtc_sync_to_system(void)
{
    return rtc_sync_to_system_ex(false);
}

esp_err_t rtc_clear_alarm_and_sync(void)
{
    if (!board_has_ext_rtc() || !board_rtc_online()) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    rtc_lock();
    esp_err_t ret = pcf8563_init();
    if (ret != ESP_OK) {
        rtc_unlock();
        return ret;
    }

    pcf8563_clear_alarm_locked();
    ret = pcf8563_sync_to_system_locked();
    pcf8563_deinit_ex(false);
    rtc_unlock();
    return ret;
}

esp_err_t rtc_sync_from_system(void)
{
    if (!board_has_ext_rtc() || !board_rtc_online()) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    rtc_lock();
    time_t sys_time = time(NULL);

    esp_err_t ret = pcf8563_init();
    if (ret != ESP_OK) {
        rtc_unlock();
        return ret;
    }

    ret = pcf8563_set_time(sys_time);
    if (ret == ESP_OK) {
        struct tm tm_time;
        localtime_r(&sys_time, &tm_time);
        ESP_LOGI(TAG, "RTC synchronized from system: %04d-%02d-%02d %02d:%02d:%02d",
                 tm_time.tm_year + 1900, tm_time.tm_mon + 1, tm_time.tm_mday,
                 tm_time.tm_hour, tm_time.tm_min, tm_time.tm_sec);
    }
    pcf8563_deinit();
    rtc_unlock();
    return ret;
}

esp_err_t rtc_set_alarm(uint32_t seconds_from_now, time_t *actual_wakeup_time)
{
    if (!board_has_ext_rtc() || !board_rtc_online()) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (seconds_from_now == 0) {
        ESP_LOGE(TAG, "Invalid alarm time: seconds_from_now must be > 0");
        return ESP_ERR_INVALID_ARG;
    }

    rtc_lock();
    esp_err_t ret = pcf8563_init();
    if (ret != ESP_OK) {
        rtc_unlock();
        return ret;
    }

    time_t sys_time = time(NULL);
    ret = pcf8563_sync_from_system_if_diff(sys_time);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to sync from system: %s", esp_err_to_name(ret));
        pcf8563_deinit();
        rtc_unlock();
        return ret;
    }

    time_t alarm_time = calculate_alarm_time(sys_time, seconds_from_now);

    if (program_alarm_registers(alarm_time) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to program alarm registers");
        pcf8563_deinit();
        rtc_unlock();
        return ESP_ERR_INVALID_STATE;
    }

    if (actual_wakeup_time) {
        *actual_wakeup_time = alarm_time;
    }

    struct tm tm_time;
    localtime_r(&alarm_time, &tm_time);
    int32_t actual_diff = (int32_t)(alarm_time - sys_time);
    ESP_LOGI(TAG, "Alarm: %04d-%02d-%02d %02d:%02d (req: %" PRIu32 "s, act: %lds, AE_W=1)",
             tm_time.tm_year + 1900, tm_time.tm_mon + 1, tm_time.tm_mday,
             tm_time.tm_hour, tm_time.tm_min,
             seconds_from_now, (long)actual_diff);

    pcf8563_deinit();
    rtc_unlock();
    return ESP_OK;
}

void rtc_clear_alarm(void)
{
    if (!board_has_ext_rtc() || !board_rtc_online()) {
        return;
    }

    rtc_lock();
    if (pcf8563_init() == ESP_OK) {
        pcf8563_clear_alarm_locked();
        pcf8563_deinit();
    }
    rtc_unlock();
}

uint64_t rtc_get_wakeup_mask(void)
{
    int int_pin = board_hw_rtc_int_io();
    if (!board_has_ext_rtc() || int_pin < 0) {
        return 0ULL;
    }
    return (1ULL << int_pin);
}
