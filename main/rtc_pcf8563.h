/*
 * PCF8563T External RTC Library (NE101 hw-v2.0)
 *
 * Provides read/write RTC time, system time synchronization, minute-precision
 * deep-sleep wakeup alarms, and an independent short-timeout hardware probe.
 *
 * Hardware connections (ACM12-01-V2_0 schematic, resolved via board_hw):
 * - SDA:   GPIO4 (shared with camera sensor SCCB, 4.7k pull-up R21 to 3V3_DOVDD)
 * - SCL:   GPIO5 (shared with camera sensor SCCB, 4.7k pull-up R22 to 3V3_DOVDD)
 * - /INT:  GPIO3 (active-low open-drain, 1M pull-up R99 to constant 3V3)
 * - Power: PCF8563T VDD is always powered by 3V3 via D8; I2C pull-ups require
 *          CAMERA_POWER_IO (GPIO42 on hw-v2.0, 3V3_DOVDD slow-start) to be HIGH.
 */

#ifndef RTC_PCF8563_H
#define RTC_PCF8563_H

#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include "esp_err.h"
#include "driver/i2c.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PCF8563_I2C_ADDR        0x51
#define PCF8563_I2C_FREQ_HZ     100000      /* 100kHz for PCF8563T */

/**
 * @brief Independent safe probe for PCF8563T presence on the specified I2C pins.
 *
 * Caller must ensure I2C pull-up power (IO42 on hw-v2.0) is HIGH and settled
 * before calling, and power it down after this function returns.
 *
 * Performs:
 *  - SDA/SCL idle check + 9-clock I2C bus recovery if either line is stuck LOW
 *  - Temporary I2C master driver install (100kHz)
 *  - Up to 3 short-timeout (50ms) reads of REG 0x00..0x02 with content validation
 *  - Unconditional I2C driver uninstall before returning
 *
 * Does NOT couple with normal RTC runtime state.
 *
 * @param i2c_port ESP-IDF I2C port number (e.g. I2C_NUM_1)
 * @param sda_io   SDA GPIO number (e.g. GPIO_NUM_4)
 * @param scl_io   SCL GPIO number (e.g. GPIO_NUM_5)
 * @return ESP_OK if PCF8563T responded with valid status/time registers, else error
 */
esp_err_t rtc_pcf8563_probe(i2c_port_t i2c_port, int sda_io, int scl_io);

/**
 * @brief Synchronize system time from PCF8563T (powers off sensor rail after read).
 * @return ESP_OK on success, ESP_ERR_NOT_SUPPORTED if board has no online RTC
 */
esp_err_t rtc_sync_to_system(void);

/**
 * @brief Synchronize system time from PCF8563T with optional power retention.
 * @param keep_power_on If true, uninstall I2C driver after read but keep
 *                      SENSOR_POWER_IO HIGH so misc_open()/camera_open() reuse it.
 * @return ESP_OK on success, ESP_ERR_NOT_SUPPORTED if board has no online RTC
 */
esp_err_t rtc_sync_to_system_ex(bool keep_power_on);

/**
 * @brief Clear PCF8563T alarm flag (AF) and synchronize system time in a single
 *        I2C/power session (avoids double GPIO42 power cycle on timer wakeup).
 * @return ESP_OK if time sync succeeded, error code otherwise (alarm clear still attempted)
 */
esp_err_t rtc_clear_alarm_and_sync(void);

/**
 * @brief Check whether rtc_sync_to_system() has already succeeded during this boot.
 */
bool rtc_is_synced_this_boot(void);

/**
 * @brief Synchronize PCF8563T from current system time.
 * @return ESP_OK on success, ESP_ERR_NOT_SUPPORTED if board has no online RTC
 */
esp_err_t rtc_sync_from_system(void);

/**
 * @brief Set a minute-precision wakeup alarm on PCF8563T.
 *
 * @param seconds_from_now   Seconds from current system time to trigger alarm (> 0)
 * @param[out] actual_wakeup_time Actual rounded alarm timestamp (minute-aligned), optional
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t rtc_set_alarm(uint32_t seconds_from_now, time_t *actual_wakeup_time);

/**
 * @brief Clear PCF8563T alarm flag (AF) after wakeup.
 *
 * Safe to call before misc_open() (explicitly configures camera_power_io as output).
 */
void rtc_clear_alarm(void);

/**
 * @brief Get the EXT1 wakeup bitmask for the RTC /INT pin on the active board.
 * @return (1ULL << rtc_int_io) on hw-v2.0, or 0ULL on hw-v1.2
 */
uint64_t rtc_get_wakeup_mask(void);

#ifdef __cplusplus
}
#endif

#endif /* RTC_PCF8563_H */
