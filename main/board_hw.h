/**
 * @file board_hw.h
 * @brief Runtime board hardware revision detection and HAL pin mapping
 *
 * Supports unified firmware across NE101 hw-v1.2 and hw-v2.0 boards:
 * - hw-v1.2: sensor/camera/light/battery power on GPIO3, TF power on GPIO42, no external RTC
 * - hw-v2.0: sensor/camera/light/battery power on GPIO42, TF power on GPIO48,
 *            PCF8563T external RTC on I2C1 (SDA=GPIO4, SCL=GPIO5, INT=GPIO3 active-low)
 *
 * Electrical safety rule:
 *   On hw-v2.0, PCF8563T /INT connects directly to GPIO3 (no series resistor, 1M pull-up).
 *   hw-v2.0 must NEVER fall back to hw-v1.2 or drive GPIO3 push-pull HIGH.
 */

#ifndef __BOARD_HW_H__
#define __BOARD_HW_H__

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HW_VER_UNKNOWN = 0,
    HW_VER_V1_2    = 1,
    HW_VER_V2_0    = 2,
} board_hw_ver_t;

typedef struct {
    board_hw_ver_t version;
    bool has_ext_rtc;
    bool rtc_online;
    int sensor_power_io;
    int camera_power_io;
    int light_power_io;
    int battery_power_io;
    int tf_power_io;
    int usb_power_io;
    int rtc_int_io;     /* -1 on hw-v1.2, 3 on hw-v2.0 */
    int rtc_sda_io;     /* -1 on hw-v1.2, 4 on hw-v2.0 */
    int rtc_scl_io;     /* -1 on hw-v1.2, 5 on hw-v2.0 */
    i2c_port_t rtc_i2c_port;
} board_hw_config_t;

/**
 * @brief Initialize board hardware detection and populate runtime pin map.
 *
 * Must be called in common_init() after cfg_init() and before mode_selector() /
 * any board GPIO initialization or EXT0/EXT1 wakeup dispatch.
 */
void board_hw_init(void);

/**
 * @brief Get pointer to the active runtime board hardware configuration.
 */
const board_hw_config_t *board_hw_get(void);

/**
 * @brief Get detected hardware revision enum.
 */
board_hw_ver_t board_hw_get_version(void);

/**
 * @brief Get human-readable hardware revision string ("hw-v1.2" / "hw-v2.0").
 */
const char *board_hw_version_str(void);

/**
 * @brief Get human-readable detection reason string for diagnostics.
 */
const char *board_hw_detect_reason_str(void);

/**
 * @brief Returns true if board hardware is equipped with external PCF8563T RTC (hw-v2.0).
 */
bool board_has_ext_rtc(void);

/**
 * @brief Returns true if external PCF8563T RTC is present and responding on I2C.
 */
bool board_rtc_online(void);

/* Runtime pin accessors */
int board_hw_sensor_power_io(void);
int board_hw_camera_power_io(void);
int board_hw_light_power_io(void);
int board_hw_battery_power_io(void);
int board_hw_tf_power_io(void);
int board_hw_usb_power_io(void);
int board_hw_rtc_int_io(void);
int board_hw_rtc_sda_io(void);
int board_hw_rtc_scl_io(void);
i2c_port_t board_hw_rtc_i2c_port(void);

/**
 * @brief Acquire / release the shared I2C1 + sensor-power-rail mutex.
 *
 * Serializes camera SCCB init/deinit/set_image and PCF8563T RTC transactions
 * on hw-v2.0 (where both share I2C1 GPIO4/GPIO5 and 3V3_DOVDD GPIO42).
 * Initialized single-threaded in board_hw_init().
 */
void board_i2c1_lock(void);
void board_i2c1_unlock(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_HW_H__ */
