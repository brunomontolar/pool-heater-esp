/* Central place for pins, Zigbee endpoint IDs, and control-loop tuning. */
#pragma once

#include <stdint.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------- */
/* I2C bus (ADS1115)                                                       */
/* ---------------------------------------------------------------------- */

#define APP_I2C_PORT       0
#define APP_I2C_SDA_GPIO   GPIO_NUM_22 /* board silkscreen D4 */
#define APP_I2C_SCL_GPIO   GPIO_NUM_23 /* board silkscreen D5 */
#define APP_I2C_FREQ_HZ    400000

#define APP_ADS1115_I2C_ADDR 0x48 /* ADDR pin tied to GND */
#define APP_ADS1115_CH_THERM1 3  /* AIN3 - moved during bring-up while chasing what turned out to be
                                  * a polling-delay bug (see ads1115.c), not a bad AIN0 pin. Fine to
                                  * move back to channel 0 (AIN0) if that's more convenient wiring. */
#define APP_ADS1115_CH_THERM2 1  /* AIN1 */

/* ---------------------------------------------------------------------- */
/* Relay / pump                                                           */
/* ---------------------------------------------------------------------- */

#define APP_RELAY_GPIO        GPIO_NUM_21 /* board silkscreen D3 */
#define APP_RELAY_ACTIVE_HIGH 1           /* set to 0 if your relay board is active-low */

/* ---------------------------------------------------------------------- */
/* Boot button (pairing / factory reset) + onboard LED (pairing indicator) */
/* ---------------------------------------------------------------------- */

/* Stock BOOT button on the Seeed XIAO ESP32C6 - active-low, external button
 * ties it to GND, internal pull-up holds it high when released. Also a
 * strapping pin at power-on/reset, but that only matters before/during
 * boot; safe to reconfigure as a plain input once the app is running.
 *
 * Same 5s hold gesture, different effect depending on current state - this
 * matches how most commercial Zigbee end devices behave, rather than always
 * auto-joining on every boot:
 *   - Not yet paired (factory-new, including right after a factory reset):
 *     starts a pairing window (APP_PAIRING_WINDOW_MS) - the device does NOT
 *     attempt to join on its own otherwise.
 *   - Already paired: leaves the network and erases Zigbee credentials
 *     (factory reset, unchanged from before). A *second* 5s hold afterwards
 *     is needed to actually start a new pairing window, since the device is
 *     now factory-new and - per the rule above - won't auto-join. */
#define APP_BOOT_BUTTON_GPIO GPIO_NUM_9
#define APP_BUTTON_HOLD_MS   (5000)

/* How long a pairing window (button-triggered join attempt) stays open
 * before giving up if no coordinator accepts the join - the device goes
 * back to idle and needs another 5s hold to retry. Does not apply to the
 * automatic background reconnect attempted when the device reboots already
 * paired - that retries indefinitely, matching typical mains-powered Zigbee
 * router behavior (see zb_main.c's EZB_BDB_SIGNAL_STEERING handler). */
#define APP_PAIRING_WINDOW_MS (2 * 60 * 1000)

/* Onboard user LED on the Seeed XIAO ESP32C6 - GPIO15, active-low (drive low
 * to turn on). Blinks while a pairing window (above) is open; off otherwise.
 * https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/ */
#define APP_LED_GPIO              GPIO_NUM_15
#define APP_LED_ACTIVE_HIGH       0
#define APP_LED_BLINK_INTERVAL_MS 300 /* toggle period while pairing (~1.7Hz) */

/* XIAO ESP32C6 RF switch (onboard ceramic antenna vs U.FL connector).
 * Nothing in ESP-IDF configures it (Seeed's Arduino variant does, at boot):
 * left alone, GPIO3 floats and the radio only gets a weak, leaky path - seen
 * here as every router's link quality below the stack's default join
 * threshold, plus timeouts on the TC link key exchange and Z2M interview.
 * GPIO3 low enables the switch; GPIO14 selects the antenna (low = onboard
 * ceramic, high = external U.FL). Set APP_RF_USE_EXTERNAL_ANTENNA to 1 only
 * if an antenna is actually connected to the U.FL port. */
#define APP_RF_SWITCH_ENABLE_GPIO   GPIO_NUM_3
#define APP_RF_ANTENNA_SELECT_GPIO  GPIO_NUM_14
#define APP_RF_USE_EXTERNAL_ANTENNA 0

/* ---------------------------------------------------------------------- */
/* Zigbee endpoints (HA profile)                                          */
/* ---------------------------------------------------------------------- */

#define APP_EP_THERMISTOR_1     10 /* Temperature Measurement cluster (0x0402) */
#define APP_EP_THERMISTOR_2     11 /* Temperature Measurement cluster (0x0402) */
#define APP_EP_PUMP_RELAY       12 /* On/Off cluster (0x0006); also hosts the OTA Upgrade client cluster (0x0019) */
#define APP_EP_AUTO_ENABLE      13 /* On/Off cluster (0x0006) - gates hysteresis control */
#define APP_EP_POOL_SETPOINT    14 /* Thermostat cluster (0x0201) - OccupiedHeatingSetpoint */
#define APP_EP_COLLECTOR_FAULT  15 /* On/Off cluster (0x0006) - stale-reading fail-safe flag, THERMISTOR_1 */
#define APP_EP_POOL_FAULT       16 /* On/Off cluster (0x0006) - stale-reading fail-safe flag, THERMISTOR_2 */

/* ZCL string attributes are length-prefixed: first byte = length, then the
 * bytes themselves (no NUL terminator). Keep the \xNN prefix in sync with the
 * string length if you rename these. */
#define APP_ZB_MANUFACTURER_NAME "\x08" "PoolCtrl"
#define APP_ZB_MODEL_IDENTIFIER  "\x08" "TempPump"

#define APP_ZB_STORAGE_PARTITION_NAME "zb_storage"

/* Temperature Measurement cluster's MeasuredValue range, in centidegrees C
 * (e.g. 2345 = 23.45C). TODO: narrow this to your actual expected range. */
#define APP_TEMP_SENSOR_MIN_CENTIDEGREES (-1000)
#define APP_TEMP_SENSOR_MAX_CENTIDEGREES (12000)

/* ---------------------------------------------------------------------- */
/* Control loop timing                                                    */
/* ---------------------------------------------------------------------- */

#define APP_CONTROL_LOOP_INTERVAL_MS 5000

/* Hysteresis thresholds on (temp1 - temp2), in centidegrees C.
 * THRESHOLD_ON must be > THRESHOLD_OFF or the relay will chatter. */
#define APP_DELTA_THRESHOLD_ON_CENTIDEGREES  300 /* 3.00C */
#define APP_DELTA_THRESHOLD_OFF_CENTIDEGREES 200 /* 2.00C */

/* How long a manual on/off write from Home Assistant/Z2M suppresses automatic
 * control before the hysteresis loop resumes driving the relay itself. */
#define APP_MANUAL_OVERRIDE_TIMEOUT_MS (30 * 60 * 1000) /* 30 minutes */

/* Fail-safe for a thermistor channel that reads exactly the same value for
 * too long - seen in practice as a collector reading stuck at a stale,
 * previously-hot value that kept the pump running and actively cooled the
 * pool through a since-cooled collector. Real sensor noise/drift makes a
 * perfectly flat reading implausible over this long, so it's treated as the
 * channel being stuck rather than the temperature genuinely holding still.
 * See pump_control.c's sensor_health_update(). */
#define APP_STALE_READING_TIMEOUT_MS (5 * 60 * 1000) /* 5 minutes */

/* Default pool heating setpoint (APP_EP_POOL_SETPOINT's OccupiedHeatingSetpoint),
 * in centidegrees C. Once the pool thermistor reads at or above this, the
 * hysteresis loop won't (re)start the pump even if the collector is hot
 * enough - see the comment above the setpoint check in pump_control.c for
 * which thermistor is treated as "the pool". Used only until a persisted
 * value is loaded from NVS at boot (see APP_NVS_NAMESPACE below), and again
 * if none has ever been persisted (fresh device / erased NVS). */
#define APP_DEFAULT_POOL_SETPOINT_CENTIDEGREES 3000 /* 30.00C */

/* Namespace/keys for persisting the auto-enable switch (ep 13) and pool
 * setpoint (ep 14) across reboots in the default "nvs" partition - separate
 * from APP_ZB_STORAGE_PARTITION_NAME, which only holds Zigbee network state
 * and is wiped by the BOOT-button factory reset. These survive that reset. */
#define APP_NVS_NAMESPACE       "pool_ctrl"
#define APP_NVS_KEY_AUTO_ENABLE "auto_en"
#define APP_NVS_KEY_SETPOINT    "setpoint"

/* Guaranteed heartbeat ceiling shared by every reporting-capable endpoint's
 * configuration below: even with nothing changed, each pushes an update at
 * least this often. Kept as one shared constant so the "is it still alive"
 * cadence is the same across every endpoint rather than a confusing mix of
 * intervals. */
#define APP_HEARTBEAT_MAX_INTERVAL_S 90

/* Zigbee attribute reporting (Temperature Measurement, endpoints 10 & 11). */
#define APP_REPORT_MIN_INTERVAL_S 5 /* do not report more often than this */
#define APP_REPORT_MAX_INTERVAL_S APP_HEARTBEAT_MAX_INTERVAL_S
#define APP_REPORT_DELTA_CENTIDEGREES 20 /* 0.20C - report early if it changes by at least this much */

/* Zigbee attribute reporting for the On/Off cluster (pump relay ep 12,
 * auto-control switch ep 13). No reportable-change field - On/Off is a
 * discrete attribute type. */
#define APP_ONOFF_REPORT_MIN_INTERVAL_S 0 /* report immediately on every change */
#define APP_ONOFF_REPORT_MAX_INTERVAL_S APP_HEARTBEAT_MAX_INTERVAL_S

/* Zigbee attribute reporting for the pool heating setpoint (Thermostat
 * cluster's OccupiedHeatingSetpoint, endpoint 14). Kept for documentation/
 * in case a future SDK version allocates a native reporting slot for it -
 * as of this SDK version it doesn't, and there's no working fallback either
 * (ezb_zcl_report_attr_cmd_req() was tried and confirmed tied to the same
 * unallocated slot - see the comment above zb_on_off_attr_change_handler in
 * zb_main.c for the full story). Endpoint 14 stays fully readable/writable,
 * just without a proactive heartbeat like the other four endpoints get. */
#define APP_SETPOINT_REPORT_MIN_INTERVAL_S 1
#define APP_SETPOINT_REPORT_MAX_INTERVAL_S APP_HEARTBEAT_MAX_INTERVAL_S
#define APP_SETPOINT_REPORT_DELTA_CENTIDEGREES 10 /* 0.10C */

/* How often zb_main.c re-applies zb_configure_all_reporting() for the
 * lifetime of the connection, not just once at boot.
 *
 * Observed repeatedly in the field: temperature/state reports freeze (Z2M
 * still gets a heartbeat on schedule, but with a stale value that stopped
 * tracking reality) for extended periods, and the only thing that has ever
 * fixed it is Z2M's "Reconfigure" action - which just sends a fresh ZCL
 * Configure Reporting command over the network. That command is handled
 * entirely inside esp-zigbee-lib's own prebuilt binary (not this
 * codebase), so whatever state it resets on the way in is invisible to us -
 * there's no source here to fix. Ruled out as the cause: a stuck ADC
 * reading (the stale-reading fail-safe's fault flags never tripped during
 * these freezes) and RF/WiFi channel interference (recurred even after
 * fixing a confirmed 2.4GHz WiFi/Zigbee channel overlap).
 *
 * Since Reconfigure's effect can't be reproduced by fixing anything in our
 * code, this has the device do the same thing to itself on a timer instead
 * of waiting for a human to notice and click it - see
 * zb_start_reporting_refresh_timer() in zb_main.c. */
#define APP_REPORTING_REFRESH_INTERVAL_MS (30 * 60 * 1000) /* 30 minutes */

/* ---------------------------------------------------------------------- */
/* Over-the-air firmware update (OTA Upgrade cluster, 0x0019, on ep 12)   */
/* ---------------------------------------------------------------------- */

/* This device was never CSA-certified, so there's no officially assigned
 * Zigbee manufacturer code for it - these are private, arbitrary values
 * used only to match the device's OTA client against the image Z2M offers
 * from its local OTA override index (see zigbee2mqtt/ota/README.md). They
 * must stay exactly in sync with the --manufacturer-id/--image-type given
 * to tools/package_ota_image.py when building a release image. */
#define APP_OTA_MANUFACTURER_ID 0x8001
#define APP_OTA_IMAGE_TYPE      0x0001

/* Bump this (and pass a higher --file-version to tools/package_ota_image.py
 * for the new release) every time you cut a release. Z2M/zigbee-herdsman
 * only offers an image whose embedded file version is greater than what the
 * device last reported here (EZB_ZCL_ATTR_OTA_UPGRADE_CURRENT_FILE_VERSION_ID
 * in zb_main.c), so this must be bumped *before* flashing a release that you
 * intend to be the OTA baseline for the next one. */
#define APP_OTA_FILE_VERSION 0x00000001

/* ZCL OTA block size - matches Espressif's own esp-zigbee-sdk OTA client
 * example for this SDK version (examples/ota_upgrade/ota_client). */
#define APP_OTA_DOWNLOAD_BLOCK_SIZE 223

#ifdef __cplusplus
}
#endif
