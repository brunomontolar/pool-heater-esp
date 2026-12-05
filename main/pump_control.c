#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app_config.h"
#include "i2c_bus.h"
#include "ads1115.h"
#include "thermistor.h"
#include "relay.h"
#include "zb_main.h"
#include "pump_control.h"

static const char *TAG = "PUMP_CTRL";

static ads1115_handle_t s_adc;

/* Generic 10k NTC (B=3950), each with a 10k fixed resistor from 3.3V to the
 * ADS1115 input (NTC to GND) - see thermistor.c for the divider topology. */
static const thermistor_params_t s_therm_params = {
    .b_coefficient = 3950.0f,
    .r25_ohms = 10000.0f,
    .divider_r_ohms = 10000.0f,
    .supply_voltage = 3.3f,
    .adc_fullscale_voltage = 4.096f, /* matches ADS1115_CFG_PGA_4_096V */
};

/* Hysteresis state: the last commanded pump state, decided purely from the
 * temperature delta. */
static bool s_pump_commanded_on = false;

/* How many consecutive identical readings count as "stuck" rather than a
 * genuinely stable temperature - see APP_STALE_READING_TIMEOUT_MS. */
#define STALE_READING_CYCLES (APP_STALE_READING_TIMEOUT_MS / APP_CONTROL_LOOP_INTERVAL_MS)

typedef struct {
    int16_t last_centidegrees;
    uint32_t unchanged_cycles;
    bool fault;
} sensor_health_t;

/* INT16_MIN as the initial "last" value is never a plausible real reading,
 * so the first successful read always counts as a change instead of
 * tripping a false fault at boot. */
static sensor_health_t s_collector_health = { .last_centidegrees = INT16_MIN };
static sensor_health_t s_pool_health = { .last_centidegrees = INT16_MIN };

/* Returns true once `centidegrees` has read identically for
 * STALE_READING_CYCLES in a row. Observed in the field: a collector
 * thermistor stuck reporting a stale, previously-hot value kept the pump
 * running and actively cooled the pool through a since-cooled collector -
 * real sensor noise/drift makes a perfectly flat reading implausible over
 * this long, so it's treated as the channel being stuck rather than the
 * temperature genuinely holding still. */
static bool sensor_health_update(sensor_health_t *health, int16_t centidegrees)
{
    if (centidegrees == health->last_centidegrees) {
        health->unchanged_cycles++;
    } else {
        health->last_centidegrees = centidegrees;
        health->unchanged_cycles = 0;
    }
    return health->unchanged_cycles >= STALE_READING_CYCLES;
}

static void pump_control_task(void *arg)
{
    for (;;) {
        int16_t raw1 = 0, raw2 = 0;
        esp_err_t err1 = ads1115_read_channel(s_adc, APP_ADS1115_CH_THERM1, &raw1);
        esp_err_t err2 = ads1115_read_channel(s_adc, APP_ADS1115_CH_THERM2, &raw2);

        if (err1 != ESP_OK || err2 != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read thermistors (err1=0x%x err2=0x%x)", err1, err2);
            vTaskDelay(pdMS_TO_TICKS(APP_CONTROL_LOOP_INTERVAL_MS));
            continue;
        }

        float t1_c = thermistor_raw_to_celsius(raw1, &s_therm_params);
        float t2_c = thermistor_raw_to_celsius(raw2, &s_therm_params);
        int16_t t1_centidegrees = (int16_t)(t1_c * 100.0f);
        int16_t t2_centidegrees = (int16_t)(t2_c * 100.0f);

        zb_main_report_temperature(APP_EP_THERMISTOR_1, t1_centidegrees);
        zb_main_report_temperature(APP_EP_THERMISTOR_2, t2_centidegrees);

        bool t1_stuck = sensor_health_update(&s_collector_health, t1_centidegrees);
        bool t2_stuck = sensor_health_update(&s_pool_health, t2_centidegrees);
        if (t1_stuck != s_collector_health.fault) {
            s_collector_health.fault = t1_stuck;
            ESP_LOGW(TAG, "Collector thermistor reading %s",
                     t1_stuck ? "stuck (unchanged for 5+ min) - forcing pump off" : "recovered");
        }
        if (t2_stuck != s_pool_health.fault) {
            s_pool_health.fault = t2_stuck;
            ESP_LOGW(TAG, "Pool thermistor reading %s",
                     t2_stuck ? "stuck (unchanged for 5+ min) - forcing pump off" : "recovered");
        }
        zb_main_report_sensor_fault(APP_EP_COLLECTOR_FAULT, s_collector_health.fault);
        zb_main_report_sensor_fault(APP_EP_POOL_FAULT, s_pool_health.fault);
        bool sensor_fault = s_collector_health.fault || s_pool_health.fault;

        int32_t delta_centidegrees = (int32_t)t1_centidegrees - (int32_t)t2_centidegrees;

        bool override_active = zb_main_is_manual_override_active();
        bool auto_enabled = zb_main_is_auto_control_enabled();
        if (!override_active) {
            if (auto_enabled && !sensor_fault) {
                /* t2 (APP_EP_THERMISTOR_2) is treated as the pool-water
                 * sensor and t1 (collector) as the heat source, matching the
                 * existing delta convention below (ON when the collector is
                 * hotter than the pool). If your wiring has THERM1/THERM2
                 * swapped, swap which one is compared against the setpoint
                 * here too. Reaching the setpoint behaves like the OFF
                 * threshold: it stops the pump immediately and blocks new ON
                 * commands, rather than just blocking the ON transition -
                 * otherwise the pump could keep running past the setpoint
                 * for a while inside the hysteresis dead zone. */
                int16_t setpoint_centidegrees = zb_main_get_pool_setpoint_centidegrees();
                bool setpoint_reached = t2_centidegrees >= setpoint_centidegrees;

                if (!setpoint_reached && delta_centidegrees > APP_DELTA_THRESHOLD_ON_CENTIDEGREES) {
                    s_pump_commanded_on = true;
                } else if (setpoint_reached || delta_centidegrees < APP_DELTA_THRESHOLD_OFF_CENTIDEGREES) {
                    s_pump_commanded_on = false;
                }
            } else {
                s_pump_commanded_on = false;
            }
            /* Always (re-)apply, even when unchanged: this self-heals the
             * relay/attribute state back to our hysteresis decision after a
             * manual override window ends, at the cost of a harmless
             * redundant write most cycles (same GPIO level = no relay
             * chatter). */
            zb_main_set_pump_state(s_pump_commanded_on);
        }

        ESP_LOGI(TAG, "T1=%.2fC T2=%.2fC delta=%.2fC pump=%s%s%s%s", t1_c, t2_c, (double)(t1_c - t2_c),
                 s_pump_commanded_on ? "ON" : "OFF", override_active ? " (manual override active)" : "",
                 (!override_active && !auto_enabled) ? " (auto control disabled)" : "",
                 sensor_fault ? " (SENSOR FAULT - stuck reading)" : "");

        vTaskDelay(pdMS_TO_TICKS(APP_CONTROL_LOOP_INTERVAL_MS));
    }
}

void pump_control_start(void)
{
    ESP_ERROR_CHECK(i2c_bus_init());
    ESP_ERROR_CHECK(ads1115_init(i2c_bus_get_handle(), &s_adc));
    ESP_ERROR_CHECK(relay_init());
    xTaskCreate(pump_control_task, "pump_control", 4096, NULL, 4, NULL);
}
