/*
 * Zigbee stack bring-up: one 7-endpoint HA device (two Temperature
 * Measurement sensors, one On/Off-controlled mains relay, an On/Off
 * auto-control kill switch, a Thermostat-cluster heating setpoint, and two
 * On/Off stale-reading fail-safe flags) joining an existing Zigbee2MQTT
 * (SLZB-06) network as a Router.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Starts the Zigbee stack task. Call once from app_main(). */
void zb_main_start(void);

/* Push a new temperature reading (centidegrees C, e.g. 2345 = 23.45C) to the
 * Temperature Measurement cluster on the given endpoint (APP_EP_THERMISTOR_1
 * or APP_EP_THERMISTOR_2). Safe to call from any task. */
void zb_main_report_temperature(uint8_t endpoint_id, int16_t centidegrees);

/* Drive the pump relay's On/Off attribute from the automatic control loop.
 * Safe to call from any task. Do not call this to reflect a manually
 * overridden state - that path is handled internally when Home
 * Assistant/Z2M writes the attribute directly. */
void zb_main_set_pump_state(bool on);

/* Push the stale-reading fail-safe flag (APP_EP_COLLECTOR_FAULT or
 * APP_EP_POOL_FAULT) to the corresponding On/Off attribute. Safe to call
 * from any task. Purely a diagnostic indicator - nothing reads this back on
 * the device side, so a stray network write to it has no effect and gets
 * overwritten on the next control loop cycle anyway. */
void zb_main_report_sensor_fault(uint8_t endpoint_id, bool faulted);

/* True if a manual on/off write from the network is still within its
 * override window (see APP_MANUAL_OVERRIDE_TIMEOUT_MS in app_config.h).
 * Automatically clears itself once the timeout elapses. The automatic
 * control loop should skip driving the relay while this returns true. */
bool zb_main_is_manual_override_active(void);

/* True if the automatic hysteresis loop is allowed to drive the pump relay
 * (APP_EP_AUTO_ENABLE's On/Off attribute). Defaults to true unless a
 * persisted value is found in NVS (APP_NVS_NAMESPACE); toggled false from
 * Home Assistant/Z2M pauses automatic control entirely and persists across
 * reboots - the hysteresis loop should force the relay off and skip its
 * decision logic while this returns false. Does not affect manual on/off
 * writes to the pump relay itself (APP_EP_PUMP_RELAY /
 * zb_main_is_manual_override_active()). */
bool zb_main_is_auto_control_enabled(void);

/* Current pool heating setpoint (centidegrees C, APP_EP_POOL_SETPOINT's
 * OccupiedHeatingSetpoint attribute). Defaults to
 * APP_DEFAULT_POOL_SETPOINT_CENTIDEGREES unless a persisted value is found in
 * NVS (APP_NVS_NAMESPACE); changes from Home Assistant/Z2M persist across
 * reboots. */
int16_t zb_main_get_pool_setpoint_centidegrees(void);

#ifdef __cplusplus
}
#endif
