#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "app_config.h"
#include "zb_main.h"
#include "pump_control.h"

/* Route the radio to an antenna before the Zigbee stack starts - see
 * APP_RF_SWITCH_ENABLE_GPIO in app_config.h. */
static void rf_switch_init(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << APP_RF_SWITCH_ENABLE_GPIO) | (1ULL << APP_RF_ANTENNA_SELECT_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    gpio_set_level(APP_RF_SWITCH_ENABLE_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(100)); /* let the switch power up before selecting */
    gpio_set_level(APP_RF_ANTENNA_SELECT_GPIO, APP_RF_USE_EXTERNAL_ANTENNA ? 1 : 0);
    ESP_LOGI("MAIN", "RF switch enabled, using %s antenna",
             APP_RF_USE_EXTERNAL_ANTENNA ? "external U.FL" : "onboard ceramic");
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());

    rf_switch_init();
    zb_main_start();
    pump_control_start();
}
