/*
 * Minimal OpenTherm master example for the RMT backend.
 *
 *   idf.py set-target esp32c6
 *   idf.py menuconfig     # component config -> OpenTherm RMT driver
 *   idf.py -p COM7 flash monitor
 *
 * Wiring: the OpenTherm interface (the small opto/MOSFET board) drives one
 * line towards the boiler; RX is the opentherm/ticker pin you sample, TX is
 * the pin that drives the interface. Set them in menuconfig (see
 * CONFIG_EXAMPLE_OT_PIN_IN / CONFIG_EXAMPLE_OT_PIN_OUT below) or change the
 * defaults here.
 */

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"

#include "opentherm_rmt.h"

/* ESP32-H2 has no GPIO22/GPIO23; pick pins that exist on your board. */
#ifndef CONFIG_EXAMPLE_OT_PIN_IN
#define CONFIG_EXAMPLE_OT_PIN_IN  4
#endif
#ifndef CONFIG_EXAMPLE_OT_PIN_OUT
#define CONFIG_EXAMPLE_OT_PIN_OUT 5
#endif

static const char *TAG = "ot-rmt-example";

/* Called from the driver when a transaction completes (may run in ISR
 * context with the RMT backend, so keep it short). */
static void IRAM_ATTR ot_response_callback(unsigned long response,
                                           open_therm_response_status_t status)
{
    (void)response;
    (void)status;
}

static void ot_poll_task(void *arg)
{
    (void)arg;

    for (;;) {
        unsigned long status = esp_ot_set_boiler_status(
            /* CH */ false, /* DHW */ true, /* cooling */ false,
            /* OTC */ false, /* CH2 */ false);

        open_therm_response_status_t st = esp_ot_get_last_response_status();
        if (st == OT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "flame=%d ch=%d dhw=%d fault=%d",
                     esp_ot_is_flame_on(status),
                     esp_ot_is_central_heating_active(status),
                     esp_ot_is_hot_water_active(status),
                     esp_ot_is_fault(status));
            ESP_LOGI(TAG, "flow=%.1f C dhw=%.1f C modulation=%.0f %%",
                     esp_ot_get_boiler_temperature(),
                     esp_ot_get_dhw_temperature(),
                     esp_ot_get_modulation());
        } else if (st == OT_STATUS_TIMEOUT) {
            ESP_LOGW(TAG, "OpenTherm timeout (no reply from the boiler)");
        } else if (st == OT_STATUS_INVALID) {
            ESP_LOGW(TAG, "OpenTherm invalid frame");
        } else if (st == OT_STATUS_UNSUPPORTED) {
            ESP_LOGI(TAG, "OpenTherm: boiler does not support the data id");
        } else {
            ESP_LOGW(TAG, "OpenTherm not initialised (%d)", (int)st);
        }

        /* OpenTherm masters run at roughly one frame per second; do not hammer
         * the bus. */
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    esp_err_t err = esp_ot_init(CONFIG_EXAMPLE_OT_PIN_IN,
                                CONFIG_EXAMPLE_OT_PIN_OUT,
                                /* is_slave */ false,
                                ot_response_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ot_init failed: %s", esp_err_to_name(err));
        return;
    }

    xTaskCreate(ot_poll_task, "ot-poll", 4096, NULL, 5, NULL);
}