/**
 ******************************************************************************
 * @file        : main.cpp
 * @brief       : Electric Latch example
 * @author      : Jacques Supcik <jacques@supcik.net>
 * @date        : 20 November 2024
 ******************************************************************************
 * @copyright   : Copyright (c) 2024 Jacques Supcik
 * @attention   : SPDX-License-Identifier: MIT
 ******************************************************************************
 * @details
 *
 ******************************************************************************
 */

#include <inttypes.h>
#include <unistd.h>

#include <memory>

#include "e_latch.hpp"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "status_led.hpp"
#include "status_led/ws2812_led_device.hpp"

extern "C" {
void app_main(void);
}

static const char* kTag = "app";

static const gpio_num_t kActuatorPin = GPIO_NUM_14;
static const gpio_num_t kSensorPin = GPIO_NUM_21;

void app_main(void) {
    ESP_LOGI(kTag, "Starting App");

    StatusLed led(
        std::make_unique<status_led::Ws2812Led>(GPIO_NUM_47, LED_STRIP_COLOR_COMPONENT_FMT_RGB));

    GpioElatch latch(kActuatorPin, kSensorPin);

    while (true) {
        ESP_LOGI(kTag, "Locking");
        led.On(StatusLed::kRed);
        latch.Lock();
        vTaskDelay(pdMS_TO_TICKS(5000));
        ESP_LOGI(kTag, "Unlocking");
        led.On(StatusLed::kGreen);
        latch.Unlock();
        vTaskDelay(pdMS_TO_TICKS(30000));
    }
}
