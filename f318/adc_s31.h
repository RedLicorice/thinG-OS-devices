/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

// THE CALIBRATED ADC OF THE ESP32-S31, for ESP-IDF 6.1. That version reads this ADC with the ideal weights of the bits and
// sets no voltage reference. ESP-IDF 6.1.1 has the calibration, but an app of 6.1.1 does not start
// after a bootloader of 6.1, so a board with that bootloader cannot take it as an update. This file has only the ADC part.
// The method, the registers, the eFuse fields and the numbers come from ESP-IDF 6.1.1
// (esp_hal_ana_conv/adc_hal_sw_weight.c, esp_adc/esp32s31/adc_cali_line_fitting.c, efuse/esp32s31/
// esp_efuse_rtc_calib.c), changed for the public driver of 6.1, the unit ADC2 and its P channels (GPIO51, 53, 55, 57).
// Each file that includes it gets its own static copy.

#include <string.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_check.h"
#include "esp_efuse.h"
#include "esp_private/regi2c_ctrl.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/efuse_hal.h"

#define ADC_S31_BITS    17
#define ADC_S31_SAMPLES 256
#define ADC_S31_BLOCK   0x11  // the analog registers of ADC2
// The slope of a chip with no line in its eFuse. The eFuse can hold 0.85 to 1.05, so without a line a voltage reads low.
// 0.88: a full cell of a JC3636F318 (a day on the charger, about 4130 mV under the load of the board) reads 3635 mV.
#define ADC_S31_K 0.88f

typedef struct {
    float w[ADC_S31_BITS];  // the weight of each bit of the comparator, the top bit first
    float k, b;             // the line of the chip: measured = k * mV + b
} adc_s31_t;

static void adc_s31_reg(uint8_t r, uint8_t msb, uint8_t lsb, uint8_t v)
{
    regi2c_ctrl_write_reg_mask(ADC_S31_BLOCK, 0, r, msb, lsb, v);
}

// the raw bits of the comparator in place of the sum of the ideal weights; done = false: the calibration
static void adc_s31_mode(bool done)
{
    adc_s31_reg(1, 5, 4, 1);  // the voltage reference
    adc_s31_reg(4, 4, 4, 1);  // the raw bits
    adc_s31_reg(0, 0, 0, done);
}

static float adc_s31_code(const adc_s31_t *a, uint32_t raw)
{
    float c = 0;
    for (int i = 0; i < ADC_S31_BITS; i++) {
        c += raw >> (ADC_S31_BITS - 1 - i) & 1 ? a->w[i] : 0;
    }
    return c;
}

// Measure the weights of the top 7 bits against the bits under them: one time, before the first adc_s31_mv(). chan is a
// channel that is ready; its voltage has no effect.
static esp_err_t adc_s31_init(adc_s31_t *a, adc_oneshot_unit_handle_t adc, adc_channel_t chan)
{
    static const int16_t IDEAL[ADC_S31_BITS] = {2048, 1024, 512, 256, 256, 128, 64, 32, 32, 16, 8, 8, 4, 2, 2, 0, 1};
    uint16_t set[7][2][ADC_S31_BITS] = {};  // how many samples have the bit set
    esp_err_t err = ESP_OK;
    for (int i = 0; i < ADC_S31_BITS; i++) {
        a->w[i] = IDEAL[i];
    }
    adc_s31_mode(false);
    vTaskDelay(pdMS_TO_TICKS(20));  // (the reference has a capacitor: a measurement at once gave wrong weights)
    for (int c = 0; c < 7 && err == ESP_OK; c++) {
        adc_s31_reg(2, 7, 0, 2 << c);  // the bit 10 + c
        adc_s31_reg(3, 7, 0, (2 << c) - 1);
        for (int pol = 0; pol < 2; pol++) {
            adc_s31_reg(0, 1, 1, pol);
            for (int n = 0; n < ADC_S31_SAMPLES && err == ESP_OK; n++) {
                int raw = 0;
                err = adc_oneshot_read(adc, chan, &raw);
                for (int i = 0; i < ADC_S31_BITS; i++) {
                    set[c][pol][i] += raw >> (ADC_S31_BITS - 1 - i) & 1;
                }
            }
        }
    }
    adc_s31_reg(2, 7, 0, 0);
    adc_s31_reg(3, 7, 0, 0);
    adc_s31_reg(0, 1, 1, 0);
    adc_s31_mode(true);
    ESP_RETURN_ON_ERROR(err, "adc_s31", "no samples");
    for (int cycle = 0; cycle < 5; cycle++) {  // (each bit uses the new weights of the bits under it)
        for (int c = 0; c < 7; c++) {
            float d = 0;
            for (int i = 0; i < ADC_S31_BITS; i++) {
                d += a->w[i] * (float)(set[c][1][i] - set[c][0][i]);
            }
            a->w[6 - c] += d / (2 * ADC_S31_SAMPLES);
        }
    }
    a->k = ADC_S31_K;
    a->b = 0;
    if (efuse_hal_blk_version() >= 2) {  // (an older chip has no line)
        const esp_efuse_desc_t k = {EFUSE_BLK9, 84, 11}, b = {EFUSE_BLK9, 95, 10};
        const esp_efuse_desc_t *kf[] = {&k, NULL}, *bf[] = {&b, NULL};
        uint32_t kv = 0, bv = 0;
        ESP_RETURN_ON_ERROR(esp_efuse_read_field_blob(kf, &kv, 11), "adc_s31", "eFuse");
        ESP_RETURN_ON_ERROR(esp_efuse_read_field_blob(bf, &bv, 10), "adc_s31", "eFuse");
        a->k = (float)(kv + 8500) / 10000;
        a->b = (float)(bv & 0x1FF) / (bv & 0x200 ? -10000 : 10000);
    }
    return ESP_OK;
}

// the mean of n samples of a P channel in mV, or a value under 0 (no reading)
static float adc_s31_mv(const adc_s31_t *a, adc_oneshot_unit_handle_t adc, adc_channel_t chan, int n)
{
    float sum = 0;
    int got = 0;
    adc_s31_mode(true);
    for (int i = 0; i < n; i++) {
        int raw;
        if (adc_oneshot_read(adc, chan, &raw) == ESP_OK) {
            sum += adc_s31_code(a, (uint32_t)raw);
            got++;
        }
    }
    // (the code 0 is -2000 mV, the code 4393 is 2000 mV)
    return got ? (sum / (float)got * (4000.0f / 4393) - 2000 - a->b) / a->k : -1;
}
