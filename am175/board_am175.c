// Board support for the Waveshare ESP32-S3-Touch-AMOLED-1.75C. It has the same API as board.c (see
// board.h). The build uses this file in place of board.c when CONFIG_TFN_TARGET_AMOLED175 is on. The pins and the
// panel start list come from the Waveshare BSP (waveshare/esp32_s3_touch_amoled_1_75c 3.0.0).
//
// Screen: CO5300 AMOLED, 466 x 466 round, QSPI (CS 12, CLK 38, D0..D3 4..7, RESET GPIO1), no backlight (the brightness
//         is the command 51h). The panel RAM is wider than the glass: the first visible column is 6 (GAP_X).
// Touch:  CST9217 at 0x5A (INT 11, RESET 2), the X and Y axes mirrored (the BSP).
// I2C:    one bus (SDA 15, SCL 14): CST9217 0x5A, AXP2101 0x34, ES8311 0x18, ES7210 0x40, QMI8658 0x6B. No clock chip.
// Power:  AXP2101. This code does not change its rails (the start-up values power the board); it reads the battery and
//         the PWR key, and it stops the power.
// Sound:  ES8311 (speaker) and ES7210 (two microphones) on I2S (audio.c); the amplifier on GPIO46 (high = on).
// No SD card. BOOT key: GPIO0 (low = down; a short push = back, as PWR).
//
// THE M5STACK STOPWATCH (CONFIG_TFN_TARGET_STOPWATCH, boards/stopwatch) uses this file too: the same CO5300 panel
// (466 x 466, the first visible column 6) and so the same pictures. Its own parts are in the "#if SW" blocks:
// Screen: QSPI (CS 39, CLK 40, D0..D3 41 42 46 45); its power (L3B_EN) and its reset are pins of the M5IOE1.
// Touch:  a CST820 at 0x15 (one point, the coordinates in half panel px) or a CST9217 at 0x5A (as the 1.75C), INT 13;
//         the reset is a pin of the M5IOE1. board_init() finds the chip.
// I2C:    one bus (SDA 47, SCL 48): M5PM1 0x6E (power), M5IOE1 0x4F (an IO expander), ES8311 0x18, BMI270 0x68,
//         RX8130 0x32 (no driver), NFC 0x50. The M5PM1 and the M5IOE1 take 100 kHz.
// Power:  the M5PM1: the battery and VIN voltages, the charger state (its GPIO2), the power key (a short push = PWR;
//         this code turns off the reset of a single click; a double click turns the board off, as M5Stack made it),
//         the power off (the command 0xA1).
// Keys:   KEY A (yellow, GPIO2, low = down) = the BOOT key; KEY B (blue, GPIO1) and the power key = the PWR key.
// Sound:  ES8311 (the speaker and the microphone) on I2S (audio.c); the amplifier AW8737A: the pin 10 of the M5IOE1
//         and GPIO14.
// Motor:  the vibration motor on the pin 9 of the M5IOE1 = its PWM 1 (board_haptic()).
//
// THE PICTURE: every app must look good on the panel from the start. The panel is a circle of 466 px:
// - a round layout (app_t.round, the native frame of the Watcher: 412 x 412): scaled by 466 / 412 to the whole circle;
// - the other apps (the CoreS3 frame, 240 x 320 or 320 x 240): all of the frame shows, scaled to 280 x 372 (it touches
//   the circle at its corners), and the rest of the circle is THE AMBIENT BORDER: the colours at the edges of the app,
//   spread out to the edge of the circle, soft, darker to the outside, with a thin dark line round the picture
//   ("FIT + AMBIENT").
// Both frames turn with the orientation (the motion sensor), as on the AMOLED-1.8. Only the rows of the circle go to the
// panel (each chunk of rows gets the window of its widest row).
// BOARD_TOUCH_LOGICAL: board_touch_points() gives logical points of the frame now (the scale, the turn, the border).

#include "tfn_util.h"
#include "sdkconfig.h"

#if CONFIG_TFN_TARGET_AMOLED175 || CONFIG_TFN_TARGET_STOPWATCH

#if CONFIG_TFN_TARGET_STOPWATCH
#define SW 1
#else
#define SW 0
#endif

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_io_spi.h"
#if CONFIG_TFN_FREE_ROTATE
#include "esp_lcd_panel_io_interface.h"  // (esp_lcd_panel_io_t: the stream of the free turn)
#endif
#include "esp_heap_caps.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "board.h"
#include "board_i2c.h"
#include "pmic_axp2101.h"
#include "gfx.h"
#include "settings.h"
#include "rotate.h"

#if SW
#include <stdio.h>
#include "haptic.h"
#endif

_Static_assert(LCD_W == 240 && LCD_H == 320, "the AMOLED-1.75C uses the CoreS3 frame: LCD_W 240, LCD_H 320 in board.h");
_Static_assert(BOARD_NATIVE_W == 412 && BOARD_NATIVE_H == 412, "the round frame of the AMOLED-1.75C is 412 x 412");

static const char *TAG = "board";

#if SW
#define PIN_I2C_SDA GPIO_NUM_47
#define PIN_I2C_SCL GPIO_NUM_48
#define PIN_LCD_CS  GPIO_NUM_39
#define PIN_LCD_CLK GPIO_NUM_40
#define PIN_LCD_D0  GPIO_NUM_41
#define PIN_LCD_D1  GPIO_NUM_42
#define PIN_LCD_D2  GPIO_NUM_46
#define PIN_LCD_D3  GPIO_NUM_45
#define PIN_TP_INT  GPIO_NUM_13
#define PIN_PA      GPIO_NUM_14
#define PIN_KEY_A   GPIO_NUM_2
#define PIN_KEY_B   GPIO_NUM_1
#define TP_ADDR     0x5A  // the CST9217 (some boards)
#define CST_ADDR    0x15  // the CST820 (the other boards)
#define PM1_ADDR    0x6E
#define IOE_ADDR    0x4F
#define IOE_ADDR2   0x6F
#define PM1_HZ      100000
// the pins of the M5IOE1 (bit = pin - 1 of the 16-bit registers, low byte first)
#define IOE_MUX     (1u << 0)  // the pins 3 / 5 of the socket: 0 = UART0 (GPIO43 / 44), 1 = USB
#define IOE_AU_EN   (1u << 2)  // the power of the codec and of the microphone
#define IOE_TP_RST  (1u << 3)
#define IOE_LCD_RST (1u << 4)
#define IOE_L3B_EN  (1u << 7)  // the power of the screen
#define IOE_MOTOR   (1u << 8)  // the vibration motor (PWM 1)
#define IOE_SPK     (1u << 9)  // the amplifier
#define IOE_OUTS    (IOE_MUX | IOE_AU_EN | IOE_TP_RST | IOE_LCD_RST | IOE_L3B_EN | IOE_MOTOR | IOE_SPK)
#else
#define PIN_I2C_SDA GPIO_NUM_15
#define PIN_I2C_SCL GPIO_NUM_14
#define PIN_LCD_CS  GPIO_NUM_12
#define PIN_LCD_CLK GPIO_NUM_38
#define PIN_LCD_D0  GPIO_NUM_4
#define PIN_LCD_D1  GPIO_NUM_5
#define PIN_LCD_D2  GPIO_NUM_6
#define PIN_LCD_D3  GPIO_NUM_7
#define PIN_LCD_RST GPIO_NUM_1
#define PIN_LCD_TE  GPIO_NUM_13  // the tear signal of the panel: high in the blank between two scans
#define PIN_TP_INT  GPIO_NUM_11
#define PIN_TP_RST  GPIO_NUM_2
#define PIN_PA      GPIO_NUM_46
#define PIN_BOOT    GPIO_NUM_0

#define TP_ADDR 0x5A
#endif

#define PKEY_SHORT 0x08
#define PKEY_ALL   0x0F

#define TP_ACK 0xAB  // byte 6 of a good report

// the panel and the pictures on it
#define PANEL         466
#define GAP_X         6               // the first visible column of the panel RAM
#define NAT           BOARD_NATIVE_W  // the round frame: 412 x 412
#define PIC_X0        94              // the CoreS3 frame (physical 240 x 320) at 280 x 372
#define PIC_Y0        47
#define PIC_W         280
#define PIC_H         372
#define LINE_W        2  // the dark line round the picture
#define LCD_HOST      SPI2_HOST
#define LCD_PCLK_HZ   (CONFIG_TFN_LCD_PCLK_MHZ * 1000 * 1000)
#define QSPI_OP_CMD   0x02u
#define QSPI_OP_COLOR 0x32u
#define CHUNK_ROWS    6                         // (6, not 8: this keeps internal RAM free for the Bluetooth)
#define CHUNK_BYTES   (PANEL * CHUNK_ROWS * 2)  // 5592 bytes
#define CHUNKS        ((PANEL + CHUNK_ROWS - 1) / CHUNK_ROWS)

#define KEY_LATCH_MS 150
#define KEY_POLL_MS  30

static i2c_master_bus_handle_t s_bus;
#if SW
static i2c_master_dev_handle_t s_tp, s_pm1, s_ioe;
static bool s_cst;  // the touch chip is the CST820 (tp_find)
#else
static i2c_master_dev_handle_t s_axp, s_tp;
#endif
static volatile uint32_t s_key_until;
static uint32_t s_key_polled;
#if !SW && !CONFIG_TFN_BOOT_HOLD_OFF
static bool s_boot_down;
#endif

static esp_lcd_panel_io_handle_t s_io;
static SemaphoreHandle_t s_dma_free;
static uint16_t *s_dma_buf[2];
static QueueHandle_t s_flush_q;
// A job of the flush task: a frame, or a list of panel commands. The flush task is the ONE task that uses the screen
// bus, and the interrupt of the bus is on its core (lcd_init). The bus lock of ESP-IDF (spi_bus_lock.c, bg_exit_core)
// reads `acquiring_dev` two times in the interrupt; a task of the other core that released the bus between the two
// reads made the pointer NULL: LoadProhibited at address 8. The round flush does about 1000 short commands a second.
enum {
    JOB_FRAME,
    JOB_START,
    JOB_BRIGHT,
    JOB_SLEEP,
    JOB_WAKE,
    JOB_OFF
};
typedef struct {
    const uint16_t *fb;
    int orient;
    uint8_t job;  // JOB_*
    uint8_t arg;  // JOB_BRIGHT: the level
} frame_t;
static SemaphoreHandle_t s_flush_idle;
static uint8_t s_bright = 0;  // the 51h value now
static bool s_spk_on = true, s_scr_sleep;
static volatile int s_shown = -1;
static int64_t s_wait_us;
static int64_t s_t_band,
        s_t_hrow;  // (the flush log: the time of the band loads and the row scales)                   // (the flush log: the time spent waiting for a free DMA buffer)           // the orient (with ORIENT_NATIVE) of the last frame: the touch maps by it

// ---------------------------------------------------------------- the tear signal (TE)
// The panel shows its RAM at 59.5 Hz (a scan of 16.8 ms), row 0 first, and a flush of the round frame takes about the
// same time. With no sync, the scan crosses the rows that the flush writes, and a moving picture (a scroll) shows a
// tear line. A start together with the scan is not safe either: at almost the same speed, a little jitter lets the scan
// pass the flush. So the flush starts when the scan is at the middle of the panel (half a scan after the end of the
// blank, the falling edge of TE): the scan shows the old rows below, then the next scan follows the flush from row 0
// half a panel behind it. No tear for a flush of about 1/3 to 1.5 scans. No TE pulse (the StopWatch, a panel fault):
// no wait.
#if !SW
#define TE_WAIT_MS 25  // (a scan is about 17 ms)
#define TE_GIVE_UP 10  // the frames with no TE pulse before the flush stops to wait for it
static SemaphoreHandle_t s_te_sem;
static volatile uint32_t s_te_pulses;
static volatile int64_t s_te_rise, s_te_high_us, s_te_fall, s_te_period_us = 16800;
static int s_te_misses;  // the frames in a row with no pulse
static bool s_te_off;
static uint32_t s_te_late;  // the frames of the log time with no pulse

static void IRAM_ATTR te_isr(void *arg)
{
    (void)arg;
    const int64_t t = esp_timer_get_time();
    if (gpio_get_level(PIN_LCD_TE)) {
        s_te_rise = t;
        return;
    }
    s_te_high_us = t - s_te_rise;
    if (s_te_fall && t - s_te_fall < 30000) {
        s_te_period_us = t - s_te_fall;
    }
    s_te_fall = t;
    s_te_pulses++;
    BaseType_t woke = pdFALSE;
    xSemaphoreGiveFromISR(s_te_sem, &woke);
    portYIELD_FROM_ISR(woke);
}

static void te_init(void)
{
    s_te_sem = xSemaphoreCreateBinary();
    gpio_config_t te = {.pin_bit_mask = 1ULL << PIN_LCD_TE, .mode = GPIO_MODE_INPUT, .intr_type = GPIO_INTR_ANYEDGE};
    const esp_err_t e = gpio_install_isr_service(0);
    if (!s_te_sem || gpio_config(&te) != ESP_OK || (e != ESP_OK && e != ESP_ERR_INVALID_STATE) ||
        gpio_isr_handler_add(PIN_LCD_TE, te_isr, NULL) != ESP_OK) {
        ESP_LOGW(TAG, "no TE: the flush does not wait for the scan");
        s_te_off = true;
    }
}

// the flush task, before a frame: wait for the start of the next scan
static void te_wait(void)
{
    if (s_te_off) {
        return;
    }
    xSemaphoreTake(s_te_sem, 0);  // (an old pulse: the scan is in the middle of the panel now)
    if (xSemaphoreTake(s_te_sem, pdMS_TO_TICKS(TE_WAIT_MS)) == pdTRUE) {
        s_te_misses = 0;
        const int64_t mid = s_te_fall + s_te_period_us / 2 - esp_timer_get_time();  // (the scan at the middle)
        if (mid >= 1000) {
            vTaskDelay(pdMS_TO_TICKS(mid / 1000));
        }
        return;
    }
    s_te_late++;
    if (++s_te_misses >= TE_GIVE_UP) {
        ESP_LOGW(TAG, "no TE pulse in %d frames: the flush does not wait for the scan", TE_GIVE_UP);
        s_te_off = true;
    }
}
#else
static void te_init(void)
{
}
static void te_wait(void)
{
}
#endif

void board_round_fit(bool on)
{
    (void)on;  // (all of the frame always shows here: the ambient border)
}

// ---------------------------------------------------------------- I2C

static void i2c_init(void)
{
    i2c_master_bus_config_t bc = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = PIN_I2C_SDA,
            .scl_io_num = PIN_I2C_SCL,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &s_bus));
#if SW
    s_pm1 = add_dev_hz(s_bus, PM1_ADDR, PM1_HZ);
#else
    s_axp = add_dev(s_bus, AXP_ADDR);
    s_tp = add_dev(s_bus, TP_ADDR);
#endif
}

board_ver_t board_version(void)
{
    return BOARD_V2;
}

i2c_master_bus_handle_t board_i2c0(void)
{
    return s_bus;
}

#if SW
// ---------------------------------------------------------------- M5PM1 and M5IOE1 (the M5Stack StopWatch)
// The registers come from the M5Stack libraries M5PM1 and M5IOE1 (MIT) and the start list of M5GFX for the StopWatch.
static uint8_t s_pm_wake, s_pm_src;  // the wake flags (0x05) and the power source (0x04) of the M5PM1 at the start
static int s_pmu_rst;                // the reset reason of the ESP32 at the start
static uint16_t s_ioe_out;           // the output bits of the M5IOE1 now
static uint8_t s_ioe_addr;
static SemaphoreHandle_t s_ioe_lock;

static esp_err_t reg_write16(i2c_master_dev_handle_t dev, uint8_t reg, uint16_t v)
{
    uint8_t b[3] = {reg, (uint8_t)v, (uint8_t)(v >> 8)};  // (the low byte first)
    return i2c_master_transmit(dev, b, sizeof b, I2C_TIMEOUT_MS);
}
static uint16_t reg_read16(i2c_master_dev_handle_t dev, uint8_t reg, esp_err_t *err)
{
    uint8_t b[2] = {0, 0};
    const esp_err_t e = reg_read(dev, reg, b, 2);
    if (err) {
        *err = e;
    }
    return (uint16_t)(b[0] | b[1] << 8);
}
// set the bits of `on` and clear the bits of `off` in one register
static void reg_bits(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t on, uint8_t off)
{
    uint8_t v = 0;
    if (reg_read(dev, reg, &v, 1) == ESP_OK) {
        reg_write(dev, reg, (uint8_t)((v & ~off) | on));
    }
}

static void pm1_init(void)
{
    uint8_t id = 0, model = 0, fw = 0;
    esp_err_t e = ESP_FAIL;
    for (int i = 0; i < 20 && e != ESP_OK; i++) {
        e = reg_read(s_pm1, 0x00, &id, 1);
        if (e != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "M5PM1: no answer at 0x%02X", PM1_ADDR);
        return;
    }
    reg_read(s_pm1, 0x01, &model, 1);
    reg_read(s_pm1, 0x03, &fw, 1);
    reg_write(s_pm1, 0x09, 0x00);       // I2C: 100 kHz, no sleep (in its sleep the chip does not answer)
    reg_write(s_pm1, 0x0A, 0x00);       // its watchdog off (it is on at the start: it resets the board)
    reg_bits(s_pm1, 0x06, 0x07, 0x10);  // the 3.3 V LDO, the 5 V DCDC and the charger on; the LED off (pm1_key_task)
    reg_bits(s_pm1, 0x07, 0x20, 0);     // the LDO stays on at the power off (the clock chip keeps the time)
    reg_bits(s_pm1, 0x49, 0x01, 0);     // a single click of the power key does not reset the board (it is PWR)
    reg_bits(s_pm1, 0x16, 0, 0xF0);     // GPIO2 (CHG_STAT) and GPIO3 (CHG_PROG): plain GPIO
    reg_bits(s_pm1, 0x13, 0, 0x08);     // GPIO3 push-pull
    reg_bits(s_pm1, 0x11, 0, 0x08);     // GPIO3 low = the charge current 425 mA
    reg_bits(s_pm1, 0x10, 0x08, 0x04);  // GPIO3 an output, GPIO2 an input (low = it charges)
    reg_bits(s_pm1, 0x14, 0, 0x30);     // GPIO2 with no pull
    reg_read(s_pm1, 0x04, &s_pm_src, 1);
    reg_read(s_pm1, 0x05, &s_pm_wake, 1);
    reg_write(s_pm1, 0x05, 0);  // (the wake flags of the next start)
    s_pmu_rst = (int)esp_reset_reason();
    ESP_LOGI(TAG, "M5PM1: ID 0x%02X, model 0x%02X, firmware %d", id, model, fw);
    board_pmu_log(0);
}

static void ioe_set(uint16_t bits, bool on)
{
    if (!s_ioe) {
        return;
    }
    xSemaphoreTake(s_ioe_lock, portMAX_DELAY);
    s_ioe_out = on ? (uint16_t)(s_ioe_out | bits) : (uint16_t)(s_ioe_out & ~bits);
    reg_write16(s_ioe, 0x05, s_ioe_out);
    xSemaphoreGive(s_ioe_lock);
}

// The M5IOE1 starts later than the M5PM1 (M5GFX waits up to 0.5 s). Its outputs keep their levels over a reset of
// the ESP32: this sets each one again. The screen and the touch stay in reset for 10 ms.
static void ioe_init(void)
{
    s_ioe_lock = xSemaphoreCreateMutex();
    static const uint8_t ADDRS[2] = {IOE_ADDR, IOE_ADDR2};
    for (int t = 0; t < 50 && !s_ioe; t++) {
        for (int a = 0; a < 2 && !s_ioe; a++) {
            if (i2c_master_probe(s_bus, ADDRS[a], 20) == ESP_OK) {
                s_ioe = add_dev_hz(s_bus, ADDRS[a], PM1_HZ);
                s_ioe_addr = ADDRS[a];
            }
        }
        if (!s_ioe) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    if (!s_ioe) {
        ESP_LOGE(TAG, "M5IOE1: no answer (no power for the screen)");
        return;
    }
    uint8_t rev = 0;
    esp_err_t e;
    reg_read(s_ioe, 0x02, &rev, 1);
    reg_write(s_ioe, 0x23, 0x00);                                                 // I2C: 100 kHz, no sleep
    reg_write16(s_ioe, 0x13, reg_read16(s_ioe, 0x13, &e) & (uint16_t)~IOE_OUTS);  // push-pull
    s_ioe_out = IOE_AU_EN | IOE_L3B_EN;  // the codec and the screen on; the resets on; UART on the socket; no motor
    reg_write16(s_ioe, 0x05, s_ioe_out);
    reg_write16(s_ioe, 0x03, reg_read16(s_ioe, 0x03, &e) | IOE_OUTS);  // the outputs
    reg_write16(s_ioe, 0x25, 5000);                                    // the PWM: 5 kHz
    reg_write16(s_ioe, 0x1B, 0);                                       // PWM 1 (the motor): 0, off
    vTaskDelay(pdMS_TO_TICKS(10));
    ioe_set(IOE_TP_RST | IOE_LCD_RST, true);
    for (int i = 0; i < 10; i++) {  // (the M5Stack demo: L3B_EN must read high; it writes it again until it does)
        const uint16_t in = reg_read16(s_ioe, 0x07, &e);
        if (e == ESP_OK && (in & IOE_L3B_EN)) {
            break;
        }
        ioe_set(IOE_L3B_EN, true);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ESP_LOGI(TAG, "M5IOE1: at 0x%02X, version %d", s_ioe_addr, rev);
}

// The vibration motor: pct 0 = off, 1..100 = the strength (the duty 40..100 %: the M5Stack demo starts at 25 %, but
// short pulses were not felt). haptic.c calls it from its task.
void board_haptic(int pct)
{
    if (!s_ioe) {
        return;
    }
    if (pct == -1 || pct == -2) {  // (the console "hap g 1|0": the pin of the motor as a plain output, no PWM)
        xSemaphoreTake(s_ioe_lock, portMAX_DELAY);
        reg_write16(s_ioe, 0x1B, 0);
        xSemaphoreGive(s_ioe_lock);
        ioe_set(IOE_MOTOR, pct == -1);
        esp_err_t e1, e2, e3, e4;
        const uint16_t mode = reg_read16(s_ioe, 0x03, &e1), out = reg_read16(s_ioe, 0x05, &e2),
                       pwm = reg_read16(s_ioe, 0x1B, &e3), fq = reg_read16(s_ioe, 0x25, &e4);
        ESP_LOGW(TAG, "motor pin %s: mode 0x%04X out 0x%04X pwm1 0x%04X freq %u (%d %d %d %d)",
                 pct == -1 ? "HIGH" : "LOW", mode, out, pwm, fq, e1, e2, e3, e4);
        return;
    }
    pct = pct < 0 ? 0 : pct > 100 ? 100 : pct;
    const uint16_t duty = pct ? (uint16_t)(0x0FFF * (40 + pct * 60 / 100) / 100) : 0;  // (40..100 %)
    xSemaphoreTake(s_ioe_lock, portMAX_DELAY);
    const esp_err_t ew = reg_write16(s_ioe, 0x1B, (uint16_t)(duty | (pct ? 0x8000 : 0)));  // (bit 15 = on)
    static uint32_t s_n;
    if (ew != ESP_OK || s_n++ < 4) {  // (the first writes and each fault: the read-back)
        esp_err_t e;
        const uint16_t back = reg_read16(s_ioe, 0x1B, &e), mode = reg_read16(s_ioe, 0x03, &e);
        ESP_LOGI(TAG, "motor %d %%: write %s, pwm1 0x%04X, mode 0x%04X", pct, esp_err_to_name(ew), back, mode);
    }
    xSemaphoreGive(s_ioe_lock);
}

static int pm1_mv(uint8_t reg)
{
    esp_err_t e;
    const uint16_t v = reg_read16(s_pm1, reg, &e);
    return e == ESP_OK ? (v & 0x0FFF) : -1;
}

// The power log (the console "pmu [N]"): the reset reason, the wake flags and the power source of the start, then
// the voltages, the charger and the power key (once each second for N s).
void board_pmu_log(int secs)
{
    static const char *const WAKE[] = {"timer", "vin", "power key", "reset key", "command", "gpio", "5vinout"};
    char w[96] = "";
    for (int i = 0; i < 7; i++) {
        if (s_pm_wake & (1 << i)) {
            strlcat(w, WAKE[i], sizeof w), strlcat(w, " ", sizeof w);
        }
    }
    const int src = s_pm_src & 0x07;
    ESP_LOGW(TAG, "pmu: the start: ESP32 reset %d; M5PM1 wake 0x%02X (%s), power source %d (%s)", s_pmu_rst, s_pm_wake,
             w, s_pm_src,
             src == 1   ? "USB"
             : src == 2 ? "the battery"
             : src == 0 ? "none"
                        : "?");
    for (int t = 0; t < secs; t++) {
        uint8_t in = 0, key = 0, ps = 0;
        reg_read(s_pm1, 0x12, &in, 1);
        reg_read(s_pm1, 0x48, &key, 1);
        reg_read(s_pm1, 0x04, &ps, 1);
        ESP_LOGW(TAG, "pmu: bat %d mV, vin %d mV, 5vinout %d mV; source %d; CHG_STAT %s; key 0x%02X", pm1_mv(0x22),
                 pm1_mv(0x24), pm1_mv(0x26), ps, (in & 0x04) ? "high" : "low (charge)", key);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void board_pmu_a3(bool on)
{
    (void)on;  // (the heat guard of the AMOLED-1.8 only)
}
#else
// ---------------------------------------------------------------- AXP2101
static uint8_t s_pmu_on, s_pmu_off;  // the sources of the last turn-on and turn-off (AXP2101 0x20, 0x21) at the start
static int s_pmu_rst;                // the reset reason of the ESP32 at the start

static void axp_init(void)
{
    axp2101_init_basic(s_axp, &s_pmu_on, &s_pmu_off);
    s_pmu_rst = (int)esp_reset_reason();
    board_pmu_log(0);
}

// The power log (the console "pmu [N]", as on the AMOLED-1.8): the reset reason, the sources of the last turn-on and
// turn-off of the AXP2101, then the voltages, the charger and the die temperature (once each second for N s).
void board_pmu_log(int secs)
{
    static const char *const ON[] = {"key", "battery", "vbus", "charge", "irq", "en"};
    static const char *const OFF[] = {"key-long",  "software", "pwron-high", "vsys-low",
                                      "vbus-high", "dcdc-low", "dcdc-high",  "hot"};
    char on[64] = "", off[96] = "";
    for (int i = 0; i < 6; i++) {
        if (s_pmu_on & (1 << i)) {
            strlcat(on, ON[i], sizeof on), strlcat(on, " ", sizeof on);
        }
    }
    for (int i = 0; i < 8; i++) {
        if (s_pmu_off & (1 << i)) {
            strlcat(off, OFF[i], sizeof off), strlcat(off, " ", sizeof off);
        }
    }
    ESP_LOGW(TAG, "pmu: the start: ESP32 reset %d; AXP2101 on 0x%02X (%s) off 0x%02X (%s); charge target %d mV",
             s_pmu_rst, s_pmu_on, on, s_pmu_off, off, axp2101_charge_cv_mv(s_axp));
    for (int t = 0; t < secs; t++) {
        uint8_t st1 = 0, st2 = 0, gauge = 0;
        reg_read(s_axp, 0xA4, &gauge, 1);
        reg_read(s_axp, 0x00, &st1, 1);
        reg_read(s_axp, 0x01, &st2, 1);
        static const char *const CHG[] = {"tri", "pre", "cc", "cv", "done", "not", "?", "?"};
        const int tr = axp2101_adc14(s_axp, 0x3C);
        ESP_LOGW(TAG,
                 "pmu: vbus %d mV, vsys %d mV, bat %d mV, gauge %d %%; vbus good %d, bat present %d; charge %s; die %d "
                 "C",
                 axp2101_adc14(s_axp, 0x38), axp2101_adc14(s_axp, 0x3A), axp2101_adc14(s_axp, 0x34), gauge,
                 (st1 >> 5) & 1, (st1 >> 3) & 1, CHG[st2 & 7], tr >= 0 ? 22 + (7274 - tr) / 20 : -99);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void board_pmu_a3(bool on)
{
    (void)on;  // (the heat guard of the AMOLED-1.8 only)
}
#endif  // SW

// ---------------------------------------------------------------- the screen: commands

static bool IRAM_ATTR on_color_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_dma_free, &woken);
    return woken == pdTRUE;
}

static void lcd_cmd(uint8_t cmd, const uint8_t *data, size_t len)
{
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(s_io, (int)((QSPI_OP_CMD << 24) | ((uint32_t)cmd << 8)), data, len));
}

// a window of panel columns x0..x1 (glass columns: the gap is added here) and rows y0..y1
static void lcd_window(int x0, int x1, int y0, int y1)
{
    x0 += GAP_X;
    x1 += GAP_X;
    lcd_cmd(0x2A, (uint8_t[]){(uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1}, 4);
    lcd_cmd(0x2B, (uint8_t[]){(uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1}, 4);
}

// ---------------------------------------------------------------- the pictures

// A colour in the "spread" form 00000GGGGGG00000RRRRR000000BBBBB has room for a weighted sum (weights 0..32).
#define SPREAD_MASK 0x07E0F81Fu
static inline uint32_t spread(uint16_t c)
{
    return ((uint32_t)c | ((uint32_t)c << 16)) & SPREAD_MASK;
}
static inline uint32_t mix(uint32_t a, uint32_t b, uint32_t w)  // w 0..32: the part of b
{
    return ((a * (32 - w) + b * w) >> 5) & SPREAD_MASK;
}
static inline uint32_t dim(uint32_t a, uint32_t w)  // w 0..32
{
    return ((a * w) >> 5) & SPREAD_MASK;
}
static inline uint16_t unspread_bus(uint32_t v)  // to RGB565, the bytes swapped for the bus
{
    return __builtin_bswap16((uint16_t)((v | (v >> 16)) & 0xFFFF));
}
// two spread colours to two pixels in one 32-bit word, the bytes of each pixel swapped for the bus
static inline uint32_t pair_bus(uint32_t v0, uint32_t v1)
{
    const uint32_t p = ((v0 | (v0 >> 16)) & 0xFFFF) | ((v1 | (v1 >> 16)) << 16);
    return ((p & 0x00FF00FFu) << 8) | ((p >> 8) & 0x00FF00FFu);
}
// a row of n (even) output pixels: the vertical mix of the scaled rows a and b with the weight wy
static void mix_row(uint16_t *o, const uint32_t *a, const uint32_t *b, uint32_t wy, int n)
{
    uint32_t *o2 = (uint32_t *)o;
    if (wy == 0) {
        for (int x = 0; x < n; x += 2) {
            o2[x >> 1] = pair_bus(a[x], a[x + 1]);
        }
    } else {
        for (int x = 0; x < n; x += 2) {
            o2[x >> 1] = pair_bus(mix(a[x], b[x], wy), mix(a[x + 1], b[x + 1], wy));
        }
    }
}

// the window of each chunk of rows: the columns of its widest row of the circle (an even start, an even width)
static int16_t s_cx0[CHUNKS] EXT_RAM_BSS_ATTR, s_cx1[CHUNKS] EXT_RAM_BSS_ATTR;
#if CONFIG_TFN_FREE_ROTATE
static int16_t s_rx0[PANEL] EXT_RAM_BSS_ATTR, s_rx1[PANEL] EXT_RAM_BSS_ATTR;  // the same for each row (the free turn)
#endif

static void chord_init(void)
{
    for (int c = 0; c < CHUNKS; c++) {
        int lo = PANEL, hi = 0;
        for (int y = c * CHUNK_ROWS; y < (c + 1) * CHUNK_ROWS && y < PANEL; y++) {
            const float dy = (float)y + 0.5f - PANEL / 2.0f, r = PANEL / 2.0f;
            const float hw = dy * dy < r * r ? sqrtf(r * r - dy * dy) : 0;
            int x0 = (int)floorf(PANEL / 2.0f - hw) - 1, x1 = (int)ceilf(PANEL / 2.0f + hw);
            if (x0 < lo) {
                lo = x0;
            }
            if (x1 > hi) {
                hi = x1;
            }
#if CONFIG_TFN_FREE_ROTATE
            s_rx0[y] = (int16_t)(x0 < 0 ? 0 : x0);
            s_rx1[y] = (int16_t)(x1 > PANEL - 1 ? PANEL - 1 : x1);
#endif
        }
        lo = lo < 0 ? 0 : lo & ~1;
        hi = hi > PANEL - 1 ? PANEL - 1 : hi | 1;
        s_cx0[c] = (int16_t)lo;
        s_cx1[c] = (int16_t)hi;
    }
}

// The bilinear tables: for each output column (row), the first source column (row) and the weight of the next one.
static void zoom_table(int16_t *idx, uint8_t *w, int out, int src)
{
    for (int i = 0; i < out; i++) {
        int p = ((2 * i + 1) * src * 32) / (2 * out) - 16;  // the centre of the output pixel, 1/32 px
        if (p < 0) {
            p = 0;
        }
        int k = p >> 5, f = p & 31;
        if (k >= src - 1) {
            k = src - 2, f = 32;
        }
        idx[i] = (int16_t)k;
        w[i] = (uint8_t)f;
    }
}
// (the tables of the flush are in PSRAM: the internal RAM is short; the cache holds the parts in use)
static int16_t s_nx[PANEL] EXT_RAM_BSS_ATTR, s_ny[PANEL] EXT_RAM_BSS_ATTR;  // the round frame: 412 -> 466
static uint8_t s_nwx[PANEL] EXT_RAM_BSS_ATTR, s_nwy[PANEL] EXT_RAM_BSS_ATTR;
static int16_t s_fx[PIC_W] EXT_RAM_BSS_ATTR, s_fy[PIC_H] EXT_RAM_BSS_ATTR;  // the CoreS3 frame: 240 -> 280, 320 -> 372
static uint8_t s_fwx[PIC_W] EXT_RAM_BSS_ATTR, s_fwy[PIC_H] EXT_RAM_BSS_ATTR;

// The place in the logical frame of each physical point, for an orientation (the inverse of the logical turn):
// idx = s_row_of[py] + s_col_of[px]. One pair for the CoreS3 frame (w x h = 240 x 320), one for the round frame.
static int s_col_of[PANEL] EXT_RAM_BSS_ATTR, s_row_of[PANEL] EXT_RAM_BSS_ATTR;  // (PANEL: the hi round frame)
static int s_tab_orient = -1;
static uint32_t s_sum[CHUNKS] EXT_RAM_BSS_ATTR;  // the check sum of the band of each chunk in the last frame
static bool s_sum_ok;                            // false: no chunk is skipped (a new mode, a new orientation)
static int s_base, s_sx, s_sy;                   // the same as a line: idx = s_base + px * s_sx + py * s_sy
static bool s_border_all = true;                 // the next frame of the 320 x 240 frame sends all of the border
static void tables_orient(int orient, int w, int h)
{
    switch (orient) {
    case ORIENT_PORTRAIT:
        s_base = 0;
        s_sx = 1;
        s_sy = w;
        break;
    case ORIENT_PORTRAIT_FLIP:
        s_base = (h - 1) * w + (w - 1);
        s_sx = -1;
        s_sy = -w;
        break;
    case ORIENT_LAND_A:
        s_base = (w - 1) * h;
        s_sx = -h;
        s_sy = 1;
        break;
    default:
        s_base = h - 1;
        s_sx = h;
        s_sy = -1;
        break;
    }
    for (int px = 0; px < w; px++) {
        switch (orient) {
        case ORIENT_PORTRAIT:
            s_col_of[px] = px;
            break;
        case ORIENT_PORTRAIT_FLIP:
            s_col_of[px] = w - 1 - px;
            break;
        case ORIENT_LAND_A:
            s_col_of[px] = (w - 1 - px) * h;
            break;
        default:
            s_col_of[px] = px * h;
            break;
        }
    }
    for (int py = 0; py < h; py++) {
        switch (orient) {
        case ORIENT_PORTRAIT:
            s_row_of[py] = py * w;
            break;
        case ORIENT_PORTRAIT_FLIP:
            s_row_of[py] = (h - 1 - py) * w;
            break;
        case ORIENT_LAND_A:
            s_row_of[py] = py;
            break;
        default:
            s_row_of[py] = h - 1 - py;
            break;
        }
    }
}

// the tables of an orientation key (orient_t with ORIENT_NATIVE / ORIENT_RHI); true when they are new (no chunk of the
// next frame is skipped)
static bool tables_want(int key, int w, int h)
{
    if (s_tab_orient == key) {
        return false;
    }
    tables_orient(key & 0xFF, w, h);
    s_tab_orient = key;
    s_sum_ok = false;
    return true;
}

// THE BAND (one PSRAM read for each pixel with a stride of a frame row takes about 45 ms a frame in a
// landscape orientation): before each chunk, the physical source rows a..b of the chunk go into s_band in the order of
// the memory (a physical row of a landscape frame is a logical column: the outer loop goes along the logical rows, so
// each read is a short run of neighbour pixels).
#define BAND_ROWS 10
static uint32_t *s_band;  // BAND_ROWS x NAT, the spread form
static int s_band_a = -1, s_band_n;
// THE CHECK SUM of a band (a chunk is not sent when its sum is the same as in the last frame): FNV-1a over the pixels.
// (Not a sum of rotations: a rotate by 5 repeats every 32 pixels, so 64 equal pixels in a row gave the same sum in any
// colour, and the green of the CLOCK slider stayed on the panel when the knob went back.)
static inline uint32_t sum_px(uint32_t sum, uint16_t v)
{
    return (sum ^ v) * 16777619u;
}

// the band of rows a..b; returns its check sum (the pixels and the place of the band)
static uint32_t band_load(const uint16_t *fb, int a, int b, int w)
{
    uint32_t sum = 0x811C9DC5u ^ (uint32_t)(a * 977 + b);
    const int64_t t0 = esp_timer_get_time();
    int n = b - a + 1;
    assert(n > 0 && n <= BAND_ROWS);
    const int o = s_tab_orient & 0xFF, sx = s_sx, sy = s_sy;
    if (o == ORIENT_LAND_A || o == ORIENT_LAND_B) {
        // (a physical row is a logical column: along each logical row, the n neighbour pixels of the band)
        const uint16_t *p0 = fb + s_base + a * sy;
        for (int px = 0; px < w; px++, p0 += sx) {
            const uint16_t *p = p0;
            uint32_t *d = s_band + px;
            for (int k = 0; k < n; k++, p += sy, d += w) {
                const uint16_t v = *p;
                sum = sum_px(sum, v);
                *d = spread(__builtin_bswap16(v));
            }
        }
    } else {
        for (int k = 0; k < n; k++) {
            const uint16_t *p = fb + s_base + (a + k) * sy;
            uint32_t *d = s_band + k * w;
            for (int px = 0; px < w; px++, p += sx) {
                const uint16_t v = *p;
                sum = sum_px(sum, v);
                d[px] = spread(__builtin_bswap16(v));
            }
        }
    }
    s_band_a = a;
    s_band_n = n;
    s_t_band += esp_timer_get_time() - t0;
    return sum;
}

// the physical source row r (from the band), scaled across to `out` columns, in the spread form. Two rows stay cached
// (the next output row needs the row below).
static uint32_t *s_hrow[2];  // PANEL each
static int s_hrow_src[2];
static const uint32_t *hrow(int r, int w, int out, const int16_t *zx, const uint8_t *zw)
{
    int slot = s_hrow_src[0] == r ? 0 : s_hrow_src[1] == r ? 1 : -1;
    if (slot >= 0) {
        return s_hrow[slot];
    }
    slot = s_hrow_src[0] == r - 1 ? 1 : 0;
    const int64_t t0 = esp_timer_get_time();
    assert(r >= s_band_a && r < s_band_a + s_band_n);
    const uint32_t *src = s_band + (r - s_band_a) * w;
    uint32_t *o = s_hrow[slot];
    for (int i = 0; i < out; i++) {
        const int k = zx[i];
        o[i] = mix(src[k], src[k + 1], zw[i]);
    }
    s_hrow_src[slot] = r;
    s_t_hrow += esp_timer_get_time() - t0;
    return o;
}

// ---- THE AMBIENT BORDER. A grid of AG_W x AG_H cells of the physical CoreS3 frame (each 20 x 20 px; the mean of 16
// samples), blurred twice (3 x 3) and mixed with the grid of the frames before (a quarter of the new one: no flicker).
// The colour of a border point = the grid at the nearest point of the picture (its clamped frame position), so the
// edge colours spread straight out; four strips (top, bottom, left, right) hold them for each frame. The border is
// darker away from the picture.
#define AG_W    12
#define AG_H    16
#define AG_CELL 20
static float s_ag[AG_H][AG_W][3] EXT_RAM_BSS_ATTR;
static bool s_ag_ok;
static uint32_t s_top[PANEL] EXT_RAM_BSS_ATTR, s_bot[PANEL] EXT_RAM_BSS_ATTR;  // spread form, full strength
static uint32_t s_left[PIC_H] EXT_RAM_BSS_ATTR, s_right[PIC_H] EXT_RAM_BSS_ATTR;
static uint8_t s_fade_y[PANEL] EXT_RAM_BSS_ATTR,
        s_fade_x[PANEL] EXT_RAM_BSS_ATTR;  // 0..32: the strength at the distance

static void ambient_grid(const uint16_t *fb)
{
    static float g[AG_H][AG_W][3] EXT_RAM_BSS_ATTR, t[AG_H][AG_W][3] EXT_RAM_BSS_ATTR;  // (static: a small stack)
    for (int cy = 0; cy < AG_H; cy++) {
        for (int cx = 0; cx < AG_W; cx++) {
            int r = 0, gg = 0, b = 0;
            for (int sy = 0; sy < 4; sy++) {
                const int py = cy * AG_CELL + 2 + sy * 5;
                for (int sx = 0; sx < 4; sx++) {
                    const int px = cx * AG_CELL + 2 + sx * 5;
                    const uint16_t c = __builtin_bswap16(fb[s_row_of[py] + s_col_of[px]]);
                    r += c >> 11;
                    gg += (c >> 5) & 63;
                    b += c & 31;
                }
            }
            g[cy][cx][0] = r * (255.0f / 31 / 16);
            g[cy][cx][1] = gg * (255.0f / 63 / 16);
            g[cy][cx][2] = b * (255.0f / 31 / 16);
        }
    }
    for (int pass = 0; pass < 2; pass++) {
        for (int cy = 0; cy < AG_H; cy++) {
            for (int cx = 0; cx < AG_W; cx++) {
                for (int k = 0; k < 3; k++) {
                    float s = 0;
                    int n = 0;
                    for (int dy = -1; dy <= 1; dy++) {
                        for (int dx = -1; dx <= 1; dx++) {
                            const int y = cy + dy, x = cx + dx;
                            if (y < 0 || y >= AG_H || x < 0 || x >= AG_W) {
                                continue;
                            }
                            s += g[y][x][k];
                            n++;
                        }
                    }
                    t[cy][cx][k] = s / n;
                }
            }
        }
        memcpy(g, t, sizeof g);
    }
    const float keep = s_ag_ok ? 0.75f : 0.0f;
    for (int cy = 0; cy < AG_H; cy++) {
        for (int cx = 0; cx < AG_W; cx++) {
            for (int k = 0; k < 3; k++) {
                s_ag[cy][cx][k] = s_ag[cy][cx][k] * keep + g[cy][cx][k] * (1 - keep);
            }
        }
    }
    s_ag_ok = true;
}

// the grid colour at the physical frame point (fx, fy) (bilinear between the cell centres), in the spread form
static uint32_t ambient_at(float fx, float fy)
{
    float gx = fx / AG_CELL - 0.5f, gy = fy / AG_CELL - 0.5f;
    gx = gx < 0 ? 0 : gx > AG_W - 1 ? AG_W - 1 : gx;
    gy = gy < 0 ? 0 : gy > AG_H - 1 ? AG_H - 1 : gy;
    int x0 = (int)gx, y0 = (int)gy;
    if (x0 > AG_W - 2) {
        x0 = AG_W - 2;
    }
    if (y0 > AG_H - 2) {
        y0 = AG_H - 2;
    }
    const float ax = gx - x0, ay = gy - y0;
    float c[3];
    for (int k = 0; k < 3; k++) {
        const float a = s_ag[y0][x0][k] + (s_ag[y0][x0 + 1][k] - s_ag[y0][x0][k]) * ax;
        const float b = s_ag[y0 + 1][x0][k] + (s_ag[y0 + 1][x0 + 1][k] - s_ag[y0 + 1][x0][k]) * ax;
        c[k] = a + (b - a) * ay;
    }
    const uint16_t v = (uint16_t)((((int)c[0] >> 3) << 11) | (((int)c[1] >> 2) << 5) | ((int)c[2] >> 3));
    return spread(v);
}

// the frame position of a panel column (row) of the picture, clamped to the frame
static float frame_x(int x)
{
    float f = (x - PIC_X0 + 0.5f) * LCD_W / PIC_W;
    return f < 0 ? 0 : f > LCD_W - 1 ? LCD_W - 1 : f;
}
static float frame_y(int y)
{
    float f = (y - PIC_Y0 + 0.5f) * LCD_H / PIC_H;
    return f < 0 ? 0 : f > LCD_H - 1 ? LCD_H - 1 : f;
}

static void ambient_strips(void)
{
    for (int x = 0; x < PANEL; x++) {
        s_top[x] = ambient_at(frame_x(x), 0);
        s_bot[x] = ambient_at(frame_x(x), LCD_H - 1);
    }
    for (int y = 0; y < PIC_H; y++) {
        s_left[y] = ambient_at(0, frame_y(PIC_Y0 + y));
        s_right[y] = ambient_at(LCD_W - 1, frame_y(PIC_Y0 + y));
    }
}

// the strength of the border at the distance from the picture: 0.62 next to it, 0.22 at the edge of the circle
static void fade_init(void)
{
    for (int i = 0; i < PANEL; i++) {
        const int dy = i < PIC_Y0 ? PIC_Y0 - i : i >= PIC_Y0 + PIC_H ? i - (PIC_Y0 + PIC_H - 1) : 0;
        const int dx = i < PIC_X0 ? PIC_X0 - i : i >= PIC_X0 + PIC_W ? i - (PIC_X0 + PIC_W - 1) : 0;
        const float fy = 0.62f - 0.40f * (dy / (float)PIC_Y0), fx = 0.62f - 0.40f * (dx / (float)PIC_X0);
        s_fade_y[i] = (uint8_t)(32 * (fy < 0.22f ? 0.22f : fy));
        s_fade_x[i] = (uint8_t)(32 * (fx < 0.22f ? 0.22f : fx));
    }
}

// the next free DMA buffer (the two take turns; the wait for it = the SPI time, in the flush log)
static unsigned s_dma_i;
static uint16_t *dma_next(void)
{
    const int64_t tw = esp_timer_get_time();
    xSemaphoreTake(s_dma_free, portMAX_DELAY);
    s_wait_us += esp_timer_get_time() - tw;
    return s_dma_buf[s_dma_i++ & 1];
}
// the buffer of the last dma_next() is not sent: it is free again (the next dma_next() gives it)
static void dma_unget(void)
{
    s_dma_i--;
    xSemaphoreGive(s_dma_free);
}

#if CONFIG_TFN_FREE_ROTATE
// THE PANEL COPY (the console "pshot"): PANEL x PANEL in PSRAM, made at the first "pshot". Each rectangle that goes to
// the panel goes into it too, in the bus order (the bytes of each pixel swapped = big-endian RGB565, as the frame
// buffer and "shot"). A skipped chunk keeps its old pixels, as in the RAM of the panel.
static uint16_t *volatile s_mirror;
static volatile bool s_mirror_full;  // the next frame sends all chunks (the copy is new, or it was still)
static volatile bool s_mirror_want;  // "pshot" asks for a still copy
static volatile bool s_mirror_hold;  // the copy is still (the flush task sets it between two frames)
static volatile uint32_t s_frames_done;
static volatile float s_shown_phi;  // phi of the last frame (the touch maps by it)

static void mirror_put(int x0, int x1, int y0, int y1, const uint16_t *src)
{
    uint16_t *m = s_mirror;
    if (!m || s_mirror_hold) {
        return;
    }
    const int w = x1 - x0 + 1;
    for (int y = y0; y <= y1; y++) {
        memcpy(m + y * PANEL + x0, src + (y - y0) * w, (size_t)w * 2);
    }
}
#else
static inline void mirror_put(int x0, int x1, int y0, int y1, const uint16_t *src)
{
    (void)x0;
    (void)x1;
    (void)y0;
    (void)y1;
    (void)src;
}
#endif

static void send_rect(int x0, int x1, int y0, int y1, uint16_t *dst)
{
    const int64_t tw = esp_timer_get_time();
    lcd_window(x0, x1, y0, y1);  // (it waits for the colour transfer before it)
    s_wait_us += esp_timer_get_time() - tw;
    const int bytes = (x1 - x0 + 1) * (y1 - y0 + 1) * 2;
    esp_lcd_panel_io_tx_color(s_io, (int)((QSPI_OP_COLOR << 24) | (0x2Cu << 8)), dst, bytes);
    mirror_put(x0, x1, y0, y1, dst);
}
static void send_chunk(int c, uint16_t *dst)
{
    const int y0 = c * CHUNK_ROWS, y1 = y0 + CHUNK_ROWS - 1 < PANEL - 1 ? y0 + CHUNK_ROWS - 1 : PANEL - 1;
    send_rect(s_cx0[c], s_cx1[c], y0, y1, dst);
}

// the round frame (412 x 412, turned) scaled to the circle
static void lcd_send_native(const uint16_t *fb, int orient)
{
    tables_want(orient | ORIENT_NATIVE, NAT, NAT);
    s_hrow_src[0] = s_hrow_src[1] = -1;
    for (int c = 0; c < CHUNKS; c++) {
        const int x0 = s_cx0[c], x1 = s_cx1[c], w = x1 - x0 + 1, y0 = c * CHUNK_ROWS;
        const int ylast = y0 + CHUNK_ROWS - 1 < PANEL - 1 ? y0 + CHUNK_ROWS - 1 : PANEL - 1;
        const uint32_t sum = band_load(fb, s_ny[y0], s_ny[ylast] + 1, NAT);
        if (s_sum_ok && sum == s_sum[c]) {
            continue;  // (the same pixels as in the last frame: nothing to send)
        }
        s_sum[c] = sum;
        uint16_t *dst = dma_next();
        for (int r = 0; r < CHUNK_ROWS && y0 + r < PANEL; r++) {
            const int y = y0 + r, sy = s_ny[y];
            const uint32_t *a = hrow(sy, NAT, PANEL, s_nx, s_nwx), *b = hrow(sy + 1, NAT, PANEL, s_nx, s_nwx);
            const uint32_t wy = s_nwy[y];
            mix_row(dst + r * w, a + x0, b + x0, wy, w);
        }
        send_chunk(c, dst);
    }
    s_sum_ok = true;
}

// THE ROUND FRAME AT THE PANEL RESOLUTION (app_t.round = APP_ROUND_HI): 466 x 466, copied 1:1 (no scale).
// For each chunk: ONE pass copies its source pixels into the DMA buffer (the turn by the pointer steps of the
// orientation) and makes their check sum; a chunk with the same pixels as in the last frame is not sent. (A sum pass
// and a copy pass read the frame in PSRAM two times: a flush 35 ms.)
// In a turned orientation (LAND_A / LAND_B) a panel row is a logical column, so a chunk of panel rows reads one pixel
// of each logical row (a stride of a frame row). There each chunk is a STRIP of CHUNK_ROWS panel COLUMNS (= logical
// rows: each read goes along the memory). The panel has no row / column exchange (its MADCTL has only MY, MX and RGB).
// The circle is the same along both axes: strip c needs the rows s_cx0[c]..s_cx1[c].
static void lcd_send_native_hi(const uint16_t *fb, int orient)
{
    tables_want(orient | ORIENT_NATIVE | ORIENT_RHI, PANEL, PANEL);
    const int sx = s_sx, sy = s_sy;
    // (OFF. A panel of the 1.75C went dark and came back only after a battery cut. The cause is not proven, but
    // these narrow column windows were the only new kind of panel transfer, and nobody saw them on the glass.
    // Turn them on again only after a check on the glass.)
    const bool strips = false && (orient == ORIENT_LAND_A || orient == ORIENT_LAND_B);
    for (int c = 0; strips && c < CHUNKS; c++) {
        const int x0 = c * CHUNK_ROWS, x1 = x0 + CHUNK_ROWS - 1 < PANEL - 1 ? x0 + CHUNK_ROWS - 1 : PANEL - 1;
        const int w = x1 - x0 + 1, y0 = s_cx0[c], y1 = s_cx1[c];
        uint16_t *dst = dma_next();
        const int64_t t0 = esp_timer_get_time();
        uint32_t sum = 0x811C9DC5u ^ (uint32_t)c;
        for (int k = 0; k < w; k++) {
            const uint16_t *p = fb + s_base + (x0 + k) * sx + y0 * sy;
            uint16_t *o = dst + k;
            for (int y = y0; y <= y1; y++, p += sy, o += w) {
                const uint16_t v = *p;
                sum = sum_px(sum, v);
                *o = v;
            }
        }
        s_t_band += esp_timer_get_time() - t0;
        if (s_sum_ok && sum == s_sum[c]) {  // (the same pixels as in the last frame: nothing to send)
            dma_unget();
            continue;
        }
        s_sum[c] = sum;
        send_rect(x0, x1, y0, y1, dst);
    }
    for (int c = 0; !strips && c < CHUNKS; c++) {
        const int x0 = s_cx0[c], x1 = s_cx1[c], w = x1 - x0 + 1, y0 = c * CHUNK_ROWS;
        const int y1 = y0 + CHUNK_ROWS - 1 < PANEL - 1 ? y0 + CHUNK_ROWS - 1 : PANEL - 1;
        uint16_t *dst = dma_next();
        const int64_t t0 = esp_timer_get_time();
        uint32_t sum = 0x811C9DC5u ^ (uint32_t)c;
        for (int y = y0; y <= y1; y++) {
            const uint16_t *p = fb + s_base + y * sy + x0 * sx;
            uint16_t *o = dst + (y - y0) * w;
            for (int x = 0; x < w; x++, p += sx) {
                const uint16_t v = *p;
                sum = sum_px(sum, v);
                o[x] = v;
            }
        }
        s_t_band += esp_timer_get_time() - t0;
        if (s_sum_ok && sum == s_sum[c]) {  // (the same pixels as in the last frame: nothing to send)
            dma_unget();
            continue;
        }
        s_sum[c] = sum;
        send_rect(x0, x1, y0, y1, dst);
    }
    s_sum_ok = true;
}

// the CoreS3 frame (turned) at 280 x 372 in the middle, the ambient border round it
static void lcd_send_frame(const uint16_t *fb, int orient)
{
    if (tables_want(orient, LCD_W, LCD_H)) {
        s_ag_ok = false;  // (a new orientation: the border starts again from this frame)
        s_border_all = true;
    }
    ambient_grid(fb);
    ambient_strips();
    s_hrow_src[0] = s_hrow_src[1] = -1;
    // THE BORDER IN TURN: in each frame only a quarter of the chunks (c % 4 == the turn) sends its full row of the circle
    // (the border, the line, the picture); the other chunks send only the picture columns, or nothing outside the
    // picture rows. A new mode or orientation sends all (s_border_all). The border changes slowly (the grid mixes a
    // quarter of the new colours in each frame), so the turn is not seen.
    static unsigned s_turn;
    s_turn++;
    for (int c = 0; c < CHUNKS; c++) {
        int y0 = c * CHUNK_ROWS, y1 = y0 + CHUNK_ROWS - 1 < PANEL - 1 ? y0 + CHUNK_ROWS - 1 : PANEL - 1;
        const bool full = s_border_all || (c & 3) == (int)(s_turn & 3);
        if (!full) {
            // (only the picture rows of the chunk, only the picture columns)
            if (y0 < PIC_Y0) {
                y0 = PIC_Y0;
            }
            if (y1 > PIC_Y0 + PIC_H - 1) {
                y1 = PIC_Y0 + PIC_H - 1;
            }
            if (y0 > y1) {
                continue;
            }
        }
        const int x0 = full ? s_cx0[c] : PIC_X0, x1 = full ? s_cx1[c] : PIC_X0 + PIC_W - 1, w = x1 - x0 + 1;
        {
            const int ya = y0 > PIC_Y0 ? y0 : PIC_Y0, yb = y1 < PIC_Y0 + PIC_H - 1 ? y1 : PIC_Y0 + PIC_H - 1;
            if (ya <= yb) {
                const uint32_t sum = band_load(fb, s_fy[ya - PIC_Y0], s_fy[yb - PIC_Y0] + 1, LCD_W);
                const bool same = s_sum_ok && sum == s_sum[c];
                s_sum[c] = sum;
                if (same && !full) {
                    continue;  // (the same pixels as in the last frame: nothing to send)
                }
            }
        }
        uint16_t *dst = dma_next();
        for (int r = 0; y0 + r <= y1; r++) {
            const int y = y0 + r;
            uint16_t *o = dst + r * w;
            const bool line_row =
                    (y >= PIC_Y0 - LINE_W && y < PIC_Y0) || (y >= PIC_Y0 + PIC_H && y < PIC_Y0 + PIC_H + LINE_W);
            if (y < PIC_Y0 || y >= PIC_Y0 + PIC_H) {
                const uint32_t *strip = y < PIC_Y0 ? s_top : s_bot;
                const uint32_t fy = s_fade_y[y];
                for (int x = 0; x < w; x++) {
                    const int px = x0 + x;
                    if (line_row && px >= PIC_X0 - LINE_W && px < PIC_X0 + PIC_W + LINE_W) {
                        o[x] = 0;
                    } else {
                        o[x] = unspread_bus(dim(strip[px], fy < s_fade_x[px] ? fy : s_fade_x[px]));
                    }
                }
                continue;
            }
            const int k = y - PIC_Y0, sy = s_fy[k];
            const uint32_t *a = hrow(sy, LCD_W, PIC_W, s_fx, s_fwx), *b = hrow(sy + 1, LCD_W, PIC_W, s_fx, s_fwx);
            const uint32_t wy = s_fwy[k];
            if (!full) {
                mix_row(o, a, b, wy, PIC_W);
                continue;
            }
            mix_row(o + (PIC_X0 - x0), a, b, wy, PIC_W);
            for (int x = 0; x < w; x++) {
                const int px = x0 + x;
                if (px >= PIC_X0 && px < PIC_X0 + PIC_W) {
                    x = PIC_X0 + PIC_W - x0 - 1;  // (the picture is done: mix_row above)
                } else if (px >= PIC_X0 - LINE_W && px < PIC_X0 + PIC_W + LINE_W) {
                    o[x] = 0;
                } else {
                    o[x] = unspread_bus(dim(px < PIC_X0 ? s_left[k] : s_right[k], s_fade_x[px]));
                }
            }
        }
        send_rect(x0, x1, y0, y1, dst);
    }
    s_border_all = false;
    s_sum_ok = true;
}

#if CONFIG_TFN_FREE_ROTATE
// ---------------------------------------------------------------- THE FREE TURN (rotate.h)
// A frame with a residual angle phi (not 0) goes through rot_flush(): each panel pixel of the circle gets the colour
// of the picture with no turn (the paths above) at its point turned by -phi about the panel centre (PANEL / 2,
// PANEL / 2; glass px: GAP_X is added only in lcd_window). The reference is simple and slow: one float point and one
// nearest-neighbour read of the frame for each pixel. rot_chunk_hi(), rot_chunk_native() and rot_chunk_frame() fill
// one chunk (columns x0..x1, rows y0..y1, row after row) of the DMA buffer; c, s = cos, sin of phi. A faster version
// replaces them and keeps their result (tests/hil/rotbench.py checks it). No chunk is skipped while phi is not 0.

static inline int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

// the point of the picture with no turn that shows at the panel pixel (x, y): the pixel centre turned by -phi
static inline void rot_src(int x, int y, float c, float s, float *qx, float *qy)
{
    const float dx = (float)x + 0.5f - PANEL / 2.0f, dy = (float)y + 0.5f - PANEL / 2.0f;
    *qx = PANEL / 2.0f + c * dx + s * dy;
    *qy = PANEL / 2.0f - s * dx + c * dy;
}

// THE FAST TURN. Each source coordinate is a linear function of the panel pixel: a(x, y) = k + ax * dx + ay * dy
// (dx, dy: the pixel centre from the panel centre). Along a row it is a sum (fixed point, RF bits of fraction): one
// add for each pixel. For each row, the part where the point is inside the source frame is found first (exact, on
// the same sums), so the inner loop has no clamp and no test.
#define RF 21  // the bits of fraction (the coordinates are under 1024 in size)
// A point exactly on a pixel edge (a turn of 90 or 180 degrees, the scale of 6 / 7) goes to the pixel after the edge,
// as in the float reference: the sums start a little (2^-16 pixel, more than their error) after the exact value.
#define RUN_BIAS (1LL << 16)
typedef struct {
    int64_t k, ax, ay;  // 2^32 = 1 pixel; ax, ay: for a step of a half pixel
} rot_lin_t;

static rot_lin_t rot_lin(double k, double cx, double cy)
{
    const double one = 4294967296.0;
    return (rot_lin_t){.k = llround(k * one), .ax = llround(cx * one / 2), .ay = llround(cy * one / 2)};
}
// the value at the centre of the pixel (x, y), RF bits of fraction
static inline int32_t lin_at(const rot_lin_t *l, int x, int y)
{
    const int64_t v = l->k + l->ax * (2 * x + 1 - PANEL) + l->ay * (2 * y + 1 - PANEL);
    return (int32_t)((v + RUN_BIAS) >> (32 - RF));
}
// the change for one pixel to the right
static inline int32_t lin_dx(const rot_lin_t *l)
{
    return (int32_t)((2 * l->ax + (1LL << (31 - RF))) >> (32 - RF));
}

static inline int64_t floordiv(int64_t a, int64_t b)  // b > 0
{
    const int64_t q = a / b;
    return q * b > a ? q - 1 : q;
}
// the pixels i of 0..n-1 with lo <= f + i * d < hi: [*a, *b) (it narrows the range that is in *a, *b)
static void span(int32_t f, int32_t d, int32_t lo, int32_t hi, int n, int *a, int *b)
{
    int64_t i0, i1;
    if (d == 0) {
        i0 = f >= lo && f < hi ? 0 : n;
        i1 = n;
    } else if (d > 0) {
        i0 = -floordiv(-(int64_t)(lo - f), d);  // (ceil)
        i1 = -floordiv(-(int64_t)(hi - f), d);
    } else {
        i0 = floordiv((int64_t)f - hi, -(int64_t)d) + 1;
        i1 = floordiv((int64_t)f - lo, -(int64_t)d) + 1;
    }
    if (i0 > *a) {
        *a = (int)(i0 < n ? i0 : n);
    }
    if (i1 < *b) {
        *b = (int)(i1 > 0 ? i1 : 0);
    }
    if (*b < *a) {
        *b = *a;
    }
}

// the source frame and the maps of the frame now (rot_flush)
typedef struct {
    const uint16_t *fb;  // + s_base
    int sx, sy, w, h;
    rot_lin_t u, v;            // the frame pixel (hi: the panel point; native: scaled; frame: the picture point)
    rot_lin_t qx, qy;          // the panel point with no turn (the frame: the line and the border)
    int32_t du, dv, dqx, dqy;  // the steps of u, v, qx, qy for one pixel to the right
    bool frame;                // the CoreS3 frame + border (else the round frame)
} rot_job_t;

// The sums lose up to 2^-(RF+1) pixel in each step: each run of RUN_SEG pixels starts again from the exact value.
#define RUN_SEG 64
// n pixels from the panel pixel (x, y): all of them inside the source frame
static void rot_run(const rot_job_t *j, uint16_t *o, int n, int x, int y, int32_t du, int32_t dv)
{
    const uint16_t *fb = j->fb;
    const int sx = j->sx, sy = j->sy;
    while (n > 0) {
        const int m = n < RUN_SEG ? n : RUN_SEG;
        int32_t u = lin_at(&j->u, x, y), v = lin_at(&j->v, x, y);
        for (int i = 0; i < m; i++) {
            o[i] = fb[(u >> RF) * sx + (v >> RF) * sy];
            u += du;
            v += dv;
        }
        o += m;
        x += m;
        n -= m;
    }
}
// the same with the point clamped to the frame (the pixels of the chunk outside the circle, the ends of a run)
static void rot_run_clamp(const rot_job_t *j, uint16_t *o, int n, int x, int y)
{
    for (int i = 0; i < n; i++) {
        const int32_t u = lin_at(&j->u, x + i, y), v = lin_at(&j->v, x + i, y);
        o[i] = j->fb[clampi(u >> RF, 0, j->w - 1) * j->sx + clampi(v >> RF, 0, j->h - 1) * j->sy];
    }
}
// the pixels a..b-1 of a row that starts at the panel pixel (x0, y): a clamp at the two ends (a step of the sums and
// a fresh start of them can disagree by one unit at the edge of the frame)
static void rot_run_safe(const rot_job_t *j, uint16_t *dst, int a, int b, int x0, int y, int32_t du, int32_t dv)
{
    if (b - a < 3) {
        rot_run_clamp(j, dst + a, b - a, x0 + a, y);
        return;
    }
    rot_run_clamp(j, dst + a, 1, x0 + a, y);
    rot_run(j, dst + a + 1, b - a - 2, x0 + a + 1, y, du, dv);
    rot_run_clamp(j, dst + b - 1, 1, x0 + b - 1, y);
}

// a row of the round frame (466 or 412): the panel row y, columns x0..x1
static void rot_row_img(const rot_job_t *j, uint16_t *dst, int x0, int x1, int y)
{
    const int n = x1 - x0 + 1;
    const int32_t du = j->du, dv = j->dv;
    const int32_t u = lin_at(&j->u, x0, y), v = lin_at(&j->v, x0, y);
    int a = 0, b = n;
    span(u, du, 0, j->w << RF, n, &a, &b);
    span(v, dv, 0, j->h << RF, n, &a, &b);
    rot_run_clamp(j, dst, a, x0, y);
    rot_run_safe(j, dst, a, b, x0, y, du, dv);
    rot_run_clamp(j, dst + b, n - b, x0 + b, y);
}

// the ambient border at the panel point (x, y) with no turn (clamped to the panel), as lcd_send_frame()
static inline uint16_t border_at(int x, int y)
{
    x = clampi(x, 0, PANEL - 1);
    y = clampi(y, 0, PANEL - 1);
    if (y < PIC_Y0 || y >= PIC_Y0 + PIC_H) {
        const uint32_t *strip = y < PIC_Y0 ? s_top : s_bot;
        const uint32_t fy = s_fade_y[y];
        return unspread_bus(dim(strip[x], fy < s_fade_x[x] ? fy : s_fade_x[x]));
    }
    return unspread_bus(dim(x < PIC_X0 ? s_left[y - PIC_Y0] : s_right[y - PIC_Y0], s_fade_x[x]));
}
static void rot_border(uint16_t *o, int n, int32_t qx, int32_t qy, int32_t dqx, int32_t dqy)
{
    for (int i = 0; i < n; i++) {
        o[i] = border_at(qx >> RF, qy >> RF);
        qx += dqx;
        qy += dqy;
    }
}

// a row of the CoreS3 frame at 280 x 372, its dark line and the ambient border (the panel row y, columns x0..x1).
// Along the row: the border, the line, the picture, the line, the border.
static void rot_row_frame(const rot_job_t *j, uint16_t *dst, int x0, int x1, int y)
{
    const int n = x1 - x0 + 1;
    const int32_t du = j->du, dv = j->dv, dqx = j->dqx, dqy = j->dqy;
    const int32_t u = lin_at(&j->u, x0, y), v = lin_at(&j->v, x0, y);
    const int32_t qx = lin_at(&j->qx, x0, y), qy = lin_at(&j->qy, x0, y);
    int la = 0, lb = n, pa = 0, pb = n;
    span(qx, dqx, (PIC_X0 - LINE_W) << RF, (PIC_X0 + PIC_W + LINE_W) << RF, n, &la, &lb);
    span(qy, dqy, (PIC_Y0 - LINE_W) << RF, (PIC_Y0 + PIC_H + LINE_W) << RF, n, &la, &lb);
    span(u, du, 0, LCD_W << RF, n, &pa, &pb);
    span(v, dv, 0, LCD_H << RF, n, &pa, &pb);
    pa = clampi(pa, la, lb);
    pb = pa < pb ? clampi(pb, la, lb) : pa;
    rot_border(dst, la, qx, qy, dqx, dqy);
    memset(dst + la, 0, (size_t)(pa - la) * 2);
    rot_run_safe(j, dst, pa, pb, x0, y, du, dv);
    memset(dst + pb, 0, (size_t)(lb - pb) * 2);
    rot_border(dst + lb, n - lb, qx + lb * dqx, qy + lb * dqy, dqx, dqy);
}

// the panel rows y0..y1 at full width (PANEL pixels each) into dst: the circle of each row (s_rx0..s_rx1), black
// outside it (the glass shows only the circle)
static void rot_rows(const rot_job_t *j, uint16_t *dst, int y0, int y1)
{
    for (int y = y0; y <= y1; y++, dst += PANEL) {
        const int x0 = s_rx0[y], x1 = s_rx1[y];
        memset(dst, 0, (size_t)x0 * 2);
        if (j->frame) {
            rot_row_frame(j, dst + x0, x0, x1, y);
        } else {
            rot_row_img(j, dst + x0, x0, x1, y);
        }
        memset(dst + x1 + 1, 0, (size_t)(PANEL - 1 - x1) * 2);
    }
}

// before a frame: the requests of "pshot"; returns phi of the frame (0: the paths with no turn)
static float rot_frame_start(int orient)
{
    if (s_mirror_full) {
        s_mirror_full = false;
        s_sum_ok = false;
        s_border_all = true;
    }
    s_mirror_hold = s_mirror_want;
    return rot_residual(orient & 0xFF);
}

// after a frame
static void rot_shown(float phi)
{
    s_shown_phi = phi;
    s_frames_done++;
}

// THE STREAM. A turned frame goes as ONE window (all of the panel) and ONE colour write: the chunks follow each other
// with CS held low, with no window or command between them (each command of the chunks of lcd_send_*() costs about
// 0.1 ms of this core). The transactions go to the SPI device of esp_lcd directly; the bus is held for all of the
// frame, so no other transaction comes between them. (esp_lcd_panel_io_spi_t and its transaction type of ESP-IDF 6.1
// start with these fields: esp_lcd keeps them private.)
typedef struct {
    esp_lcd_panel_io_t base;
    spi_device_handle_t dev;
} lcd_io_head_t;
typedef struct {
    spi_transaction_t base;
    struct {
        unsigned int dc_gpio_level : 1;
        unsigned int en_trans_done_cb : 1;
    } flags;
} lcd_trans_t;
#define ROT_BUFS 2
static lcd_trans_t s_rt[ROT_BUFS];
static int s_rt_sent, s_rt_got;  // the chunks of this frame sent, and their transactions back

static spi_device_handle_t rot_dev(void)
{
    return ((lcd_io_head_t *)s_io)->dev;
}
// one transaction back (the oldest one)
static void rot_stream_get(void)
{
    spi_transaction_t *t;
    const int64_t tw = esp_timer_get_time();
    ESP_ERROR_CHECK(spi_device_get_trans_result(rot_dev(), &t, portMAX_DELAY));
    s_wait_us += esp_timer_get_time() - tw;
    s_rt_got++;
}
static void rot_stream_begin(void)
{
    lcd_window(0, PANEL - 1, 0, PANEL - 1);  // (it also waits for the transfers of esp_lcd before it)
    ESP_ERROR_CHECK(spi_device_acquire_bus(rot_dev(), portMAX_DELAY));
    lcd_trans_t h = {.base = {.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_CS_KEEP_ACTIVE, .length = 32, .user = s_io}};
    h.base.tx_data[0] = QSPI_OP_COLOR;
    h.base.tx_data[2] = 0x2C;
    ESP_ERROR_CHECK(spi_device_polling_transmit(rot_dev(), &h.base));
    s_rt_sent = s_rt_got = 0;
}
// the buffer of chunk k: free when the chunk ROT_BUFS before it is sent
static uint16_t *rot_stream_buf(int k)
{
    while (s_rt_got < k - ROT_BUFS + 1) {
        rot_stream_get();
    }
    return s_dma_buf[k % ROT_BUFS];
}
static void rot_stream_put(int k, const uint16_t *buf, int bytes, bool last)
{
    lcd_trans_t *t = &s_rt[k % ROT_BUFS];
    *t = (lcd_trans_t){.base = {.flags = SPI_TRANS_MODE_QIO | (last ? 0 : SPI_TRANS_CS_KEEP_ACTIVE),
                                .length = (size_t)bytes * 8,
                                .tx_buffer = buf,
                                .user = s_io}};
    ESP_ERROR_CHECK(spi_device_queue_trans(rot_dev(), &t->base, portMAX_DELAY));
    s_rt_sent++;
}
static void rot_stream_end(void)
{
    while (s_rt_got < s_rt_sent) {
        rot_stream_get();
    }
    spi_device_release_bus(rot_dev());
}

// a frame turned by phi (not 0): all chunks of the circle
static void rot_flush(const uint16_t *fb, int orient, float phi)
{
    const int o = orient & 0xFF;
    if (orient & ORIENT_RHI) {
        tables_want(o | ORIENT_NATIVE | ORIENT_RHI, PANEL, PANEL);
    } else if (orient & ORIENT_NATIVE) {
        tables_want(o | ORIENT_NATIVE, NAT, NAT);
    } else {
        if (tables_want(o, LCD_W, LCD_H)) {
            s_ag_ok = false;
        }
        ambient_grid(fb);
        ambient_strips();
    }
    const float rad = phi * (float)M_PI / 180.0f, cf = cosf(rad), sf = sinf(rad);
    const double c = cf, s = sf, mid = PANEL / 2.0;
    rot_job_t j = {.fb = fb + s_base, .sx = s_sx, .sy = s_sy};
    j.qx = rot_lin(mid, c, s);
    j.qy = rot_lin(mid, -s, c);
    if (orient & ORIENT_RHI) {
        j.w = j.h = PANEL;
        j.u = j.qx;
        j.v = j.qy;
    } else if (orient & ORIENT_NATIVE) {
        const double r = (double)NAT / PANEL;
        j.w = j.h = NAT;
        j.u = rot_lin(mid * r, c * r, s * r);
        j.v = rot_lin(mid * r, -s * r, c * r);
    } else {
        const double rx = (double)LCD_W / PIC_W, ry = (double)LCD_H / PIC_H;
        j.w = LCD_W;
        j.h = LCD_H;
        j.frame = true;
        j.u = rot_lin((mid - PIC_X0) * rx, c * rx, s * rx);
        j.v = rot_lin((mid - PIC_Y0) * ry, -s * ry, c * ry);
    }
    j.du = lin_dx(&j.u);
    j.dv = lin_dx(&j.v);
    j.dqx = lin_dx(&j.qx);
    j.dqy = lin_dx(&j.qy);
    rot_stream_begin();
    for (int k = 0; k < CHUNKS; k++) {
        const int y0 = k * CHUNK_ROWS, y1 = y0 + CHUNK_ROWS - 1 < PANEL - 1 ? y0 + CHUNK_ROWS - 1 : PANEL - 1;
        uint16_t *dst = rot_stream_buf(k);
        const int64_t t0 = esp_timer_get_time();
        rot_rows(&j, dst, y0, y1);
        s_t_band += esp_timer_get_time() - t0;  // (the flush log: "the band" is the time of the turn)
        rot_stream_put(k, dst, (y1 - y0 + 1) * PANEL * 2, k == CHUNKS - 1);
        mirror_put(0, PANEL - 1, y0, y1, dst);
    }
    rot_stream_end();
    s_sum_ok = false;  // (the next frame with phi 0 sends all)
    s_border_all = true;
}

// the touch: a panel point to the point of the picture with no turn (the inverse of the turn on the panel)
static void rot_touch(int *tx, int *ty)
{
    const float phi = s_shown_phi;
    if (phi == 0.0f) {
        return;
    }
    const float rad = phi * (float)M_PI / 180.0f;
    float qx, qy;
    rot_src(*tx, *ty, cosf(rad), sinf(rad), &qx, &qy);
    *tx = (int)floorf(qx);
    *ty = (int)floorf(qy);
}

void board_rot_shown(int *orient, float *phi)
{
    *orient = s_shown;
    *phi = s_shown_phi;
}

const uint16_t *board_pshot_begin(int *w, int *h)
{
    if (!s_mirror) {
        uint16_t *m = heap_caps_calloc((size_t)PANEL * PANEL, 2, MALLOC_CAP_SPIRAM);
        if (!m) {
            return NULL;
        }
        s_mirror = m;
    }
    // a full frame goes into the copy, then the flush task holds it still between two frames
    s_mirror_full = true;
    const uint32_t n0 = s_frames_done;
    for (int i = 0; i < 300 && s_frames_done - n0 < 2; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    s_mirror_want = true;
    for (int i = 0; i < 300 && !s_mirror_hold; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (s_frames_done - n0 < 2 || !s_mirror_hold) {
        board_pshot_end();
        return NULL;
    }
    *w = PANEL;
    *h = PANEL;
    return s_mirror;
}

void board_pshot_end(void)
{
    s_mirror_want = false;
    s_mirror_full = true;  // (the chunks of the still time did not go into the copy)
}
#else
static inline float rot_frame_start(int orient)
{
    (void)orient;
    return 0.0f;
}
static inline void rot_shown(float phi)
{
    (void)phi;
}
static inline void rot_flush(const uint16_t *fb, int orient, float phi)
{
    (void)fb;
    (void)orient;
    (void)phi;
}
static inline void rot_touch(int *tx, int *ty)
{
    (void)tx;
    (void)ty;
}
#endif

static void lcd_job(int job, uint8_t arg);

static void flush_task(void *arg)
{
    frame_t f;
    int64_t t_log = esp_timer_get_time(), busy = 0;
    int frames = 0;
    for (;;) {
        xQueueReceive(s_flush_q, &f, portMAX_DELAY);
        if (f.job != JOB_FRAME) {
            lcd_job(f.job, f.arg);
            xSemaphoreGive(s_flush_idle);
            continue;
        }
        const float phi = rot_frame_start(f.orient);  // (the free turn, rotate.h: 0 when it is off)
        te_wait();
        const int64_t t0 = esp_timer_get_time();
        if (phi != 0.0f) {
            rot_flush(f.fb, f.orient, phi);
        } else if (f.orient & ORIENT_RHI) {
            lcd_send_native_hi(f.fb, f.orient & 0xFF);
        } else if (f.orient & ORIENT_NATIVE) {
            lcd_send_native(f.fb, f.orient & 0xFF);
        } else {
            lcd_send_frame(f.fb, f.orient & 0xFF);
        }
        s_shown = f.orient;
        rot_shown(phi);
        // (each 10 s: the frames and the mean time of one flush; the speed of the scale and the border)
        const int64_t t1 = esp_timer_get_time();
        busy += t1 - t0;
        frames++;
        if (t1 - t_log >= 10000000) {
            ESP_LOGI(TAG,
                     "lcd: %d frames in %d s (%s), a flush %.1f ms (%.1f ms of it waits for the SPI; the band %.1f, "
                     "the row scale %.1f), orient %d",
                     frames, (int)((t1 - t_log) / 1000000),
                     (f.orient & ORIENT_RHI)      ? "the round frame 466 (1:1)"
                     : (f.orient & ORIENT_NATIVE) ? "the round frame"
                                                  : "the 320 x 240 frame + border",
                     busy / 1000.0 / frames, s_wait_us / 1000.0 / frames, s_t_band / 1000.0 / frames,
                     s_t_hrow / 1000.0 / frames, f.orient & 0xFF);
#if !SW
            ESP_LOGI(TAG, "lcd: TE %u pulses in %d s (high %d us, a scan %d us), %u frames with no pulse%s",
                     (unsigned)s_te_pulses, (int)((t1 - t_log) / 1000000), (int)s_te_high_us, (int)s_te_period_us,
                     (unsigned)s_te_late, s_te_off ? ", TE OFF" : "");
            s_te_pulses = s_te_late = 0;
#endif
            s_wait_us = s_t_band = s_t_hrow = 0;
            t_log = t1;
            busy = 0;
            frames = 0;
        }
        xSemaphoreGive(s_flush_idle);
        vTaskDelay(1);  // the lower tasks of this core (touch, idle) get time
    }
}

void board_lcd_flush(const uint16_t *fb, int orient)
{
    xSemaphoreTake(s_flush_idle, portMAX_DELAY);
    frame_t f = {.fb = fb, .orient = orient, .job = JOB_FRAME};
    xQueueSend(s_flush_q, &f, portMAX_DELAY);
}

// A list of panel commands on the flush task, between two frames. The call comes back when the list is done.
static void lcd_job_run(int job, uint8_t arg)
{
    xSemaphoreTake(s_flush_idle, portMAX_DELAY);
    frame_t f = {.job = (uint8_t)job, .arg = arg};
    xQueueSend(s_flush_q, &f, portMAX_DELAY);
    xSemaphoreTake(s_flush_idle, portMAX_DELAY);  // (the flush task gives it after the list)
    xSemaphoreGive(s_flush_idle);
}

// black on the whole panel (the start)
static void lcd_clear(void)
{
    for (int c = 0; c < CHUNKS; c++) {
        uint16_t *dst = dma_next();
        memset(dst, 0, CHUNK_BYTES);
        send_chunk(c, dst);
    }
}

static void lcd_init(void)
{
#if SW
    vTaskDelay(pdMS_TO_TICKS(120));  // (ioe_init() did the reset)
#else
    gpio_config_t rst = {.pin_bit_mask = 1ULL << PIN_LCD_RST, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&rst);
    gpio_set_level(PIN_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(PIN_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
#endif

    spi_bus_config_t bus = {
            .sclk_io_num = PIN_LCD_CLK,
            .data0_io_num = PIN_LCD_D0,
            .data1_io_num = PIN_LCD_D1,
            .data2_io_num = PIN_LCD_D2,
            .data3_io_num = PIN_LCD_D3,
            .data4_io_num = -1,
            .data5_io_num = -1,
            .data6_io_num = -1,
            .data7_io_num = -1,
            .max_transfer_sz = CHUNK_BYTES,
            .isr_cpu_id = ESP_INTR_CPU_AFFINITY_1,  // (the core of the flush task: see frame_t)
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));
    esp_lcd_panel_io_spi_config_t io = {
            .cs_gpio_num = PIN_LCD_CS,
            .dc_gpio_num = GPIO_NUM_NC,
            .spi_mode = 0,
            .pclk_hz = LCD_PCLK_HZ,
            .trans_queue_depth = 10,
            .on_color_trans_done = on_color_done,
            .lcd_cmd_bits = 32,
            .lcd_param_bits = 8,
            .flags.quad_mode = true,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io, &s_io));
    s_dma_free = xSemaphoreCreateCounting(2, 2);
    for (int i = 0; i < 2; i++) {
        s_dma_buf[i] = heap_caps_malloc(CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        assert(s_dma_buf[i]);
    }
    for (int i = 0; i < 2; i++) {
        s_hrow[i] = heap_caps_malloc(PANEL * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    s_band = heap_caps_malloc(BAND_ROWS * NAT * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    assert(s_hrow[0] && s_hrow[1] && s_band);
    chord_init();
    zoom_table(s_nx, s_nwx, PANEL, NAT);
    zoom_table(s_ny, s_nwy, PANEL, NAT);
    zoom_table(s_fx, s_fwx, PIC_W, LCD_W);
    zoom_table(s_fy, s_fwy, PIC_H, LCD_H);
    fade_init();

    s_flush_q = xQueueCreate(1, sizeof(frame_t));
    s_flush_idle = xSemaphoreCreateBinary();
    xSemaphoreGive(s_flush_idle);
    // The flush uses most of core 1 (the band copy). The I2C readers of core 1 (the touch 5, the power key 5) hold the
    // bus lock until they run again after their read: above them (7), the flush stopped them for up to 100 ms (late,
    // uneven touch points; a frame that waited for the bus). Priority 4: below them, equal to the IMU (turns of 1 ms),
    // and above the core-1 workers of the apps (2-3: at 3, CUBBY took half of core 1 from the flush: 13 fps, 0.7 s
    // stops).
    te_init();
    xTaskCreatePinnedToCore(flush_task, "lcd", 4096, NULL, 4, NULL, 1);
    lcd_job_run(JOB_START, 0);  // (the start list of the panel, on the flush task as each use of the screen bus)
}

// The brightness (51h). The command goes between two frames.
void board_backlight(uint8_t level)
{
    if (!s_flush_idle) {
        return;
    }
    lcd_job_run(JOB_BRIGHT, level);
}

// ---------------------------------------------------------------- speaker

// the amplifier on / off (the StopWatch: GPIO14 and the pin 10 of the M5IOE1)
#if SW
#define AMP(on) (gpio_set_level(PIN_PA, (on)), ioe_set(IOE_SPK, (on)))
#else
#define AMP(on) gpio_set_level(PIN_PA, (on))
#endif
static bool s_spk_hold;  // board_speaker_hold(): the amplifier stays on in the screen sleep
void board_speaker(bool on)
{
    s_spk_on = on;
    if (!s_scr_sleep || s_spk_hold) {
        AMP(on);
    }
}

void board_speaker_hold(bool hold)
{
    s_spk_hold = hold;
    if (s_scr_sleep) {
        AMP(hold && s_spk_on);
    }
}

// the lists of panel commands (the flush task runs them: lcd_job_run)
static void lcd_job(int job, uint8_t arg)
{
    if (job == JOB_START) {
        // the start list of the Waveshare BSP (CO5300), RGB565; the brightness stays 0 until the first frame
        lcd_cmd(0xFE, (uint8_t[]){0x20}, 1);
        lcd_cmd(0x19, (uint8_t[]){0x10}, 1);
        lcd_cmd(0x1C, (uint8_t[]){0xA0}, 1);
        lcd_cmd(0xFE, (uint8_t[]){0x00}, 1);
        lcd_cmd(0xC4, (uint8_t[]){0x80}, 1);
        lcd_cmd(0x3A, (uint8_t[]){0x55}, 1);  // RGB565
        lcd_cmd(0x35, (uint8_t[]){0x00}, 1);  // tear effect on
        lcd_cmd(0x53, (uint8_t[]){0x20}, 1);  // brightness control on
        lcd_cmd(0x51, (uint8_t[]){0x00}, 1);  // dark until the first frame
        lcd_cmd(0x63, (uint8_t[]){0xFF}, 1);
        lcd_cmd(0x11, NULL, 0);  // sleep out
        vTaskDelay(pdMS_TO_TICKS(120));
        lcd_clear();
        lcd_cmd(0x29, NULL, 0);  // display on
        vTaskDelay(pdMS_TO_TICKS(10));
    } else if (job == JOB_BRIGHT) {
        s_bright = arg;
        if (!s_scr_sleep) {
            lcd_cmd(0x51, &s_bright, 1);
        }
    } else if (job == JOB_SLEEP) {
        lcd_cmd(0x28, NULL, 0);  // display off (the touch is another chip)
        lcd_cmd(0x10, NULL, 0);  // sleep in
        AMP(s_spk_hold && s_spk_on);
        s_scr_sleep = true;
    } else if (job == JOB_WAKE) {
        lcd_cmd(0x11, NULL, 0);
        vTaskDelay(pdMS_TO_TICKS(120));
        lcd_cmd(0x29, NULL, 0);
        lcd_cmd(0x51, &s_bright, 1);
        AMP(s_spk_on);
        s_scr_sleep = false;
    } else if (job == JOB_OFF) {
        lcd_cmd(0x28, NULL, 0);
        lcd_cmd(0x10, NULL, 0);
    }
}

void board_screen_sleep(bool sleep)
{
    if (sleep == s_scr_sleep) {
        return;
    }
    lcd_job_run(sleep ? JOB_SLEEP : JOB_WAKE, 0);
}

// ---------------------------------------------------------------- keys

#if SW
// KEY A (yellow) = BOOT: down while it is down. KEY B (blue) = PWR: down while it is down. The power key of the M5PM1 =
// PWR: its state (0x48 bit 0) each KEY_POLL_MS; a push that came and went between two reads (bit 7, the chip clears
// it at the read) gives a KEY_LATCH_MS pulse. A new push of a key gives a short tick of the motor.
static bool s_a_down, s_b_down;
static volatile bool s_keys_app;  // an app with APP_KEY_TWO is open: KEY B is its key (no PWR), no tick of the keys
void board_keys_for_app(bool on)
{
    s_keys_app = on;
}

bool board_key_b_down(void)
{
    return gpio_get_level(PIN_KEY_B) == 0;
}
int board_app_keys(void)
{
    return 2;
}

bool board_boot_key_down(void)
{
    const bool a = gpio_get_level(PIN_KEY_A) == 0;
    if (a && !s_a_down && !s_keys_app) {
        haptic_play(HAPTIC_KEY);
    }
    s_a_down = a;
    return a;
}

// The M5PM1 is slow on the bus (a read of one register takes ms): the frame must not wait for it. A task of its own
// reads the key each KEY_POLL_MS; the frame reads only its result.
static volatile bool s_pm_down;

// The green LED (LED_EN of the M5PM1, 0x06 bit 4) is on only while the battery charges: CHG_STAT low (GPIO2, 0x12
// bit 2) and a power source that is not the battery (0x04 is not 2; the StopWatch shows 5 with the USB, not the 1 of
// the M5PM1 library). At other times it is off, to save the battery. A read each 2 s.
static void pm1_led_check(void)
{
    static uint32_t s_at;
    static int s_led = -1;
    const uint32_t now = tfn_now_ms32();
    if (s_at && now - s_at < 2000) {
        return;
    }
    s_at = now | 1;
    uint8_t in = 0xFF, src = 0;
    if (reg_read(s_pm1, 0x04, &src, 1) != ESP_OK || reg_read(s_pm1, 0x12, &in, 1) != ESP_OK) {
        return;
    }
    const int on = (src & 0x07) != 2 && !(in & 0x04);
    if (on != s_led) {
        reg_bits(s_pm1, 0x06, on ? 0x10 : 0, on ? 0 : 0x10);
        s_led = on;
    }
}

static void pm1_key_task(void *arg)
{
    (void)arg;
    for (;;) {
        pm1_led_check();
        uint8_t st = 0;
        if (reg_read(s_pm1, 0x48, &st, 1) == ESP_OK) {
            s_pm_down = st & 0x01;  // (the power key is down now)
            if ((st & 0x80) && !s_pm_down) {
                s_key_until = tfn_now_ms32() + KEY_LATCH_MS;  // (a push that came and went between two reads)
            }
        }
        vTaskDelay(pdMS_TO_TICKS(KEY_POLL_MS));
    }
}

bool board_pwr_key_down(void)
{
    const uint32_t now = tfn_now_ms32();
    // (an app with APP_KEY_TWO: KEY B is its key; the power key stays PWR = BACK)
    const bool kb = !s_keys_app && gpio_get_level(PIN_KEY_B) == 0;
    const bool d = kb || s_pm_down || (int32_t)(s_key_until - now) > 0;
    if (d && !s_b_down) {
        haptic_play(HAPTIC_KEY);
    }
    s_b_down = d;
    return d;
}
#else
// A short push of PWR (AXP2101) or of BOOT (GPIO0) gives a KEY_LATCH_MS pulse (back). A push of 4 s on PWR stops the
// power (the AXP2101 does it). With CONFIG_TFN_BOOT_HOLD_OFF: BOOT is a key of its own (main_keys.c: a short push is
// back, a hold of 2 s powers off, an app with app_t.key gets it), and the AXP2101 stops the power after 10 s of PWR.
#if CONFIG_TFN_BOOT_HOLD_OFF
bool board_boot_key_down(void)
{
    return gpio_get_level(PIN_BOOT) == 0;
}
#else
bool board_boot_key_down(void)
{
    return false;
}  // (no second key for CHAT on this board)
#endif

bool board_pwr_key_down(void)
{
    uint32_t now = tfn_now_ms32();
    if (now - s_key_polled >= KEY_POLL_MS) {
        s_key_polled = now;
        uint8_t st;
        if (reg_read(s_axp, AXP_IRQ_ST1, &st, 1) == ESP_OK && (st & PKEY_ALL)) {
            reg_write(s_axp, AXP_IRQ_ST1, st & PKEY_ALL);
            if (st & PKEY_SHORT) {
                s_key_until = now + KEY_LATCH_MS;
            }
        }
    }
#if !CONFIG_TFN_BOOT_HOLD_OFF
    bool boot = gpio_get_level(PIN_BOOT) == 0;
    if (boot && !s_boot_down) {
        s_key_until = now + KEY_LATCH_MS;
    }
    s_boot_down = boot;
#endif
    return (int32_t)(s_key_until - now) > 0;
}
#endif  // SW

// ---------------------------------------------------------------- touch

// The CST9217 report (the Waveshare component esp_lcd_touch_cst9217): write the register 0xD000, then read 5 bytes for
// each point and 5 more; byte 6 = 0xAB, byte 5 & 0x7F = the points; point i at 5 i (+ 2 after the first): byte 0 & 0x0F
// = 6 (down), x = b1 << 4 | b3 >> 4, y = b2 << 4 | b3 & 15 (panel px, mirrored on both axes).
// The console "tpdiag N": the reads of each second by result; "tpreg" is not on this chip (16-bit registers).
static struct {
    int64_t until, t0;
    uint32_t ok, bad, err, touched;
} s_tpd;
void board_tp_diag(int secs)
{
    const int64_t now = esp_timer_get_time() / 1000;
    s_tpd.until = now + (secs > 120 ? 120 : secs) * 1000;
    s_tpd.t0 = now;
    s_tpd.ok = s_tpd.bad = s_tpd.err = s_tpd.touched = 0;
    ESP_LOGI(TAG, "tpdiag: %d s", secs);
}

#if SW
static void tp_reset(void)
{
    ioe_set(IOE_TP_RST, false);
    vTaskDelay(pdMS_TO_TICKS(10));
    ioe_set(IOE_TP_RST, true);
    vTaskDelay(pdMS_TO_TICKS(60));
}

// THE TOUCH CHIP of the StopWatch: a CST9217 at 0x5A (as the 1.75C) or a CST820 at 0x15 (M5GFX: a CST9217 can need
// 50 ms after its reset before it answers)
static void tp_find(void)
{
    for (int i = 0; i < 10 && !s_tp; i++) {
        if (i2c_master_probe(s_bus, TP_ADDR, 20) == ESP_OK) {
            s_tp = add_dev(s_bus, TP_ADDR);
        } else if (i2c_master_probe(s_bus, CST_ADDR, 20) == ESP_OK) {
            s_tp = add_dev_hz(s_bus, CST_ADDR, PM1_HZ);  // (100 kHz, as the M5Stack demo)
            s_cst = true;
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    if (!s_tp) {
        ESP_LOGE(TAG, "touch: no chip at 0x%02X or 0x%02X", TP_ADDR, CST_ADDR);
        s_tp = add_dev(s_bus, TP_ADDR);
        return;
    }
    uint8_t id = 0;
    if (s_cst) {
        reg_read(s_tp, 0xA7, &id, 1);
    }
    ESP_LOGI(TAG, "touch: %s at 0x%02X%s", s_cst ? "CST820" : "CST9217", s_cst ? CST_ADDR : TP_ADDR,
             s_cst ? (id ? ", chip ID read" : ", no chip ID") : "");
}

// the I2C bus at the start (the log: which chips answer)
static void i2c_scan_log(void)
{
    char t[160] = "";
    for (int a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(s_bus, a, 10) == ESP_OK) {
            char w[8];
            snprintf(w, sizeof w, " %02X", a);
            strlcat(t, w, sizeof t);
        }
    }
    ESP_LOGI(TAG, "I2C bus:%s", t);
}
#else
static void tp_reset(void)
{
    gpio_set_level(PIN_TP_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_TP_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(60));
}
#endif

// a panel point (glass px) to the logical point of the frame now; false = outside the picture by much (no touch)
// held: the finger was on the picture in the last read: then it follows the finger anywhere on the glass (clamped to
// the edge of the picture), as at the screen edge of the CoreS3 (a pull out into the border must not lose the finger,
// for example in GUMMY SIEGE)
static bool panel_to_logical(int tx, int ty, int *lx, int *ly, bool held)
{
    const int shown = s_shown;
    if (shown < 0) {
        return false;
    }
    rot_touch(&tx, &ty);  // (the free turn: the point of the picture with no turn)
    const bool nat = shown & ORIENT_NATIVE;
    const int o = shown & 0xFF;
    int W, H, px, py;
    if (shown & ORIENT_RHI) {
        W = H = PANEL;  // (the hi round frame: the panel, 1:1)
        px = tx;
        py = ty;
    } else if (nat) {
        W = H = NAT;
        px = (tx * NAT + NAT / 2) / PANEL;
        py = (ty * NAT + NAT / 2) / PANEL;
    } else {
        W = LCD_W;
        H = LCD_H;
        px = ((tx - PIC_X0) * LCD_W + LCD_W / 2) / PIC_W;
        py = ((ty - PIC_Y0) * LCD_H + LCD_H / 2) / PIC_H;
        // a finger on the border near the picture is a touch at its edge (a thumb on a button at the edge)
        const int slack = 24;
        if (!held && (px < -slack || px >= W + slack || py < -slack || py >= H + slack)) {
            return false;
        }
    }
    px = px < 0 ? 0 : px >= W ? W - 1 : px;
    py = py < 0 ? 0 : py >= H ? H - 1 : py;
    switch (o) {
    case ORIENT_PORTRAIT:
        *lx = px;
        *ly = py;
        break;
    case ORIENT_PORTRAIT_FLIP:
        *lx = W - 1 - px;
        *ly = H - 1 - py;
        break;
    case ORIENT_LAND_A:
        *lx = py;
        *ly = W - 1 - px;
        break;
    default:
        *lx = H - 1 - py;
        *ly = px;
        break;
    }
    return true;
}

static int s_prev_n;  // the points of the last good read (a held finger: panel_to_logical)
#if SW
static int s_one_x, s_one_y;  // the place of the first finger (panel px); s_one_ok = a finger is on it now
static bool s_one_ok;
static int64_t s_settle;  // (ms: the first point stays at s_one_* until then)
// The CST820 report (as the CST816 of the AMOLED-1.8): from 0x02 the count, then XH XL YH YL (XH bits 7..6 = the
// event: 1 = up); one point, in panel px (the M5Stack demo). CST_MIRROR_X / Y: the turn of the chip.
#define CST_SCALE    1
#define CST_MIRROR_X 0
#define CST_MIRROR_Y 0
static int cst820_points(int *x, int *y, int max)
{
    // (from 0x00, 7 bytes, as the M5Stack demo: with a read from 0x02 the point stayed at the first place of a swipe)
    uint8_t all[7];
    const esp_err_t err = reg_read(s_tp, 0x00, all, sizeof all);
    const uint8_t *buf = all + 2;
    static uint32_t s_errors;
    if (err != ESP_OK) {
        if ((s_errors++ % 500) == 0) {
            ESP_LOGW(TAG, "touch read failed: %s (%lu times)", esp_err_to_name(err), (unsigned long)s_errors);
        }
        if ((s_errors % 50) == 0) {
            tp_reset();
        }
        return 0;
    }
    if (s_tpd.until) {
        // (tpdiag: each new report, raw: the 0x00..0x0F registers of the chip; the same bytes again are not logged)
        static uint8_t s_last[7];
        if (memcmp(all, s_last, sizeof all)) {
            memcpy(s_last, all, sizeof all);
            ESP_LOGI(TAG, "tpraw: %02X %02X | %02X %02X %02X %02X %02X", all[0], all[1], all[2], all[3], all[4], all[5],
                     all[6]);
        }
        if (esp_timer_get_time() / 1000 > s_tpd.until) {
            s_tpd.until = 0;
            ESP_LOGI(TAG, "tpdiag: end");
        }
    }
    int n = 0;
    const int points = buf[0] & 0x0F;
    if (points >= 1 && points <= 2 && (buf[1] >> 6) != 1 && max > 0) {
        int tx = (((buf[1] & 0x0F) << 8) | buf[2]) * CST_SCALE, ty = (((buf[3] & 0x0F) << 8) | buf[4]) * CST_SCALE;
        tx = CST_MIRROR_X ? PANEL - 1 - tx : tx;
        ty = CST_MIRROR_Y ? PANEL - 1 - ty : ty;
        // THE SECOND FINGER (measured): the count goes to 2, but the chip gives only one point, and that
        // point slides toward the second finger (about 15 px in a tap), then back in about 0.3 s. So while the count
        // is 2, the first point stays at its last place of one finger, and the second point is its mirror through
        // the centre (two thumbs are on the two sides); after it, the first point stays until the chip comes back.
        const int64_t now = esp_timer_get_time() / 1000;
        if (points == 2) {
            if (!s_one_ok || s_prev_n == 0) {
                s_one_x = tx;
                s_one_y = ty;
                s_one_ok = true;
            }
            tx = s_one_x;
            ty = s_one_y;
            s_settle = now + 300;
        } else if (s_one_ok && now < s_settle && abs(tx - s_one_x) + abs(ty - s_one_y) > 6) {
            tx = s_one_x;
            ty = s_one_y;
        } else {
            s_one_x = tx;
            s_one_y = ty;
            s_one_ok = true;
            s_settle = 0;
        }
        const bool in = panel_to_logical(tx, ty, &x[0], &y[0], s_prev_n > 0);
        if (in && points == 2 && max > 1 && panel_to_logical(PANEL - 1 - tx, PANEL - 1 - ty, &x[1], &y[1], true)) {
            n = 1;  // (+ 1 below)
        }
        if (s_tpd.until) {
            ESP_LOGI(TAG, "tppt: raw %02X %02X %02X %02X %02X panel (%d, %d) -> logical (%d, %d)%s, frame 0x%X", buf[0],
                     buf[1], buf[2], buf[3], buf[4], tx, ty, in ? x[0] : -1, in ? y[0] : -1, in ? "" : " (outside)",
                     s_shown);
        }
        n = in ? n + 1 : 0;
    } else {
        s_one_ok = false;  // (no finger: the next touch starts a new place)
        s_settle = 0;
    }
    s_prev_n = n;
    return n;
}
#endif
int board_touch_max(void)
{
#if SW
    if (s_cst) {
        return 1;  // (the CST820 reports one point)
    }
#endif
    return 2;
}
int board_touch_points(int *x, int *y, int max)
{
#if SW
    if (s_cst) {
        return cst820_points(x, y, max);
    }
#endif
    uint8_t reg[2] = {0xD0, 0x00}, buf[15];
    esp_err_t err = i2c_master_transmit(s_tp, reg, 2, I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        err = i2c_master_receive(s_tp, buf, sizeof buf, I2C_TIMEOUT_MS);
    }
    const int64_t now = esp_timer_get_time() / 1000;
    static uint32_t s_errors;
    if (err != ESP_OK) {
        if (s_tpd.until) {
            s_tpd.err++;
        }
        if ((s_errors++ % 500) == 0) {
            ESP_LOGW(TAG, "touch read failed: %s (%lu times)", esp_err_to_name(err), (unsigned long)s_errors);
        }
        if ((s_errors % 50) == 0) {
            tp_reset();
        }
        return 0;
    }
    int n = 0;
    if (s_tpd.until) {
        // (tpdiag: each new report, raw; the same bytes again are not logged)
        static uint8_t s_last[15];
        if (memcmp(s_last, buf, sizeof buf)) {
            memcpy(s_last, buf, sizeof buf);
            ESP_LOGI(TAG, "tpraw: %02X %02X %02X %02X %02X | %02X %02X | %02X %02X %02X %02X %02X %02X %02X %02X",
                     buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8], buf[9], buf[10], buf[11],
                     buf[12], buf[13], buf[14]);
        }
    }
    if (buf[6] != TP_ACK) {
        if (s_tpd.until) {
            s_tpd.bad++;
        }
    } else {
        if (s_tpd.until) {
            s_tpd.ok++;
        }
        int points = buf[5] & 0x7F;
        if (points > 2) {
            points = 2;
        }
        for (int i = 0; i < points && n < max; i++) {
            const uint8_t *p = buf + i * 5 + (i ? 2 : 0);
            if ((p[0] & 0x0F) != 0x06) {
                continue;
            }
            int tx = (p[1] << 4) | (p[3] >> 4), ty = (p[2] << 4) | (p[3] & 0x0F);
            tx = PANEL - 1 - tx;  // (the BSP: mirror x, mirror y)
            ty = PANEL - 1 - ty;
            const bool in = panel_to_logical(tx, ty, &x[n], &y[n], s_prev_n > n);
            if (s_tpd.until) {
                static int s_ltx = -1, s_lty = -1;
                if (abs(tx - s_ltx) > 3 || abs(ty - s_lty) > 3) {
                    s_ltx = tx, s_lty = ty;
                    ESP_LOGI(TAG, "tppt: point %d of %d status %X panel (%d, %d) -> logical (%d, %d)%s, frame 0x%X",
                             i + 1, points, p[0] & 0x0F, tx, ty, in ? x[n] : -1, in ? y[n] : -1, in ? "" : " (outside)",
                             s_shown);
                }
            }
            if (!in) {
                continue;
            }
            n++;
        }
        if (s_tpd.until && n) {
            s_tpd.touched++;
        }
    }
    if (s_tpd.until && now - s_tpd.t0 >= 1000) {
        ESP_LOGI(TAG, "tpd: ok %lu, no report %lu, read faults %lu; with a finger %lu", (unsigned long)s_tpd.ok,
                 (unsigned long)s_tpd.bad, (unsigned long)s_tpd.err, (unsigned long)s_tpd.touched);
        s_tpd.t0 = now;
        s_tpd.ok = s_tpd.bad = s_tpd.err = s_tpd.touched = 0;
        if (now > s_tpd.until) {
            s_tpd.until = 0;
            ESP_LOGI(TAG, "tpdiag: end");
        }
    }
    s_prev_n = n;
    return n;
}

// the CST9217 INT line (low while it has a touch report)
int board_touch_int_gpio(void)
{
    return PIN_TP_INT;
}
void board_touch_int_ack(void)
{
}

// ---------------------------------------------------------------- battery, power

#if SW
// the battery: the voltage of the M5PM1 (3.3 V = 0 %, 4.2 V = 100 %, as the M5Stack demo), the charger: VIN over 4 V
// and CHG_STAT low; a read at most every 2 s
static int s_bat_mv, s_ext = -1;
static bool s_bat_chg;
static void bat_read(void)
{
    static uint32_t s_at;
    const uint32_t now = tfn_now_ms32();
    if (s_at && now - s_at < 2000) {
        return;
    }
    s_at = now | 1;
    uint8_t in = 0xFF, src = 0xFF;
    s_bat_mv = pm1_mv(0x22);
    reg_read(s_pm1, 0x12, &in, 1);
    // the power source (0x04, the M5PM1 library: 0 = none, 1 = USB, 2 = the battery); the VIN register does not show
    // the USB-C of the StopWatch (744 mV with the USB on)
    s_ext = reg_read(s_pm1, 0x04, &src, 1) == ESP_OK ? (src & 0x07) == 1 : -1;
    s_bat_chg = s_ext == 1 && !(in & 0x04);
}

int board_battery(bool *charging, int *mv)
{
    bat_read();
    if (charging) {
        *charging = s_bat_chg;
    }
    if (mv) {
        *mv = s_bat_mv;
    }
    if (s_bat_mv < 2500) {
        return -1;  // (no battery, or no answer)
    }
    const int pc = (s_bat_mv - 3300) * 100 / 900;
    return pc < 0 ? 0 : pc > 100 ? 100 : pc;
}

int board_ext_power(void)
{
    bat_read();
    return s_ext;
}

void board_power_off(void)
{
    ESP_LOGI(TAG, "power off");
    board_haptic(0);
    lcd_job_run(JOB_OFF, 0);
    xSemaphoreTake(s_flush_idle, portMAX_DELAY);  // (no frame after this)
    AMP(0);
    vTaskDelay(pdMS_TO_TICKS(20));
    reg_write(s_pm1, 0x0C, 0xA1);  // the M5PM1: SHUTDOWN (the key 0xA, the command 1)
    vTaskDelay(pdMS_TO_TICKS(500));
    // still here (USB power): sleep until KEY A is pushed
    ESP_LOGW(TAG, "M5PM1 power off failed: deep sleep, KEY A wakes the board");
    esp_sleep_enable_ext1_wakeup_io(1ULL << PIN_KEY_A, ESP_EXT1_WAKEUP_ANY_LOW);
    esp_deep_sleep_start();
}
#else
int board_battery(bool *charging, int *mv)
{
    return axp2101_battery(s_axp, charging, mv);
}

int board_ext_power(void)
{
    return axp2101_vbus(s_axp);
}

bool board_charge_limit(int pct)
{
    return axp2101_charge_limit(s_axp, pct);
}

void board_power_off(void)
{
    ESP_LOGI(TAG, "power off");
    lcd_job_run(JOB_OFF, 0);
    xSemaphoreTake(s_flush_idle, portMAX_DELAY);  // (no frame after this)
    AMP(0);
    vTaskDelay(pdMS_TO_TICKS(20));
    uint8_t v;
    if (reg_read(s_axp, AXP_PMU_CFG, &v, 1) != ESP_OK) {
        v = 0x30;
    }
    reg_write(s_axp, AXP_PMU_CFG, v | 0x01);
    vTaskDelay(pdMS_TO_TICKS(500));
    // still here (USB power): sleep until BOOT is pushed
    ESP_LOGW(TAG, "AXP2101 power off failed: deep sleep, BOOT wakes the board");
    esp_sleep_enable_ext1_wakeup_io(1ULL << PIN_BOOT, ESP_EXT1_WAKEUP_ANY_LOW);
    esp_deep_sleep_start();
}
#endif  // SW

// ---------------------------------------------------------------- no SD card on this board

bool board_sd_mount(void)
{
    return false;
}
bool board_sd_check(void)
{
    return false;
}
bool board_sd_mounted(void)
{
    return false;
}
bool board_sd_info(uint32_t *total_kb, uint32_t *free_kb)
{
    (void)total_kb;
    (void)free_kb;
    return false;
}
bool board_sd_format(void)
{
    return false;
}

// ---------------------------------------------------------------- init

#if SW
void board_init(void)
{
    gpio_config_t out = {.pin_bit_mask = 1ULL << PIN_PA, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&out);
    gpio_set_level(PIN_PA, 0);
    gpio_config_t in = {.pin_bit_mask = (1ULL << PIN_KEY_A) | (1ULL << PIN_KEY_B) | (1ULL << PIN_TP_INT),
                        .mode = GPIO_MODE_INPUT,
                        .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);
    i2c_init();
    pm1_init();
    ioe_init();  // (the power of the screen, the resets)
    vTaskDelay(pdMS_TO_TICKS(50));
    tp_find();
    i2c_scan_log();
    if (s_pm1) {
        // (core 1, above the flush: the task holds the bus lock until it runs again after its read)
        xTaskCreatePinnedToCore(pm1_key_task, "pm1key", 2560, NULL, 5, NULL, 1);
    }
    AMP(1);
    lcd_init();
    ESP_LOGI(TAG,
             "M5Stack StopWatch: screen 466 x 466 round (the round frame 412 x 412, the CoreS3 frame at 280 x 372 + "
             "the ambient border), %d MHz",
             CONFIG_TFN_LCD_PCLK_MHZ);
}
#else
void board_init(void)
{
    gpio_config_t out = {.pin_bit_mask = (1ULL << PIN_PA) | (1ULL << PIN_TP_RST), .mode = GPIO_MODE_OUTPUT};
    gpio_config(&out);
    AMP(1);
    gpio_config_t in = {.pin_bit_mask = (1ULL << PIN_BOOT) | (1ULL << PIN_TP_INT),
                        .mode = GPIO_MODE_INPUT,
                        .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);
    i2c_init();
    axp_init();
    tp_reset();
    lcd_init();
    ESP_LOGI(TAG,
             "AMOLED 1.75C: screen 466 x 466 round (the round frame 412 x 412, the CoreS3 frame at 280 x 372 + the "
             "ambient border), %d MHz",
             CONFIG_TFN_LCD_PCLK_MHZ);
}
#endif  // SW

#endif  // CONFIG_TFN_TARGET_AMOLED175 || CONFIG_TFN_TARGET_STOPWATCH
