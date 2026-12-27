// Board support for the Guition JC3636F318 (ESP32-S31, 16 MB flash, 16 MB octal PSRAM), a desk knob with a round LCD.
// It has the same API as board.c (see board.h). The build uses this file in place of board.c when
// CONFIG_TFN_TARGET_F318 is on. The pins come from the schematic of the maker.
//
// Screen: ST77916, 360 x 360 round, QSPI on SPI2 (CS 13, CLK 12, D0..D3 14..17, RESET 18, TE 19), backlight GPIO7
//         (LEDC). The start list of this glass: boards/f318/lcd_init.inc.
// Touch:  CST816 at 0x15 on I2C1 (SDA 10, SCL 11, INT 8, RESET 9), one point.
// Motor:  a DRV2605L at 0x5A on I2C1 with a linear motor (LRA).
// I2C0:   SDA 42, SCL 43: the codec ES8389 at 0x10 (the speaker and two microphones, audio.c); the amplifier GPIO49.
// SD:     SDMMC, 4 bits (CLK 24, CMD 25, D0..D3 20..23).
// Knob:   a switch with two contacts, not a quadrature encoder: each step to the left closes GPIO3 for a moment, each
//         step to the right GPIO2. imu.c makes it a left/right tilt (no motion sensor).
// Ring:   12 WS2812 LEDs between the knob and the base, data on GPIO61 (led_ring.c). BOOT, in a small hole of the case, is
//         on the same line: it works only at the start (the download mode), and the board has no key for the user.
// Power:  a lithium cell, a slide switch and a TP4055 charger. The charger is alone: its current is a fixed resistor and
//         its status pin is at ground, so no CHARGE LIMIT is possible. GPIO51 (ADC2) measures the supply after the switch
//         through a 15k / 10k divider: the cell on the battery, but the USB when it is in (bat_rail.h). No power latch:
//         the power off is the deep sleep, and the knob wakes the board.
//
// THE PICTURE (BOARD_ROUND, BOARD_TOUCH_LOGICAL in board.h). The PPA of the chip scales each frame to the panel:
// - a round layout (the native frame, 412 x 412): by 14/16 to the whole panel;
// - the other apps (the CoreS3 frame, 320 x 240 or 240 x 320): by 18/16 to 360 x 270 (or 270 x 360), so the picture fills
//   the width of the circle and its corners are outside the circle; with app_t.round_fit by 14/16 to 280 x 210 (or
//   210 x 280), so all of it shows.
// The board has no motion sensor: SETUP > DISPLAY > ORIENTATION turns the picture in steps of 90 degrees
// (board_screen_turn_set()). The PPA does it too, not the panel (MADCTL): with a turn in the panel the flush would write
// the rows against the scan, and each moving picture would show a tear line.

#include "tfn_util.h"
#include "sdkconfig.h"

#if CONFIG_TFN_TARGET_F318

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "driver/ppa.h"
#include "driver/usb_serial_jtag.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_lcd_panel_commands.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_st77916.h"
#include "esp_cache.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_private/rtc_clk.h"
#include "esp_rom_sys.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "hal/wdt_hal.h"
#include "led_strip.h"
#include "riscv/rv_utils.h"
#include "soc/rtc.h"
#include "board.h"
#include "adc_s31.h"
#include "bat_rail.h"
#include "board_i2c.h"
#include "board_sd.h"
#include "gfx.h"
#include "knob_core.h"
#include "led_ring.h"
#include "settings.h"

_Static_assert(LCD_W == 240 && LCD_H == 320, "the JC3636F318 uses the CoreS3 frame: LCD_W 240, LCD_H 320 in board.h");
_Static_assert(BOARD_NATIVE_W == 412 && BOARD_NATIVE_H == 412, "the round frame of the JC3636F318 is 412 x 412");

static const char *TAG = "board";

#define PIN_I2C_SDA GPIO_NUM_42
#define PIN_I2C_SCL GPIO_NUM_43
#define PIN_TP_SDA  GPIO_NUM_10
#define PIN_TP_SCL  GPIO_NUM_11
#define PIN_TP_INT  GPIO_NUM_8
#define PIN_TP_RST  GPIO_NUM_9
#define PIN_LCD_CLK GPIO_NUM_12
#define PIN_LCD_CS  GPIO_NUM_13
#define PIN_LCD_D0  GPIO_NUM_14
#define PIN_LCD_D1  GPIO_NUM_15
#define PIN_LCD_D2  GPIO_NUM_16
#define PIN_LCD_D3  GPIO_NUM_17
#define PIN_LCD_RST GPIO_NUM_18
#define PIN_LCD_TE  GPIO_NUM_19  // the tear signal of the panel: high in the blank between two scans
#define PIN_LCD_BL  GPIO_NUM_7
#define PIN_PA      GPIO_NUM_49
#define PIN_KNOB_L  GPIO_NUM_3
#define PIN_KNOB_R  GPIO_NUM_2
#define PIN_LEDS    GPIO_NUM_61  // (and BOOT)

#define BAT_ADC_UNIT ADC_UNIT_2
#define BAT_ADC_CHAN ADC_CHANNEL_1  // GPIO51

#define TP_ADDR       0x15
#define TP_COUNT      0x02  // the number of points, then XH XL YH YL
#define TP_CHIP_ID    0xA7
#define TP_NO_SLEEP   0xFE  // 1 = no auto sleep (in its sleep the chip does not answer on I2C)
#define TP_EVENT_UP   1
#define TP_REFRESH_US 10000000

// the panel and the pictures on it
#define PANEL         BOARD_ROUND_PANEL
#define NAT           BOARD_NATIVE_W
#define SCALE_ROUND   14  // (sixteenths: the step of the PPA)
#define SCALE_ZOOM    18
#define SCALE_FIT     14
#define LCD_HOST      SPI2_HOST
#define LCD_PCLK_HZ   (CONFIG_TFN_LCD_PCLK_MHZ * 1000 * 1000)
#define CHUNK_ROWS    12                        // full panel rows in one DMA buffer
#define CHUNK_BYTES   (PANEL * CHUNK_ROWS * 2)  // 8640 bytes
#define QSPI_OP_CMD   0x02u
#define QSPI_OP_COLOR 0x32u
#define ORIENT_FIT    0x200       // (job_t.orient) the CoreS3 frame at the scale SCALE_FIT
#define TURN_STORE    "scr_turn"  // (the settings) board_screen_turn_set()
#define SLPOUT_MS     120         // the panel after its sleep
#define TE_WAIT_MS    25          // (a scan is about 17 ms)
#define TE_GIVE_UP    10          // the frames with no TE pulse before the flush stops to wait for it

_Static_assert(NAT *SCALE_ROUND / 16 == PANEL && LCD_H * SCALE_ZOOM / 16 == PANEL, "the frames fill the panel");

// THE FLUSH has two steps, each one in its own task, so that a frame can go to the panel while the next one is scaled
// (both steps in one task took more than one scan of the panel: 30 frames a second):
// - the scale task: the PPA writes the frame into one of the two pictures; then the app can draw into its buffer again;
// - the send task: it waits for the scan and sends the picture. It is the one task that uses the screen bus, on the core
//   of the interrupt of the bus (board_am175.c tells why). The lists of panel commands go to it too.
enum {
    JOB_FRAME,
    JOB_START,
    JOB_SLEEP,
    JOB_WAKE
};
// board_lcd_flush() -> the scale task
typedef struct {
    const uint16_t *fb;
    int orient;
    int job;  // JOB_*
} job_t;
typedef struct {
    uint16_t *px;  // PANEL x PANEL, the bytes of each pixel in CPU order (PSRAM)
    int mode;      // the kind of its last frame (scale_frame)
} pic_t;
// the scale task -> the send task
typedef struct {
    const pic_t *pic;
    int y0, y1;  // the rows to send
    int job;
} send_t;

// a frame and its place on the panel
typedef struct {
    int sw, sh;  // the frame
    int sixteenths;
    int ow, oh;  // the size on the panel (in the middle)
} place_t;

static struct {
    i2c_master_bus_handle_t bus, tbus;
    i2c_master_dev_handle_t tp, drv;
    // the screen
    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_handle_t panel;
    ppa_client_handle_t ppa;
    pic_t pic[2];
    size_t pic_size;
    SemaphoreHandle_t pic_free, dma_free, te;
    SemaphoreHandle_t idle;  // no job in the scale task
    uint16_t *dma_buf[2];
    unsigned dma_i;
    QueueHandle_t jobs, sends;
    int te_misses;              // the frames in a row with no TE pulse
    int64_t us_scale, us_send;  // the time of the frames since the last log line
    volatile int turn;          // the turn of the picture that the user set: steps of 90 degrees clockwise
    volatile bool fit;          // app_t.round_fit of the open app
    uint8_t bright;
    bool scr_sleep;
    // the sound
    bool spk_on, spk_hold, codec_runs;
    // the knob (its interrupt)
    volatile int steps;
    knob_t knob;
    volatile bool turned;  // a step with the screen off: it wakes the screen, as a push (board_pwr_key_down)
    // the battery
    adc_oneshot_unit_handle_t adc;
    adc_s31_t adc_cal;
    bool adc_tried;
    bat_rail_t bat;
    bat_rail_keep_t bat_kept;  // what the store has
    // the ring of lights
    led_strip_handle_t ring;
} s = {.spk_on = true};

// ---------------------------------------------------------------- I2C

static i2c_master_bus_handle_t new_bus(i2c_port_num_t port, gpio_num_t sda, gpio_num_t scl)
{
    i2c_master_bus_config_t c = {
            .i2c_port = port,
            .sda_io_num = sda,
            .scl_io_num = scl,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&c, &bus));
    return bus;
}

static void i2c_init(void)
{
    s.bus = new_bus(I2C_NUM_0, PIN_I2C_SDA, PIN_I2C_SCL);
    s.tbus = new_bus(I2C_NUM_1, PIN_TP_SDA, PIN_TP_SCL);
    s.tp = add_dev(s.tbus, TP_ADDR);
}

board_ver_t board_version(void)
{
    return BOARD_V2;
}

i2c_master_bus_handle_t board_i2c0(void)
{
    return s.bus;
}

// ---------------------------------------------------------------- the picture

void board_round_fit(bool on)
{
    s.fit = on;
}

static place_t place_of(bool native, bool land, bool fit)
{
    place_t p = {.sw = native ? NAT
                       : land ? LCD_H
                              : LCD_W,
                 .sh = native ? NAT
                       : land ? LCD_W
                              : LCD_H,
                 .sixteenths = native ? SCALE_ROUND
                               : fit  ? SCALE_FIT
                                      : SCALE_ZOOM};
    p.ow = p.sw * p.sixteenths / 16;
    p.oh = p.sh * p.sixteenths / 16;
    return p;
}

// black on the whole picture (the bands around a frame that does not fill the panel)
static void pic_clear(uint16_t *px)
{
    memset(px, 0, s.pic_size);
    // (to the PSRAM now: the PPA writes the PSRAM, and old cache lines must not go over its rows later)
    esp_cache_msync(px, s.pic_size, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
}

int board_screen_turn(void)
{
    return s.turn;
}

void board_screen_turn_set(int quarters)
{
    s.turn = quarters & 3;
    store_set(TURN_STORE, (uint32_t)s.turn);
}

// The PPA: the frame, scaled and turned by turn x 90 degrees, in the middle of the picture. The frames have the bytes of each
// pixel in bus order (byte_swap); the PPA has no such swap for its output (send_pic does it).
static void pic_scale(uint16_t *px, const uint16_t *fb, const place_t *p, int turn)
{
    // (the angles of the PPA go counterclockwise)
    static const ppa_srm_rotation_angle_t ANGLE[4] = {PPA_SRM_ROTATION_ANGLE_0, PPA_SRM_ROTATION_ANGLE_270,
                                                      PPA_SRM_ROTATION_ANGLE_180, PPA_SRM_ROTATION_ANGLE_90};
    const int w = turn & 1 ? p->oh : p->ow, h = turn & 1 ? p->ow : p->oh;
    ppa_srm_oper_config_t c = {
            .in = {.buffer = fb,
                   .pic_w = p->sw,
                   .pic_h = p->sh,
                   .block_w = p->sw,
                   .block_h = p->sh,
                   .srm_cm = PPA_SRM_COLOR_MODE_RGB565},
            .out = {.buffer = px,
                    .buffer_size = s.pic_size,
                    .pic_w = PANEL,
                    .pic_h = PANEL,
                    .block_offset_x = (PANEL - w) / 2,
                    .block_offset_y = (PANEL - h) / 2,
                    .srm_cm = PPA_SRM_COLOR_MODE_RGB565},
            .rotation_angle = ANGLE[turn],
            .scale_x = p->sixteenths / 16.0f,
            .scale_y = p->sixteenths / 16.0f,
            .byte_swap = true,
            .mode = PPA_TRANS_MODE_BLOCKING,
    };
    const esp_err_t e = ppa_do_scale_rotate_mirror(s.ppa, &c);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "the PPA: %s", esp_err_to_name(e));
    }
}

static bool IRAM_ATTR on_color_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s.dma_free, &woken);
    return woken == pdTRUE;
}

// a panel command (the driver component has no call for the sleep of the panel and for a window with many transfers)
static void lcd_cmd(uint8_t cmd, const uint8_t *data, size_t len)
{
    esp_lcd_panel_io_tx_param(s.io, (int)(QSPI_OP_CMD << 24 | (uint32_t)cmd << 8), data, len);
}

// The rows y0..y1-1 of the picture to the panel, the bytes of each pixel swapped to bus order. One window for all the
// rows, then the chunks one after the other (RAMWRC): a window for each chunk took 0.18 ms more for each of them.
static void send_pic(const uint16_t *px, int y0, int y1)
{
    const int x1 = PANEL - 1, ye = y1 - 1;
    lcd_cmd(LCD_CMD_CASET, (const uint8_t[]){0, 0, (uint8_t)(x1 >> 8), (uint8_t)x1}, 4);
    lcd_cmd(LCD_CMD_RASET, (const uint8_t[]){(uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(ye >> 8), (uint8_t)ye}, 4);
    for (int y = y0; y < y1; y += CHUNK_ROWS) {
        const int n = y1 - y < CHUNK_ROWS ? y1 - y : CHUNK_ROWS;
        // (one colour transfer at most runs while the next buffer fills: the two buffers take turns)
        xSemaphoreTake(s.dma_free, portMAX_DELAY);
        uint32_t *dst = (uint32_t *)s.dma_buf[s.dma_i++ & 1];
        const uint32_t *src = (const uint32_t *)(px + y * PANEL);
        for (int i = 0; i < PANEL * n / 2; i++) {
            const uint32_t v = src[i];
            dst[i] = ((v & 0x00FF00FFu) << 8) | ((v >> 8) & 0x00FF00FFu);
        }
        const uint32_t cmd = y == y0 ? LCD_CMD_RAMWR : LCD_CMD_RAMWRC;
        esp_lcd_panel_io_tx_color(s.io, (int)(QSPI_OP_COLOR << 24 | cmd << 8), dst, PANEL * n * 2);
    }
}

// ---------------------------------------------------------------- the tear signal (TE)
// A flush of the panel is shorter than one scan of it. So the flush starts at the start of the blank before a scan (the
// rising edge of TE): it stays in front of the scan down to the last row. No TE pulse (a panel fault): no wait.
static void IRAM_ATTR te_isr(void *arg)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s.te, &woken);
    portYIELD_FROM_ISR(woken);
}

static void te_init(void)
{
    s.te = xSemaphoreCreateBinary();
    gpio_config_t te = {.pin_bit_mask = 1ULL << PIN_LCD_TE, .mode = GPIO_MODE_INPUT, .intr_type = GPIO_INTR_POSEDGE};
    ESP_ERROR_CHECK(gpio_config(&te));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_LCD_TE, te_isr, NULL));
}

static void te_wait(void)
{
    if (s.te_misses >= TE_GIVE_UP) {
        return;
    }
    xSemaphoreTake(s.te, 0);  // (an old pulse)
    if (xSemaphoreTake(s.te, pdMS_TO_TICKS(TE_WAIT_MS)) == pdTRUE) {
        s.te_misses = 0;
    } else if (++s.te_misses >= TE_GIVE_UP) {
        ESP_LOGW(TAG, "no TE pulse in %d frames: the flush does not wait for the scan", TE_GIVE_UP);
    }
}

// ---------------------------------------------------------------- the two tasks of the flush

static void scale_frame(const job_t *j)
{
    static int s_mode = -1;  // the kind of the last frame
    static unsigned s_n;
    const int o = j->orient & 0xFF;
    const bool native = j->orient & ORIENT_NATIVE, fit = j->orient & ORIENT_FIT;
    const bool land = o == ORIENT_LAND_A || o == ORIENT_LAND_B;
    const int turn = s.turn, mode = turn * 8 + (native ? 0 : 1 + land + (fit ? 2 : 0));
    const place_t p = place_of(native, land, fit);
    xSemaphoreTake(s.pic_free, portMAX_DELAY);
    pic_t *pic = &s.pic[s_n++ & 1];
    const int64_t t0 = esp_timer_get_time();
    if (mode != pic->mode) {  // (a new place: the bands around the frame too)
        pic->mode = mode;
        pic_clear(pic->px);
    }
    pic_scale(pic->px, j->fb, &p, turn);
    s.us_scale += esp_timer_get_time() - t0;
    xSemaphoreGive(s.idle);
    const int y0 = mode != s_mode ? 0 : (PANEL - (turn & 1 ? p.ow : p.oh)) / 2;
    s_mode = mode;
    const send_t n = {.pic = pic, .y0 = y0, .y1 = PANEL - y0};
    xQueueSend(s.sends, &n, portMAX_DELAY);
}

static void scale_task(void *arg)
{
    job_t j;
    for (;;) {
        xQueueReceive(s.jobs, &j, portMAX_DELAY);
        if (j.job == JOB_FRAME) {
            scale_frame(&j);
        } else {
            const send_t n = {.job = j.job};  // (the send task gives s.idle after the list)
            xQueueSend(s.sends, &n, portMAX_DELAY);
        }
    }
}

static void panel_start(void);

static void panel_job(int job)
{
    if (job == JOB_SLEEP) {
        lcd_cmd(LCD_CMD_DISPOFF, NULL, 0);
        lcd_cmd(LCD_CMD_SLPIN, NULL, 0);
        return;
    }
    if (job == JOB_START) {
        panel_start();
    }
    lcd_cmd(LCD_CMD_SLPOUT, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(SLPOUT_MS));
    if (job == JOB_START) {
        send_pic(s.pic[0].px, 0, PANEL);  // (black)
    }
    lcd_cmd(LCD_CMD_DISPON, NULL, 0);
}

static void send_task(void *arg)
{
    int64_t t_log = esp_timer_get_time();
    int frames = 0;
    send_t n;
    for (;;) {
        xQueueReceive(s.sends, &n, portMAX_DELAY);
        if (n.job != JOB_FRAME) {
            panel_job(n.job);
            xSemaphoreGive(s.idle);
            continue;
        }
        te_wait();
        const int64_t t0 = esp_timer_get_time();
        send_pic(n.pic->px, n.y0, n.y1);
        xSemaphoreGive(s.pic_free);
        const int64_t t = esp_timer_get_time();
        s.us_send += t - t0;
        frames++;
        if (t - t_log >= 10000000) {
            ESP_LOGI(TAG, "lcd: %d frames in %d s; a frame: the scale %.1f ms, the send %.1f ms", frames,
                     (int)((t - t_log) / 1000000), s.us_scale * 0.001f / frames, s.us_send * 0.001f / frames);
            s.us_scale = s.us_send = 0;
            t_log = t;
            frames = 0;
        }
    }
}

void board_lcd_flush(const uint16_t *fb, int orient)
{
    xSemaphoreTake(s.idle, portMAX_DELAY);
    const job_t j = {.fb = fb, .orient = orient | (s.fit && !(orient & ORIENT_NATIVE) ? ORIENT_FIT : 0)};
    xQueueSend(s.jobs, &j, portMAX_DELAY);
}

// A list of panel commands on the send task, after the frames before it. The call comes back when the list is done.
static void lcd_job(int job)
{
    xSemaphoreTake(s.idle, portMAX_DELAY);
    const job_t j = {.job = job};
    xQueueSend(s.jobs, &j, portMAX_DELAY);
    xSemaphoreTake(s.idle, portMAX_DELAY);
    xSemaphoreGive(s.idle);
}

// The eye sees light on a curve: with a straight duty the lowest setting of the system (10 of 255) is still a lamp in a
// dark room. So the duty is the square of the level (128 gives 25 %, 255 gives all). A level above 0 gives 1 % or more:
// a shorter pulse can be too short for the driver of the LEDs, and the screen must not go black.
static void backlight_set(uint8_t level)
{
    const uint32_t duty = (uint32_t)level * level * 1023 / (255 * 255);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, level && duty < 10 ? 10 : duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

static void backlight_init(void)
{
    gpio_hold_dis(PIN_LCD_BL);  // (board_power_off() holds it low)
    ledc_timer_config_t lt = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .duty_resolution = LEDC_TIMER_10_BIT,
            .timer_num = LEDC_TIMER_1,
            .freq_hz = 20000,
            .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&lt));
    ledc_channel_config_t lc = {
            .gpio_num = PIN_LCD_BL,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = LEDC_CHANNEL_1,
            .timer_sel = LEDC_TIMER_1,
            .duty = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&lc));
}

static const st77916_lcd_init_cmd_t INIT[] = {
#include "lcd_init.inc"
};

static void panel_init(void)
{
    spi_bus_config_t bus =
            ST77916_PANEL_BUS_QSPI_CONFIG(PIN_LCD_CLK, PIN_LCD_D0, PIN_LCD_D1, PIN_LCD_D2, PIN_LCD_D3, CHUNK_BYTES);
    bus.isr_cpu_id = ESP_INTR_CPU_AFFINITY_1;  // (the core of the send task)
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));
    esp_lcd_panel_io_spi_config_t io = ST77916_PANEL_IO_QSPI_CONFIG(PIN_LCD_CS, on_color_done, NULL);
    io.pclk_hz = LCD_PCLK_HZ;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io, &s.io));
    st77916_vendor_config_t vc = {
            .init_cmds = INIT,
            .init_cmds_size = sizeof INIT / sizeof INIT[0],
            .flags.use_qspi_interface = 1,
    };
    const esp_lcd_panel_dev_config_t pc = {
            .reset_gpio_num = PIN_LCD_RST,
            .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
            .bits_per_pixel = 16,
            .vendor_config = &vc,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st77916(s.io, &pc, &s.panel));
}

// (the send task, one time)
static void panel_start(void)
{
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s.panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s.panel));
}

static void lcd_init(void)
{
    s.turn = (int)(store_get(TURN_STORE, 0) & 3);
    backlight_init();
    s.dma_free = xSemaphoreCreateCounting(2, 2);
    s.idle = xSemaphoreCreateBinary();
    s.jobs = xQueueCreate(1, sizeof(job_t));
    s.sends = xQueueCreate(1, sizeof(send_t));
    for (int i = 0; i < 2; i++) {
        s.dma_buf[i] = heap_caps_malloc(CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        assert(s.dma_buf[i]);
    }
    const size_t line = CONFIG_CACHE_L1_DCACHE_LINE_SIZE;  // (the output of the PPA: whole cache lines)
    s.pic_size = (PANEL * PANEL * 2 + line - 1) / line * line;
    s.pic_free = xSemaphoreCreateCounting(2, 2);
    for (int i = 0; i < 2; i++) {
        s.pic[i].px = heap_caps_aligned_calloc(line, 1, s.pic_size, MALLOC_CAP_SPIRAM);
        s.pic[i].mode = -1;
        assert(s.pic[i].px);
    }
    const ppa_client_config_t ppa = {.oper_type = PPA_OPERATION_SRM};
    ESP_ERROR_CHECK(ppa_register_client(&ppa, &s.ppa));
    panel_init();
    te_init();
    xSemaphoreGive(s.idle);
    xTaskCreatePinnedToCore(scale_task, "lcd_scale", 3072, NULL, 7, NULL, 1);
    xTaskCreatePinnedToCore(send_task, "lcd", 4096, NULL, 7, NULL, 1);
    lcd_job(JOB_START);
}

void board_backlight(uint8_t level)
{
    s.bright = level;
    if (!s.scr_sleep) {
        backlight_set(level);
    }
}

// ---------------------------------------------------------------- speaker

static void amp_set(void)
{
    gpio_set_level(PIN_PA, s.codec_runs && s.spk_on && (!s.scr_sleep || s.spk_hold));
}

void board_speaker(bool on)
{
    s.spk_on = on;
    amp_set();
}

void board_speaker_hold(bool hold)
{
    s.spk_hold = hold;
    amp_set();
}

void board_codec_runs(bool on)
{
    s.codec_runs = on;
    amp_set();
}

// ---------------------------------------------------------------- the knob and the key
// Each step of the knob closes the contact of its direction for some ms (knob_core.h finds the steps in the edges).
// With the screen off, the chip can be in the light sleep, and there only a level wakes it: the pins then have a level
// interrupt that turns itself off, and a step wakes the screen (it does not move the menu).
static const gpio_num_t KNOB[2] = {PIN_KNOB_L, PIN_KNOB_R};

static void IRAM_ATTR knob_isr(void *arg)
{
    const int k = (int)(intptr_t)arg;
    if (s.scr_sleep) {
        gpio_intr_disable(KNOB[k]);
        s.turned = true;
        return;
    }
    const bool low = !gpio_get_level(KNOB[k]), idle = !low && gpio_get_level(KNOB[!k]);
    if (knob_edge(&s.knob, low, idle, esp_timer_get_time())) {
        s.steps += k ? 1 : -1;
        led_ring_step_isr(k ? 1 : -1);
    }
}

// the interrupts of the knob for the screen on (edges) or off (a low level, also from the light sleep)
static void knob_mode(bool sleep)
{
    for (int k = 0; k < 2; k++) {
        gpio_intr_disable(KNOB[k]);
        if (sleep) {
            gpio_wakeup_enable(KNOB[k], GPIO_INTR_LOW_LEVEL);
        } else {
            gpio_wakeup_disable(KNOB[k]);
            gpio_set_intr_type(KNOB[k], GPIO_INTR_ANYEDGE);
        }
    }
    s.turned = false;
    s.scr_sleep = sleep;  // (before the interrupts: they read it)
    for (int k = 0; k < 2; k++) {
        gpio_intr_enable(KNOB[k]);
    }
}

// The LEDs keep their colours over a restart of the chip (the firmware of the maker turns them on): all off first.
static void ring_init(void)
{
    const led_strip_config_t sc = {
            .strip_gpio_num = PIN_LEDS, .max_leds = BOARD_LED_RING, .led_model = LED_MODEL_WS2812};
    const led_strip_rmt_config_t rc = {.resolution_hz = 10 * 1000 * 1000};
    const esp_err_t e = led_strip_new_rmt_device(&sc, &rc, &s.ring);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "no ring of lights: %s", esp_err_to_name(e));
        s.ring = NULL;
        return;
    }
    gpio_sleep_sel_dis(PIN_LEDS);  // (the line stays low in the light sleep: an edge is a bit for the first LED)
    led_strip_clear(s.ring);
}

// The first LED of the strip is at the USB connector, and the strip goes clockwise (the drawing of the maker). At the
// turn 0 the top of the picture is at the USB connector too; a turn of the picture is 3 LEDs.
void board_led_ring(const uint8_t (*rgb)[3])
{
    if (!s.ring) {
        return;
    }
    for (int i = 0; i < BOARD_LED_RING; i++) {
        led_strip_set_pixel(s.ring, (i + s.turn * BOARD_LED_RING / 4) % BOARD_LED_RING, rgb[i][0], rgb[i][1],
                            rgb[i][2]);
    }
    led_strip_refresh(s.ring);
}

static void knob_init(void)
{
    const gpio_config_t in = {.pin_bit_mask = 1ULL << PIN_KNOB_L | 1ULL << PIN_KNOB_R,
                              .mode = GPIO_MODE_INPUT,
                              .pull_up_en = GPIO_PULLUP_ENABLE};
    ESP_ERROR_CHECK(gpio_config(&in));
    for (int k = 0; k < 2; k++) {
        ESP_ERROR_CHECK(gpio_isr_handler_add(KNOB[k], knob_isr, (void *)(intptr_t)k));
    }
    knob_mode(false);
}

bool board_boot_key_down(void)
{
    return false;  // (the line of BOOT is the data line of the ring)
}

// the board has no key: a step of the knob with the screen off is the push that wakes it
bool board_pwr_key_down(void)
{
    const bool t = s.turned;
    s.turned = false;
    return t;
}

int board_wheel_pos(void)
{
    return s.steps;
}

int board_wheel_raw(void)
{
    return s.steps;
}

void board_screen_sleep(bool sleep)
{
    if (sleep == s.scr_sleep) {
        return;
    }
    if (sleep) {
        backlight_set(0);
        lcd_job(JOB_SLEEP);
    }
    knob_mode(sleep);
    if (!sleep) {
        lcd_job(JOB_WAKE);
        backlight_set(s.bright);
    }
    amp_set();
}

// ---------------------------------------------------------------- touch (CST816)

static void tp_init(void)
{
    const gpio_config_t rst = {.pin_bit_mask = 1ULL << PIN_TP_RST, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&rst));
    gpio_set_level(PIN_TP_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_TP_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    uint8_t id = 0;
    const esp_err_t e = reg_read(s.tp, TP_CHIP_ID, &id, 1);
    ESP_LOGI(TAG, "touch: CST816 type, chip ID 0x%02X (%s)", id, esp_err_to_name(e));
}

int board_touch_max(void)
{
    return 1;
}

// The point of the panel goes to a logical point of the frame now (BOARD_TOUCH_LOGICAL).
int board_touch_points(int *x, int *y, int max)
{
    static uint32_t s_errors;
    static int64_t s_refresh_at;
    uint8_t b[5];
    const esp_err_t e = reg_read(s.tp, TP_COUNT, b, sizeof b);
    if (e != ESP_OK) {
        if (s_errors++ % 500 == 0) {
            ESP_LOGW(TAG, "touch read failed: %s (%lu times)", esp_err_to_name(e), (unsigned long)s_errors);
        }
        s_refresh_at = 0;  // (a reset of the chip clears the setting below)
        return 0;
    }
    const int64_t now = esp_timer_get_time();
    if (s_refresh_at == 0 || now - s_refresh_at > TP_REFRESH_US) {
        s_refresh_at = now;
        reg_write(s.tp, TP_NO_SLEEP, 1);
    }
    const int count = b[0] & 0x0F;
    if (max < 1 || count < 1 || count > 2 || b[1] >> 6 == TP_EVENT_UP) {
        return 0;
    }
    int tx = (b[1] & 0x0F) << 8 | b[2], ty = (b[3] & 0x0F) << 8 | b[4];
    for (int q = s.turn; q > 0; q--) {  // (back by the turn of the picture)
        const int t = tx;
        tx = ty;
        ty = PANEL - 1 - t;
    }
    const place_t p = place_of(gfx_native(), orient_is_landscape(gfx_orient()), s.fit);
    const int lx = (tx - (PANEL - p.ow) / 2) * 16 / p.sixteenths, ly = (ty - (PANEL - p.oh) / 2) * 16 / p.sixteenths;
    x[0] = lx < 0 ? 0 : lx >= p.sw ? p.sw - 1 : lx;
    y[0] = ly < 0 ? 0 : ly >= p.sh ? p.sh - 1 : ly;
#if CONFIG_TFN_TOUCH_DEBUG
    ESP_LOGI(TAG, "touch panel=(%d,%d) logical=(%d,%d)", tx, ty, x[0], y[0]);
#endif
    return 1;
}

int board_touch_int_gpio(void)
{
    return PIN_TP_INT;
}

void board_touch_int_ack(void)
{
}

// ---------------------------------------------------------------- the vibration motor (DRV2605L)
// The chip drives the motor at its resonance with a feedback loop. It needs three values that its auto calibration
// measures (the motor turns for about a second): it runs one time, at the first vibration of a new board, and the values
// stay in the settings. At the start the chip goes to its standby: it keeps its state over a restart of the ESP32.
// board_haptic() writes the strength (the "real time playback" mode).
#define DRV_ADDR        0x5A
#define DRV_STATUS      0x00
#define DRV_MODE        0x01
#define DRV_RTP         0x02
#define DRV_GO          0x0C
#define DRV_RATED       0x16
#define DRV_CLAMP       0x17
#define DRV_CAL_COMP    0x18  // the results of the calibration: 0x18, 0x19 and the low bits of 0x1A
#define DRV_FEEDBACK    0x1A
#define DRV_CONTROL3    0x1D
#define DRV_MODE_RTP    0x05
#define DRV_MODE_CAL    0x07
#define DRV_MODE_STBY   0x40
#define DRV_LRA         0xB6  // FEEDBACK: an LRA, the brake factor 4x, the loop gain medium, the back-EMF gain 2
#define DRV_RTP_UNSIGN  0xA8  // CONTROL3: the RTP value has no sign; the noise gate 4 %, the supply compensation on
#define DRV_DIAG_FAILED 0x08
#define DRV_CAL_MS      1200        // (the longest auto calibration of the data sheet)
#define DRV_STORE       "f318_drv"  // the results (3 bytes), DRV_NO_CAL = none
#define DRV_NO_CAL      0xFFFFFFFFu

static void haptic_init(void)
{
    if (i2c_master_probe(s.tbus, DRV_ADDR, 50) != ESP_OK) {
        ESP_LOGW(TAG, "no DRV2605L: no vibration");
        return;
    }
    s.drv = add_dev(s.tbus, DRV_ADDR);
    reg_write(s.drv, DRV_GO, 0);
    reg_write(s.drv, DRV_MODE, DRV_MODE_STBY);
}

// the settings of the motor, and its calibration values (from the settings, or a new calibration)
static void haptic_setup(void)
{
    reg_write(s.drv, DRV_MODE, DRV_MODE_CAL);
    reg_write(s.drv, DRV_RATED, 0x3E);  // (the values of the data sheet for a 2 V LRA)
    reg_write(s.drv, DRV_CLAMP, 0x8C);
    reg_write(s.drv, DRV_FEEDBACK, DRV_LRA);
    reg_write(s.drv, DRV_CONTROL3, DRV_RTP_UNSIGN);
    uint8_t c[3];
    const uint32_t kept = store_get(DRV_STORE, DRV_NO_CAL);
    if (kept != DRV_NO_CAL) {
        for (int i = 0; i < 3; i++) {
            reg_write(s.drv, DRV_CAL_COMP + i, (uint8_t)(kept >> (8 * i)));
        }
        return;
    }
    reg_write(s.drv, DRV_GO, 1);
    vTaskDelay(pdMS_TO_TICKS(DRV_CAL_MS));
    uint8_t st = DRV_DIAG_FAILED;
    reg_read(s.drv, DRV_STATUS, &st, 1);
    const bool ok = !(st & DRV_DIAG_FAILED) && reg_read(s.drv, DRV_CAL_COMP, c, sizeof c) == ESP_OK;
    ESP_LOGI(TAG, "DRV2605L: status 0x%02X, the calibration of the motor %s", st, ok ? "is good" : "failed");
    if (ok) {
        store_set(DRV_STORE, c[0] | (uint32_t)c[1] << 8 | (uint32_t)c[2] << 16);
    }
}

// haptic.c calls it from its task: pct 0 = off (the standby), 1..100 = the strength
void board_haptic(int pct)
{
    static bool s_ready;
    if (!s.drv) {
        return;
    }
    if (pct > 0 && !s_ready) {
        s_ready = true;
        haptic_setup();
    }
    pct = pct < 0 ? 0 : pct > 100 ? 100 : pct;
    reg_write(s.drv, DRV_RTP, (uint8_t)(pct * 255 / 100));
    reg_write(s.drv, DRV_MODE, pct ? DRV_MODE_RTP : DRV_MODE_STBY);
}

// ---------------------------------------------------------------- battery, power

static bool adc_init(void)
{
    const adc_oneshot_unit_init_cfg_t uc = {.unit_id = BAT_ADC_UNIT};
    const adc_oneshot_chan_cfg_t cc = {.atten = ADC_ATTEN_DB_0, .bitwidth = ADC_BITWIDTH_DEFAULT};
    return adc_oneshot_new_unit(&uc, &s.adc) == ESP_OK &&
           adc_oneshot_config_channel(s.adc, BAT_ADC_CHAN, &cc) == ESP_OK &&
           adc_s31_init(&s.adc_cal, s.adc, BAT_ADC_CHAN) == ESP_OK;
}

// the supply in mV (the divider 15k + 10k), or a value under 0 (no reading)
static float supply_mv(void)
{
    return 2.5f * adc_s31_mv(&s.adc_cal, s.adc, BAT_ADC_CHAN, 32);
}

// what the battery part learned (bat_rail.h), in the settings
static const struct {
    const char *key;
    size_t at;
    int def, step;  // (step: a smaller change waits, so the flash sees few writes)
} BAT_KEEP[] = {
        {"f318_full", offsetof(bat_rail_keep_t, full), BAT_RAIL_FULL_MV, 1},
        {"f318_empty", offsetof(bat_rail_keep_t, empty), BAT_RAIL_EMPTY_MV, 1},
        {"f318_spp", offsetof(bat_rail_keep_t, spp), BAT_RAIL_SPP, 1},
        {"f318_run", offsetof(bat_rail_keep_t, run), BAT_RUN_UNKNOWN, 1},
        {"f318_bat", offsetof(bat_rail_keep_t, pct), 50, 5},
        {"f318_chg", offsetof(bat_rail_keep_t, charged), 0, 30},
};

static int *bat_keep(bat_rail_keep_t *k, int i)
{
    return (int *)((char *)k + BAT_KEEP[i].at);
}

static void bat_save(void)
{
    for (int i = 0; i < (int)(sizeof BAT_KEEP / sizeof BAT_KEEP[0]); i++) {
        const int v = *bat_keep(&s.bat.k, i);
        int *old = bat_keep(&s.bat_kept, i);
        if (abs(v - *old) >= BAT_KEEP[i].step || (old == &s.bat_kept.pct && v == 100 && *old != 100)) {
            ESP_LOGI(TAG, "battery: %s %d -> %d", BAT_KEEP[i].key, *old, v);
            *old = v;
            store_set(BAT_KEEP[i].key, (uint32_t)v);
        }
    }
}

int board_battery(bool *charging, int *mv)
{
    if (!s.adc_tried) {
        s.adc_tried = true;
        for (int i = 0; i < (int)(sizeof BAT_KEEP / sizeof BAT_KEEP[0]); i++) {
            *bat_keep(&s.bat_kept, i) = (int)store_get(BAT_KEEP[i].key, (uint32_t)BAT_KEEP[i].def);
        }
        s.bat.k = s.bat_kept;
        if (!adc_init()) {
            ESP_LOGW(TAG, "battery ADC not available");
            s.adc = NULL;
        }
    }
    const int64_t now = esp_timer_get_time();
    if (s.adc && (s.bat.at == 0 || now - s.bat.at > 2000000)) {
        const float v = supply_mv();
        if (v > 0) {
            bat_rail_sample(&s.bat, v, usb_serial_jtag_is_connected(), esp_reset_reason() == ESP_RST_POWERON, now);
            bat_save();
        }
    }
    const bool none = s.bat.raw < 2500 || s.bat.k.run == BAT_RUN_NONE;  // (no reading, or no battery in the knob)
    if (mv) {
        *mv = (int)bat_rail_mv(&s.bat, s.bat.raw);
    }
    if (charging) {
        *charging = !none && s.bat.usb && s.bat.pct < 100;
    }
    return none ? -1 : (int)s.bat.pct;
}

int board_ext_power(void)
{
    board_battery(NULL, NULL);  // (a new sample when it is due)
    return s.bat.raw < 2500 ? -1 : s.bat.usb;
}

bool board_usb_power_out(bool on)
{
    (void)on;
    return false;
}

// No power latch: the deep sleep. The knob wakes the board (its pins are pins of the LP domain; the key is not).
void board_power_off(void)
{
    ESP_LOGI(TAG, "power off: deep sleep, the knob wakes the board");
    board_haptic(0);
    if (s.ring) {
        led_strip_clear(s.ring);
    }
    backlight_set(0);
    lcd_job(JOB_SLEEP);
    xSemaphoreTake(s.idle, portMAX_DELAY);  // (no frame after this)
    gpio_set_level(PIN_PA, 0);
    ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
    gpio_hold_en(PIN_LCD_BL);
    ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(1ULL << PIN_KNOB_L | 1ULL << PIN_KNOB_R, ESP_EXT1_WAKEUP_ANY_LOW));
    esp_deep_sleep_start();
}

// ---------------------------------------------------------------- the microSD card

esp_err_t board_sd_card_mount(const esp_vfs_fat_mount_config_t *mc, sdmmc_card_t **card)
{
    return board_sd_mount_sdmmc_4bit(GPIO_NUM_24, GPIO_NUM_25,
                                     (const int[]){GPIO_NUM_20, GPIO_NUM_21, GPIO_NUM_22, GPIO_NUM_23}, mc, card);
}

// ---------------------------------------------------------------- init

// The lines of the I2S are next to the I2C lines of the codec. At the usual drive strength, the edges of the bit clock
// disturb the I2C: 46 of 1500 writes had no answer while the sound was on. At the weakest one, none.
static void i2s_quiet(void)
{
    static const gpio_num_t OUT[] = {BOARD_I2S_BCLK, BOARD_I2S_WS, BOARD_I2S_DOUT};
    for (int i = 0; i < 3; i++) {
        gpio_set_drive_capability(OUT[i], GPIO_DRIVE_CAP_0);  // (audio.c sets up the pins later, and this stays)
    }
}

void board_init(void)
{
    board_sd_init();
    const gpio_config_t pa = {.pin_bit_mask = 1ULL << PIN_PA, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&pa));
    gpio_set_level(PIN_PA, 0);  // (off until the codec runs: board_codec_runs())
    const esp_err_t e = gpio_install_isr_service(0);
    ESP_ERROR_CHECK(e == ESP_ERR_INVALID_STATE ? ESP_OK : e);
    i2s_quiet();
    i2c_init();
    haptic_init();
    tp_init();
    ring_init();
    knob_init();
    lcd_init();
    ESP_LOGI(TAG, "Guition JC3636F318: round screen 360 x 360 (the frames scaled by the PPA), %d MHz",
             CONFIG_TFN_LCD_PCLK_MHZ);
}

// A RESTART (esp_restart(), and the one after a panic; the linker option is in main/CMakeLists.txt). ESP-IDF 6.1 resets
// only the two cores of this chip: its esp_system_reset_modules_on_exit() for the S31 is not written yet. So the DMA of
// the WiFi and the Bluetooth can still write into the RAM while the next firmware starts. One start then stopped with an
// abort because a local variable of ESP-IDF had a wrong value (the number of cores, a constant 2), and the bootloader
// went back to the firmware before the update. This function resets the whole digital part of the chip in its place, as
// esp_restart_noos_dig() does on the ESP32. The LP domain stays: the note of the last crash is there.
void IRAM_ATTR __attribute__((noreturn)) __wrap_esp_restart_noos(void)
{
    rv_utils_intr_global_disable();
    // (the RTC watchdog resets the chip when this restart hangs; the bootloader stops it)
    wdt_hal_context_t w;
    wdt_hal_init(&w, WDT_RWDT, 0, false);
    const uint32_t second = rtc_clk_slow_freq_get_hz();
    wdt_hal_write_protect_disable(&w);
    wdt_hal_config_stage(&w, WDT_STAGE0, second, WDT_STAGE_ACTION_RESET_SYSTEM);
    wdt_hal_config_stage(&w, WDT_STAGE1, second, WDT_STAGE_ACTION_RESET_RTC);
    wdt_hal_set_flashboot_en(&w, true);
    wdt_hal_enable(&w);
    wdt_hal_write_protect_enable(&w);
    const int other = !esp_cpu_get_core_id();
    esp_cpu_stall(other);
    rtc_clk_cpu_set_to_default_config();  // (the crystal: the reset stops the PLL)
    esp_cpu_unstall(other);               // (the stall is in the LP domain: it would stay after the reset)
    esp_rom_software_reset_system();
    while (true) {
    }
}

#endif  // CONFIG_TFN_TARGET_F318
