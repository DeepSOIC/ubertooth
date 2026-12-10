// Minimal ESP32 I2S slave output example: 500 Hz sine, 75% full scale.
//
// BCLK and LRCLK come from an external clock generator (48 kHz, 32-bit slots,
// BCLK = 64 * fs = 3.072 MHz). The ESP32 runs as I2S slave, so the external
// LRCLK paces i2s_write().
// The receiving ADAU1701 serial input is set to left-justified.

#include <Arduino.h>
#include <driver/i2s.h>
#include <math.h>
#include <soc/i2s_struct.h>

static constexpr i2s_port_t I2S_PORT = I2S_NUM_0;
static constexpr int PIN_BCK = 14;
static constexpr int PIN_WS = 25;
static constexpr int PIN_DATA = 26;

static constexpr int SAMPLE_RATE = 48000;  // rate of the external LRCLK
static constexpr int TONE_HZ = 500;
static constexpr double AMPLITUDE = 0.75;

// 48000 / 500 = 96 samples: one period fits exactly, so looping is seamless.
static constexpr int PERIOD_FRAMES = SAMPLE_RATE / TONE_HZ;
static_assert(SAMPLE_RATE % TONE_HZ == 0, "tone must divide sample rate");

static int32_t sine[PERIOD_FRAMES * 2];  // interleaved L, R

static void i2s_setup() {
    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_TX);
    // In slave mode this rate sets no output clock; IDF 4.4 only derives the
    // internal module clock from it (rate * 64 * bits). 48000 would need a
    // divider below 2, so a lower nominal value is used.
    cfg.sample_rate = 24000;
    cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
    cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.dma_buf_count = 4;
    cfg.dma_buf_len = 240;
    cfg.tx_desc_auto_clear = true;  // send zeros on underrun
    i2s_driver_install(I2S_PORT, &cfg, 0, nullptr);

    i2s_pin_config_t pins = {};
    pins.mck_io_num = I2S_PIN_NO_CHANGE;
    pins.bck_io_num = PIN_BCK;
    pins.ws_io_num = PIN_WS;
    pins.data_out_num = PIN_DATA;
    pins.data_in_num = I2S_PIN_NO_CHANGE;
    i2s_set_pin(I2S_PORT, &pins);

    // ESP32 slave TX only shifts data out if its internal bit clock
    // (module clock / tx_bck_div_num) is faster than the external BCLK;
    // otherwise DATA stays low. The driver sets 1.536 MHz here, below the
    // external 3.072 MHz. Use 160 MHz / 2 = 80 MHz and 80 / 8 = 10 MHz.
    i2s_stop(I2S_PORT);
    I2S0.clkm_conf.clkm_div_num = 2;
    I2S0.clkm_conf.clkm_div_b = 0;
    I2S0.clkm_conf.clkm_div_a = 1;
    I2S0.sample_rate_conf.tx_bck_div_num = 8;
    i2s_start(I2S_PORT);
}

void setup() {
    for (int i = 0; i < PERIOD_FRAMES; i++) {
        double s = AMPLITUDE * sin(2.0 * M_PI * i / PERIOD_FRAMES);
        sine[2 * i] = sine[2 * i + 1] = (int32_t)lround(s * 2147483647.0);
    }
    i2s_setup();
}

void loop() {
    size_t written;
    i2s_write(I2S_PORT, sine, sizeof(sine), &written, portMAX_DELAY);
}
