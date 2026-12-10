// Step 1: I2S slave output test.
// Bluetooth is disabled; a 500 Hz sine at 75% full scale is sent to I2S.
// BCLK/LRCLK come from the external clock generator (32-bit slots, 64*fs BCLK),
// so the ESP32 runs as I2S slave and the external LRCLK paces i2s_write().
// The serial log reports the measured LRCLK rate, as a check that the
// external clocks reach the ESP32.
//
// Diagnostics (for "clocks present, DATA stays low"):
//  - at boot, GPIO26 toggles as a plain GPIO at 1 kHz for 2 s (pin path test)
//  - after I2S setup, the I2S and GPIO matrix registers are dumped to serial
//  - SLOT_BITS switches between 32-bit and 16-bit slots for an A/B test

#include <Arduino.h>
#include <driver/i2s.h>
#include <math.h>
#include <type_traits>
#include <soc/i2s_struct.h>
#include <soc/gpio_struct.h>
#include <soc/gpio_sig_map.h>
#include <soc/io_mux_reg.h>

// --- Bluetooth path, disabled for this test ---
// #include "AudioTools.h"
// #include "BluetoothA2DPSink.h"
//
// I2SStream out;
// ResampleStream resample(out);
// BluetoothA2DPSink a2dp_sink(resample);

static constexpr i2s_port_t I2S_PORT = I2S_NUM_0;
static constexpr int PIN_BCK = 14;
static constexpr int PIN_WS = 25;
static constexpr int PIN_DATA = 26;

// Slot width the ESP32 is configured for. The clock generator delivers 32-bit
// slots; 16 is only for an A/B test (data then fills the first half of each
// slot, which is wrong but shows up on a scope).
#define SLOT_BITS 32

// Actual rate of the external clock (used for the sine table).
static constexpr int SAMPLE_RATE = 48000;

// Rate handed to the I2S driver. In slave mode it does not set any output
// clock; IDF 4.4 only uses it to derive the internal module clock:
//   mclk = rate * 64 * bits_per_sample, divided down from 160 MHz.
// At 48000 * 64 * 32 = 98.3 MHz the divider would be < 2, which the ESP32
// cannot do. Both settings below give 49.2 MHz (divider 3.25), well above the
// required 8 * BCLK = 24.6 MHz.
static constexpr int I2S_DRIVER_RATE = (SLOT_BITS == 32) ? 24000 : 48000;
static constexpr float TONE_HZ = 500.0f;
static constexpr float AMPLITUDE = 0.75f;

// 48000 / 500 = 96 samples: one period fits the table exactly, so looping it
// is phase-continuous.
static constexpr int PERIOD_FRAMES = SAMPLE_RATE / (int)TONE_HZ;
static_assert(SAMPLE_RATE % (int)TONE_HZ == 0, "tone must divide sample rate");

using sample_t = std::conditional<SLOT_BITS == 32, int32_t, int16_t>::type;
static sample_t sine_block[PERIOD_FRAMES * 2];  // interleaved L, R

static uint64_t frames_total = 0;
static uint32_t t_start_ms = 0;

static void fill_sine_table() {
    const double full_scale = (SLOT_BITS == 32) ? 2147483647.0 : 32767.0;
    for (int i = 0; i < PERIOD_FRAMES; i++) {
        double s = AMPLITUDE * sin(2.0 * M_PI * i / PERIOD_FRAMES);
        sample_t v = (sample_t)lround(s * full_scale);
        sine_block[2 * i] = v;      // left
        sine_block[2 * i + 1] = v;  // right
    }
}

// Toggle the data pin as a plain GPIO: checks the path from pin to probe,
// independently of the I2S peripheral.
static void data_pin_toggle_test() {
    Serial.printf("pin test: GPIO%d toggles at 1 kHz for 2 s\n", PIN_DATA);
    pinMode(PIN_DATA, OUTPUT);
    for (int i = 0; i < 2000; i++) {
        digitalWrite(PIN_DATA, HIGH);
        delayMicroseconds(500);
        digitalWrite(PIN_DATA, LOW);
        delayMicroseconds(500);
    }
    Serial.println("pin test done");
}

static void dump_registers() {
    i2s_dev_t &d = I2S0;
    Serial.println("--- I2S0 registers ---");
    Serial.printf("conf: tx_start=%u tx_reset=%u tx_slave_mod=%u tx_msb_shift=%u "
                  "tx_right_first=%u tx_mono=%u tx_short_sync=%u tx_msb_right=%u\n",
                  d.conf.tx_start, d.conf.tx_reset, d.conf.tx_slave_mod,
                  d.conf.tx_msb_shift, d.conf.tx_right_first, d.conf.tx_mono,
                  d.conf.tx_short_sync, d.conf.tx_msb_right);
    Serial.printf("clkm_conf: div_num=%u b=%u a=%u clk_en=%u clka_en=%u\n",
                  d.clkm_conf.clkm_div_num, d.clkm_conf.clkm_div_b,
                  d.clkm_conf.clkm_div_a, d.clkm_conf.clk_en,
                  d.clkm_conf.clka_en);
    Serial.printf("sample_rate_conf: tx_bck_div_num=%u tx_bits_mod=%u\n",
                  d.sample_rate_conf.tx_bck_div_num,
                  d.sample_rate_conf.tx_bits_mod);
    Serial.printf("fifo_conf: tx_fifo_mod=%u force_en=%u  conf_chan: tx_chan_mod=%u\n",
                  d.fifo_conf.tx_fifo_mod, d.fifo_conf.tx_fifo_mod_force_en,
                  d.conf_chan.tx_chan_mod);
    Serial.printf("conf2: lcd_en=%u camera_en=%u  pdm_conf: 0x%08x\n",
                  d.conf2.lcd_en, d.conf2.camera_en, d.pdm_conf.val);

    Serial.println("--- GPIO matrix ---");
    Serial.printf("GPIO%d out_sel=%u (I2S0 data out = %d) inv=%u oen_sel=%u enable=%u\n",
                  PIN_DATA, GPIO.func_out_sel_cfg[PIN_DATA].func_sel,
                  I2S0O_DATA_OUT23_IDX, GPIO.func_out_sel_cfg[PIN_DATA].inv_sel,
                  GPIO.func_out_sel_cfg[PIN_DATA].oen_sel,
                  (unsigned)((GPIO.enable >> PIN_DATA) & 1));
    Serial.printf("GPIO%d IO_MUX: 0x%08x (MCU_SEL=%u, 2 = GPIO matrix)\n",
                  PIN_DATA, READ_PERI_REG(GPIO_PIN_MUX_REG[PIN_DATA]),
                  (unsigned)((READ_PERI_REG(GPIO_PIN_MUX_REG[PIN_DATA]) >> MCU_SEL_S) & MCU_SEL_V));
    Serial.printf("I2S0 BCK in  <- GPIO%u (want %d)\n",
                  GPIO.func_in_sel_cfg[I2S0O_BCK_IN_IDX].func_sel, PIN_BCK);
    Serial.printf("I2S0 WS in   <- GPIO%u (want %d)\n",
                  GPIO.func_in_sel_cfg[I2S0O_WS_IN_IDX].func_sel, PIN_WS);
    Serial.println("----------------------");
}

static bool i2s_setup() {
    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_TX);
    cfg.sample_rate = I2S_DRIVER_RATE;
    cfg.bits_per_sample = (i2s_bits_per_sample_t)SLOT_BITS;
    cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;  // Philips, 1-BCLK delay
    cfg.intr_alloc_flags = 0;
    cfg.dma_buf_count = 4;
    cfg.dma_buf_len = 240;  // frames per DMA buffer (5 ms at 48 kHz)
    cfg.use_apll = false;   // irrelevant in slave mode
    cfg.tx_desc_auto_clear = true;  // send zeros on underrun instead of repeating old data
    cfg.fixed_mclk = 0;
    cfg.mclk_multiple = I2S_MCLK_MULTIPLE_DEFAULT;
    cfg.bits_per_chan = I2S_BITS_PER_CHAN_DEFAULT;

    esp_err_t err = i2s_driver_install(I2S_PORT, &cfg, 0, nullptr);
    if (err != ESP_OK) {
        Serial.printf("i2s_driver_install failed: %s\n", esp_err_to_name(err));
        return false;
    }

    i2s_pin_config_t pins = {};
    pins.mck_io_num = I2S_PIN_NO_CHANGE;
    pins.bck_io_num = PIN_BCK;
    pins.ws_io_num = PIN_WS;
    pins.data_out_num = PIN_DATA;
    pins.data_in_num = I2S_PIN_NO_CHANGE;

    err = i2s_set_pin(I2S_PORT, &pins);
    if (err != ESP_OK) {
        Serial.printf("i2s_set_pin failed: %s\n", esp_err_to_name(err));
        return false;
    }
    return true;
}

void setup() {
    Serial.begin(115200);
    Serial.printf("ubertooth: I2S slave sine test, %d-bit slots\n", SLOT_BITS);

    data_pin_toggle_test();

    fill_sine_table();
    if (!i2s_setup()) {
        Serial.println("I2S setup failed, halting");
        while (true) delay(1000);
    }
    dump_registers();

    // --- Bluetooth path, disabled for this test ---
    // a2dp_sink.start("Uberamp1");

    t_start_ms = millis();
}

void loop() {
    static uint32_t last_report_ms = millis();
    static uint64_t last_report_frames = 0;
    static int reports = 0;

    // Blocks until the DMA has room, so the external LRCLK paces this loop.
    // The timeout keeps the loop (and the log) alive when no clock is present.
    size_t written = 0;
    i2s_write(I2S_PORT, sine_block, sizeof(sine_block), &written, pdMS_TO_TICKS(100));
    if (written != sizeof(sine_block)) {
        // Partial write: only happens when the clock stops mid-block.
        // Finish the block so the sine stays phase-continuous.
        size_t rest = 0;
        i2s_write(I2S_PORT, (const uint8_t *)sine_block + written,
                  sizeof(sine_block) - written, &rest, portMAX_DELAY);
        written += rest;
    }
    frames_total += written / (2 * sizeof(sample_t));

    uint32_t now = millis();
    if (now - last_report_ms >= 1000) {
        uint32_t dt = now - last_report_ms;
        uint64_t df = frames_total - last_report_frames;
        double rate_now = df * 1000.0 / dt;
        double rate_avg = (now > t_start_ms)
            ? frames_total * 1000.0 / (now - t_start_ms) : 0.0;
        if (df == 0) {
            Serial.println("no I2S clock: check BCLK/LRCLK wiring");
        } else {
            Serial.printf("LRCLK ~%.0f Hz (1 s), %.1f Hz (avg since boot)\n",
                          rate_now, rate_avg);
        }
        // Second dump while streaming, in case the driver changes state later.
        if (++reports == 3) dump_registers();
        last_report_ms = now;
        last_report_frames = frames_total;
    }
}
