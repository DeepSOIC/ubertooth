// Step 1: I2S slave output test.
// Bluetooth is disabled; a 500 Hz sine at 75% full scale is sent to I2S.
// BCLK/LRCLK come from the external clock generator (32-bit slots, 64*fs BCLK),
// so the ESP32 runs as I2S slave and the external LRCLK paces i2s_write().
// The serial log reports the measured LRCLK rate, as a check that the
// external clocks reach the ESP32.
//
// The ESP32 slave TX needs an internal bit clock faster than the external
// BCLK, or DATA stays low: see apply_slave_clock_fix().
//
// Diagnostics:
//  - at boot, GPIO26 toggles as a plain GPIO at 1 kHz for 2 s (pin path test)
//  - I2S and GPIO matrix registers are dumped after every (re)configuration
//  - serial commands change slot width, driver rate and clock dividers live;
//    type "h" + Enter for the list

#include <Arduino.h>
#include <driver/i2s.h>
#include <math.h>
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

// Actual rate of the external clock (used for the sine table).
static constexpr int SAMPLE_RATE = 48000;
static constexpr float TONE_HZ = 500.0f;
static constexpr float AMPLITUDE = 0.75f;

// 48000 / 500 = 96 samples: one period fits the table exactly, so looping it
// is phase-continuous.
static constexpr int PERIOD_FRAMES = SAMPLE_RATE / (int)TONE_HZ;
static_assert(SAMPLE_RATE % (int)TONE_HZ == 0, "tone must divide sample rate");

static int32_t sine32[PERIOD_FRAMES * 2];  // interleaved L, R
static int16_t sine16[PERIOD_FRAMES * 2];

// Slot width the ESP32 is configured for. The clock generator delivers 32-bit
// slots; 16 is for A/B testing (data then fills the first half of each slot).
static int slot_bits = 32;

// Rate handed to the I2S driver. In slave mode it does not set any output
// clock; IDF 4.4 only uses it to derive the internal module clock:
//   mclk = rate * 64 * bits_per_sample, divided down from 160 MHz.
// 48000 * 64 * 32 = 98.3 MHz would need a divider < 2. The defaults give
// 49.2 MHz (divider 3.25) for both slot widths.
static int default_driver_rate(int bits) { return bits == 32 ? 24000 : 48000; }
static int driver_rate = 24000;

// Slave-mode clock fix, applied after every driver install.
// Measured on this board: the ESP32 only shifts data out in slave TX mode if
// its *internal* bit clock (module clock / tx_bck_div_num) is faster than the
// external BCLK (3.072 MHz here). The IDF 4.4 driver derives the internal BCK
// from the nominal sample rate, which gives 1.536 MHz, and DATA stays low.
// Module clock 160/2 = 80 MHz, BCK div 8 -> internal BCK 10 MHz (> 3x BCLK).
static constexpr unsigned SLAVE_CLKM_DIV = 2;
static constexpr unsigned SLAVE_BCK_DIV = 8;

static uint64_t frames_total = 0;
static uint32_t t_start_ms = 0;

static void fill_sine_tables() {
    for (int i = 0; i < PERIOD_FRAMES; i++) {
        double s = AMPLITUDE * sin(2.0 * M_PI * i / PERIOD_FRAMES);
        sine32[2 * i] = sine32[2 * i + 1] = (int32_t)lround(s * 2147483647.0);
        sine16[2 * i] = sine16[2 * i + 1] = (int16_t)lround(s * 32767.0);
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
    uint32_t n = d.clkm_conf.clkm_div_num, b = d.clkm_conf.clkm_div_b,
             a = d.clkm_conf.clkm_div_a;
    double div = n + (a ? (double)b / a : 0.0);
    double mclk = 160e6 / div;
    Serial.println("--- I2S0 registers ---");
    Serial.printf("slot_bits=%d driver_rate=%d\n", slot_bits, driver_rate);
    Serial.printf("conf: tx_start=%u tx_reset=%u tx_slave_mod=%u tx_msb_shift=%u "
                  "tx_right_first=%u tx_mono=%u tx_short_sync=%u tx_msb_right=%u\n",
                  d.conf.tx_start, d.conf.tx_reset, d.conf.tx_slave_mod,
                  d.conf.tx_msb_shift, d.conf.tx_right_first, d.conf.tx_mono,
                  d.conf.tx_short_sync, d.conf.tx_msb_right);
    Serial.printf("clkm_conf: div_num=%u b=%u a=%u clk_en=%u clka_en=%u "
                  "-> module clock %.2f MHz (%.1f x 3.072 MHz BCLK)\n",
                  n, b, a, d.clkm_conf.clk_en, d.clkm_conf.clka_en,
                  mclk / 1e6, mclk / 3.072e6);
    Serial.printf("sample_rate_conf: tx_bck_div_num=%u -> internal BCK %.3f MHz, "
                  "tx_bits_mod=%u\n",
                  d.sample_rate_conf.tx_bck_div_num,
                  mclk / d.sample_rate_conf.tx_bck_div_num / 1e6,
                  d.sample_rate_conf.tx_bits_mod);
    Serial.printf("fifo_conf: tx_fifo_mod=%u force_en=%u  conf_chan: tx_chan_mod=%u\n",
                  d.fifo_conf.tx_fifo_mod, d.fifo_conf.tx_fifo_mod_force_en,
                  d.conf_chan.tx_chan_mod);
    Serial.printf("conf2: lcd_en=%u camera_en=%u  pdm_conf: 0x%08x\n",
                  d.conf2.lcd_en, d.conf2.camera_en, d.pdm_conf.val);
    Serial.printf("GPIO%d out_sel=%u (I2S0 data out = %d) enable=%u  "
                  "BCK in <- GPIO%u, WS in <- GPIO%u\n",
                  PIN_DATA, GPIO.func_out_sel_cfg[PIN_DATA].func_sel,
                  I2S0O_DATA_OUT23_IDX, (unsigned)((GPIO.enable >> PIN_DATA) & 1),
                  GPIO.func_in_sel_cfg[I2S0O_BCK_IN_IDX].func_sel,
                  GPIO.func_in_sel_cfg[I2S0O_WS_IN_IDX].func_sel);
    Serial.println("----------------------");
}

static void apply_slave_clock_fix() {
    i2s_stop(I2S_PORT);
    I2S0.clkm_conf.clkm_div_num = SLAVE_CLKM_DIV;
    I2S0.clkm_conf.clkm_div_b = 0;
    I2S0.clkm_conf.clkm_div_a = 1;
    I2S0.sample_rate_conf.tx_bck_div_num = SLAVE_BCK_DIV;
    i2s_start(I2S_PORT);
}

static bool i2s_setup() {
    i2s_driver_uninstall(I2S_PORT);  // harmless if not installed

    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_TX);
    cfg.sample_rate = driver_rate;
    cfg.bits_per_sample = (i2s_bits_per_sample_t)slot_bits;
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

    apply_slave_clock_fix();
    dump_registers();
    return true;
}

// Register tweaks are applied with TX stopped, then TX is restarted.
static void set_bck_div(unsigned v) {
    if (v < 2 || v > 63) { Serial.println("bck div must be 2..63"); return; }
    i2s_stop(I2S_PORT);
    I2S0.sample_rate_conf.tx_bck_div_num = v;
    i2s_start(I2S_PORT);
    dump_registers();
}

static void set_clkm_div(unsigned v) {
    if (v < 2 || v > 255) { Serial.println("clkm div must be 2..255"); return; }
    i2s_stop(I2S_PORT);
    I2S0.clkm_conf.clkm_div_num = v;
    I2S0.clkm_conf.clkm_div_b = 0;
    I2S0.clkm_conf.clkm_div_a = 1;
    i2s_start(I2S_PORT);
    dump_registers();
}

static void print_help() {
    Serial.println("commands (type, then Enter):");
    Serial.println("  s16 / s32   reinstall driver with 16- or 32-bit slots (default rate)");
    Serial.println("  r<rate>     reinstall driver with this nominal rate, e.g. r48000");
    Serial.println("  b<n>        set tx_bck_div_num (2..63) live");
    Serial.println("  c<n>        set module clock divider to integer n (2..255) live");
    Serial.println("  d           dump registers");
}

static void handle_command(const char *cmd) {
    unsigned v = (unsigned)atoi(cmd + 1);
    switch (cmd[0]) {
        case 's':
            if (v != 16 && v != 32) { Serial.println("use s16 or s32"); return; }
            slot_bits = v;
            driver_rate = default_driver_rate(slot_bits);
            i2s_setup();
            break;
        case 'r':
            if (v < 8000 || v > 192000) { Serial.println("rate 8000..192000"); return; }
            driver_rate = v;
            i2s_setup();
            break;
        case 'b': set_bck_div(v); break;
        case 'c': set_clkm_div(v); break;
        case 'd': dump_registers(); break;
        default: print_help(); break;
    }
}

static void poll_serial() {
    static char buf[16];
    static int len = 0;
    while (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (len > 0) {
                buf[len] = 0;
                Serial.println();
                handle_command(buf);
                len = 0;
            }
        } else if (len < (int)sizeof(buf) - 1) {
            buf[len++] = ch;
            Serial.write(ch);  // echo
        }
    }
}

void setup() {
    Serial.begin(115200);
    Serial.println("ubertooth: I2S slave sine test");

    data_pin_toggle_test();

    fill_sine_tables();
    driver_rate = default_driver_rate(slot_bits);
    if (!i2s_setup()) {
        Serial.println("I2S setup failed, halting");
        while (true) delay(1000);
    }
    print_help();

    // --- Bluetooth path, disabled for this test ---
    // a2dp_sink.start("Uberamp1");

    t_start_ms = millis();
}

void loop() {
    static uint32_t last_report_ms = millis();
    static uint64_t last_report_frames = 0;

    poll_serial();

    const void *block = slot_bits == 32 ? (const void *)sine32 : (const void *)sine16;
    size_t block_bytes = slot_bits == 32 ? sizeof(sine32) : sizeof(sine16);
    size_t frame_bytes = 2 * (slot_bits / 8);

    // Blocks until the DMA has room, so the external LRCLK paces this loop.
    // The timeout keeps the loop (and the log) alive when no clock is present.
    size_t written = 0;
    i2s_write(I2S_PORT, block, block_bytes, &written, pdMS_TO_TICKS(100));
    if (written > 0 && written != block_bytes) {
        // Partial write: the clock stopped mid-block. Finish the block so the
        // sine stays phase-continuous.
        size_t rest = 0;
        i2s_write(I2S_PORT, (const uint8_t *)block + written,
                  block_bytes - written, &rest, pdMS_TO_TICKS(1000));
        written += rest;
    }
    frames_total += written / frame_bytes;

    uint32_t now = millis();
    if (now - last_report_ms >= 1000) {
        uint32_t dt = now - last_report_ms;
        uint64_t df = frames_total - last_report_frames;
        if (df == 0) {
            Serial.println("no I2S clock: check BCLK/LRCLK wiring");
        } else {
            Serial.printf("LRCLK ~%.0f Hz\n", df * 1000.0 / dt);
        }
        last_report_ms = now;
        last_report_frames = frames_total;
    }
}
