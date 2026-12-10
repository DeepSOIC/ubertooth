// Step 1: I2S slave output test.
// Bluetooth is disabled; a 500 Hz sine at 75% full scale is sent to I2S.
// BCLK/LRCLK come from the external clock generator (32-bit slots, 64*fs BCLK),
// so the ESP32 runs as I2S slave and the external LRCLK paces i2s_write().
// The serial log reports the measured LRCLK rate, as a check that the
// external clocks reach the ESP32.

#include <Arduino.h>
#include <driver/i2s.h>
#include <math.h>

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

// Rate handed to the I2S driver. In slave mode it does not set any output
// clock; IDF 4.4 only uses it to derive the internal module clock:
//   mclk = rate * 64 * bits_per_sample, divided down from 160 MHz.
// At 48000 * 64 * 32 = 98.3 MHz the divider would be < 2, which the ESP32
// cannot do, and TX stays silent. 24000 gives 49.2 MHz (divider 3.25), still
// well above the required 8 * BCLK = 24.6 MHz.
static constexpr int I2S_DRIVER_RATE = 24000;
static constexpr float TONE_HZ = 500.0f;
static constexpr float AMPLITUDE = 0.75f;

// 48000 / 500 = 96 samples: one period fits the table exactly, so looping it
// is phase-continuous.
static constexpr int PERIOD_FRAMES = SAMPLE_RATE / (int)TONE_HZ;
static_assert(SAMPLE_RATE % (int)TONE_HZ == 0, "tone must divide sample rate");

static int32_t sine_block[PERIOD_FRAMES * 2];  // interleaved L, R

static uint64_t frames_total = 0;
static uint32_t t_start_ms = 0;

static void fill_sine_table() {
    for (int i = 0; i < PERIOD_FRAMES; i++) {
        double s = AMPLITUDE * sin(2.0 * M_PI * i / PERIOD_FRAMES);
        int32_t v = (int32_t)lround(s * 2147483647.0);
        sine_block[2 * i] = v;      // left
        sine_block[2 * i + 1] = v;  // right
    }
}

static bool i2s_setup() {
    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_TX);
    cfg.sample_rate = I2S_DRIVER_RATE;
    cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;  // 32-bit slots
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
    Serial.printf("I2S driver clock: %.0f Hz nominal\n", i2s_get_clk(I2S_PORT));

    i2s_pin_config_t pins = {};
    pins.mck_io_num = I2S_PIN_NO_CHANGE;
    pins.bck_io_num = PIN_BCK;
    pins.ws_io_num = PIN_WS;
    pins.data_out_num = PIN_DATA;
    pins.data_in_num = I2S_PIN_NO_CHANGE;

    if (i2s_set_pin(I2S_PORT, &pins) != ESP_OK) {
        Serial.println("i2s_set_pin failed");
        return false;
    }
    return true;
}

void setup() {
    Serial.begin(115200);
    Serial.println("ubertooth: I2S slave sine test");

    fill_sine_table();
    if (!i2s_setup()) {
        Serial.println("I2S setup failed, halting");
        while (true) delay(1000);
    }

    // --- Bluetooth path, disabled for this test ---
    // a2dp_sink.start("Uberamp1");

    t_start_ms = millis();
}

void loop() {
    static uint32_t last_report_ms = millis();
    static uint64_t last_report_frames = 0;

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
    frames_total += written / (2 * sizeof(int32_t));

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
        last_report_ms = now;
        last_report_frames = frames_total;
    }
}
