// Bluetooth A2DP sink -> ring buffer -> rate-servoed linear resampler -> I2S slave.
//
// BCLK and LRCLK come from an external clock generator (48 kHz, 32-bit slots,
// BCLK = 64 * fs = 3.072 MHz). The ESP32 runs as I2S slave, so the external
// LRCLK paces i2s_write() and therefore the whole output side.
// The receiving ADAU1701 serial input is set to left-justified.
//
// Bluetooth PCM (16-bit stereo, usually 44.1 kHz) is written into a ring buffer
// from the BT stack callback. The output side reads it with a fractional
// playhead that advances by fs_in / fs_out * (1 + corr) per output frame and
// interpolates with a polyphase windowed-sinc FIR (linear and nearest-sample
// modes are selectable over serial for A/B comparison). corr is driven by a
// PI servo that keeps the buffer half full (see "Rate servo" below).
//
// LEDs (active high): IO13 = buffer low / underrun, IO27 = buffer high / overrun.
// Pairing button (IO19), Bluetooth status LED (IO18), takeover: see bt_ui.cpp.

#include <Arduino.h>
#include <atomic>
#include <driver/i2s.h>
#include <esp_heap_caps.h>
#include <soc/i2s_struct.h>

#include "BluetoothA2DPSink.h"
#include "bt_ui.h"
#include "fir_table.h"

// ---------------------------------------------------------------- pins / I2S

static constexpr i2s_port_t I2S_PORT = I2S_NUM_0;
static constexpr int PIN_BCK = 14;
static constexpr int PIN_WS = 25;
static constexpr int PIN_DATA = 26;
static constexpr int PIN_LED_LOW = 13;   // buffer running empty
static constexpr int PIN_LED_HIGH = 27;  // buffer running full

static constexpr int FS_OUT = 48000;     // rate of the external LRCLK
static constexpr int OUT_BLOCK = 240;    // frames per i2s_write (5 ms)

static const char *BT_NAME = "Uberamp1";

// ---------------------------------------------------------------- tuning

static constexpr double BUF_SECONDS = 0.300;     // logical buffer length
static constexpr double TARGET_FRACTION = 0.5;   // servo setpoint: half full
static constexpr double DANGER_LOW = 0.2;        // below 60 ms: aggressive + LED
static constexpr double DANGER_HIGH = 0.8;       // above 240 ms: aggressive + LED

static constexpr double SERVO_TAU = 30.0;        // s, closed-loop time constant
static constexpr double FILL_AVG_TAU = 1.0;      // s, smoothing of the fill level
static constexpr double CORR_LIMIT = 300e-6;     // normal clamp of the rate correction
static constexpr double FAST_TAU = 2.0;          // s, extra gain in the danger zone
static constexpr double FAST_LIMIT = 5000e-6;    // clamp while in the danger zone
static constexpr uint32_t LED_HOLD_MS = 300;     // keep LED lit after a condition ends

// PI gains for a critically damped loop: s^2 + KP s + KI = (s + 1/tau)^2.
// Plant: d(fill error, seconds)/dt = (true rate offset) - corr.
static constexpr double KP = 2.0 / SERVO_TAU;
static constexpr double KI = 1.0 / (SERVO_TAU * SERVO_TAU);

// ---------------------------------------------------------------- ring buffer
//
// Single producer (BT stack task) / single consumer (loop task). The physical
// size is a power of two so 32-bit free-running frame counters can be masked
// straight into an index; it is larger than the 300 ms logical length (at
// 48 kHz, 300 ms = 14400 frames), which leaves headroom before the writer
// overtakes unread data.

static constexpr uint32_t RB_FRAMES = 16384;
static constexpr uint32_t RB_MASK = RB_FRAMES - 1;

static int16_t *rb;                       // interleaved L, R
static std::atomic<uint32_t> rb_wr{0};    // total frames written (wraps)
static std::atomic<uint32_t> fs_in{44100};
static std::atomic<bool> reset_req{true};

// Runs in the Bluetooth stack task.
static void bt_data(const uint8_t *data, uint32_t len) {
    uint32_t n = len / 4;
    if (n > RB_FRAMES) {  // never expected; keep the newest part
        data += (n - RB_FRAMES) * 4;
        n = RB_FRAMES;
    }
    uint32_t w = rb_wr.load(std::memory_order_relaxed);
    uint32_t i = w & RB_MASK;
    uint32_t first = min(n, RB_FRAMES - i);
    memcpy(rb + 2 * i, data, first * 4);
    memcpy(rb, data + first * 4, (n - first) * 4);
    rb_wr.store(w + n, std::memory_order_release);
}

static void bt_rate(uint16_t rate) {
    fs_in.store(rate);
    reset_req.store(true);
}

// The library's default output falls back to the legacy I2S driver and would
// call i2s_set_clk() on port 0 when the stream is configured, undoing the
// slave clock setup below. This output does nothing.
class NullOutput : public BluetoothA2DPOutput {
  public:
    bool begin() override { return true; }
    size_t write(const uint8_t *, size_t len) override { return len; }
    void end() override {}
    void set_sample_rate(int) override {}
    void set_output_active(bool) override {}
};

static NullOutput null_out;
static BtSink a2dp;

// ---------------------------------------------------------------- I2S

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
    cfg.dma_buf_len = OUT_BLOCK;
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

// ---------------------------------------------------------------- playback
//
// Playhead: 32.32 fixed point frame position. The integer part is in the same
// wrapping frame-count space as rb_wr.

static uint64_t pos;
static bool playing = false;

// Rate servo
//
// x = (smoothed fill - target) in seconds of input audio.
// corr = KP * x + integ, integ += KI * x * dt, both clamped to CORR_LIMIT.
// integ converges to the actual clock mismatch between the phone and the
// external LRCLK (beyond the nominal 44100/48000).
// In the danger zone an extra proportional term (1/FAST_TAU) acts on the part
// of the error beyond the zone edge, with the wider FAST_LIMIT clamp, and the
// integrator is frozen so a transient does not corrupt the rate estimate.
static double integ = 0;
static double fill_avg = 0;
static double corr = 0;

static uint32_t underruns = 0, overruns = 0;
static uint32_t led_low_until = 0, led_high_until = 0;

static int32_t out_buf[OUT_BLOCK * 2];

// ---------------------------------------------------------------- interpolators
//
// Each takes the 32.32 playhead and writes one stereo frame of left-justified
// 32-bit samples. Selected live over serial: n = nearest, l = linear, s = sinc.

enum class Interp { Nearest, Linear, Sinc };
static volatile Interp interp_mode = Interp::Sinc;

static constexpr int log2i(int v) { return v <= 1 ? 0 : 1 + log2i(v / 2); }
static constexpr int PHASE_BITS = log2i(FIR_PHASES);
static_assert((1 << PHASE_BITS) == FIR_PHASES, "FIR_PHASES must be a power of two");
static_assert(FIR_TAPS % 2 == 0, "FIR window must be even");

// Frames the interpolators read ahead of the playhead's integer part, plus one.
static constexpr int LOOKAHEAD = FIR_TAPS / 2 + 1;

static uint32_t stat_cycles = 0, stat_frames = 0, clips = 0;

static inline int32_t to_i32(float v) {
    v *= 65536.0f;  // 16-bit scale to left-justified 32-bit
    // 2147483520 is the largest float below 2^31.
    if (v > 2147483520.0f) { clips++; return INT32_MAX; }
    if (v < -2147483648.0f) { clips++; return INT32_MIN; }
    return (int32_t)v;
}

static inline void interp_nearest(uint64_t pos, int32_t *out) {
    uint32_t i = ((uint32_t)(pos >> 32) + ((uint32_t)pos >> 31)) & RB_MASK;
    out[0] = (int32_t)rb[2 * i] << 16;
    out[1] = (int32_t)rb[2 * i + 1] << 16;
}

static inline void interp_linear(uint64_t pos, int32_t *out) {
    uint32_t i = (uint32_t)(pos >> 32) & RB_MASK;
    uint32_t j = (i + 1) & RB_MASK;
    int64_t f = (uint32_t)pos >> 16;  // 16-bit fraction
    for (int ch = 0; ch < 2; ch++) {
        int32_t a = rb[2 * i + ch];
        int32_t b = rb[2 * j + ch];
        // Interpolated fraction lands in the low 16 bits.
        out[ch] = (int32_t)(((int64_t)a << 16) + (b - a) * f);
    }
}

// Windowed-sinc FIR (src/fir_table.h, generated by fir/make_header.py).
// The kernel position frac * FIR_PHASES is split into a table row p (top
// bits of the fraction) and a remainder d; each coefficient is interpolated
// linearly between rows p and p + 1. Taps m = 0..FIR_TAPS-1 apply to input
// frames n + FIR_TAPS/2 - m.
static inline void interp_sinc(uint64_t pos, int32_t *out) {
    const uint32_t n = (uint32_t)(pos >> 32);
    const uint32_t fr = (uint32_t)pos;
    const uint32_t p = fr >> (32 - PHASE_BITS);
    const float d = (float)(fr & (0xFFFFFFFFu >> PHASE_BITS)) *
                    (1.0f / (float)(1ull << (32 - PHASE_BITS)));
    const float *a = fir_table[p];
    const float *b = fir_table[p + 1];
    const uint32_t top = n + FIR_TAPS / 2;
    float acc_l = 0.0f, acc_r = 0.0f;
    for (int m = 0; m < FIR_TAPS; m++) {
        const float c = a[m] + d * (b[m] - a[m]);
        const uint32_t i = (top - m) & RB_MASK;
        acc_l += c * (float)rb[2 * i];
        acc_r += c * (float)rb[2 * i + 1];
    }
    out[0] = to_i32(acc_l);
    out[1] = to_i32(acc_r);
}

static void produce_block() {
    const double fs = fs_in.load();
    const double cap = BUF_SECONDS * fs;
    const double target = TARGET_FRACTION * cap;
    const double dt = (double)OUT_BLOCK / FS_OUT;
    const uint32_t now = millis();

    uint32_t w = rb_wr.load(std::memory_order_acquire);

    if (reset_req.exchange(false)) {
        playing = false;
        pos = (uint64_t)w << 32;
    }

    if (!playing) {
        // Wait until the buffer has filled up to the setpoint, then start
        // exactly at the target distance behind the write head.
        uint32_t avail = w - (uint32_t)(pos >> 32);
        if (avail > RB_FRAMES) {  // stale playhead; restart from write head
            pos = (uint64_t)w << 32;
        } else if (avail >= (uint32_t)target) {
            pos = (uint64_t)(w - (uint32_t)target) << 32;
            fill_avg = target;
            playing = true;
        }
    }

    if (playing) {
        double fill = (double)(int32_t)(w - (uint32_t)(pos >> 32)) -
                      (double)(uint32_t)pos / 4294967296.0;

        if (fill > cap) {
            // Hard overrun: jump back to the setpoint, dropping audio.
            pos = (uint64_t)(w - (uint32_t)target) << 32;
            fill = fill_avg = target;
            overruns++;
            led_high_until = now + LED_HOLD_MS;
        }

        fill_avg += (fill - fill_avg) * (dt / FILL_AVG_TAU);
        const double x = (fill_avg - target) / fs;
        const double lo = DANGER_LOW * cap, hi = DANGER_HIGH * cap;

        double c = KP * x + integ;
        c = constrain(c, -CORR_LIMIT, CORR_LIMIT);
        if (fill_avg < lo || fill_avg > hi) {
            double beyond = (fill_avg < lo ? fill_avg - lo : fill_avg - hi) / fs;
            c += beyond / FAST_TAU;
            c = constrain(c, -FAST_LIMIT, FAST_LIMIT);
            if (fill_avg < lo) led_low_until = now + LED_HOLD_MS;
            else led_high_until = now + LED_HOLD_MS;
        } else {
            integ += KI * x * dt;
            integ = constrain(integ, -CORR_LIMIT, CORR_LIMIT);
        }
        corr = c;

        const double ratio = fs / FS_OUT * (1.0 + corr);
        const uint64_t step = (uint64_t)(ratio * 4294967296.0);

        // Need the block's span plus the frames the FIR reads ahead of the
        // playhead.
        if (fill < ratio * OUT_BLOCK + LOOKAHEAD) {
            playing = false;
            pos = (uint64_t)w << 32;
            underruns++;
            led_low_until = now + LED_HOLD_MS;
        } else {
            const Interp mode = interp_mode;
            const uint32_t t0 = ESP.getCycleCount();
            for (int k = 0; k < OUT_BLOCK; k++) {
                int32_t *o = out_buf + 2 * k;
                switch (mode) {
                    case Interp::Nearest: interp_nearest(pos, o); break;
                    case Interp::Linear: interp_linear(pos, o); break;
                    case Interp::Sinc: interp_sinc(pos, o); break;
                }
                pos += step;
            }
            stat_cycles += ESP.getCycleCount() - t0;
            stat_frames += OUT_BLOCK;
            return;
        }
    }

    memset(out_buf, 0, sizeof(out_buf));
}

static void update_leds() {
    uint32_t now = millis();
    digitalWrite(PIN_LED_LOW, (int32_t)(led_low_until - now) > 0 ? HIGH : LOW);
    digitalWrite(PIN_LED_HIGH, (int32_t)(led_high_until - now) > 0 ? HIGH : LOW);
}

static void print_status() {
    static uint32_t last = 0;
    uint32_t now = millis();
    if (now - last < 1000) return;
    last = now;
    double fs = fs_in.load();
    static const char *names[] = {"nearest", "linear", "sinc"};
    // Cycles per output frame; the budget at 240 MHz / 48 kHz is 5000.
    uint32_t cpf = stat_frames ? stat_cycles / stat_frames : 0;
    stat_cycles = stat_frames = 0;
    Serial.printf("%s fs_in=%5.0f fill=%6.1fms corr=%+7.1fppm integ=%+7.1fppm "
                  "underruns=%u overruns=%u | %s %u cyc/frame (%.1f%%) clips=%u\n",
                  playing ? "PLAY" : "WAIT", fs, fill_avg / fs * 1000.0,
                  corr * 1e6, integ * 1e6, underruns, overruns,
                  names[(int)interp_mode], cpf,
                  cpf * 100.0 * FS_OUT / ESP.getCpuFreqMHz() / 1e6, clips);
}

static void handle_serial() {
    while (Serial.available()) {
        switch (Serial.read()) {
            case 'n': interp_mode = Interp::Nearest; break;
            case 'l': interp_mode = Interp::Linear; break;
            case 's': interp_mode = Interp::Sinc; break;
            default: continue;
        }
        Serial.printf("interpolation: %c\n", "nls"[(int)interp_mode]);
    }
}

// ---------------------------------------------------------------- main

void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED_LOW, OUTPUT);
    pinMode(PIN_LED_HIGH, OUTPUT);
    digitalWrite(PIN_LED_LOW, LOW);
    digitalWrite(PIN_LED_HIGH, LOW);

    rb = (int16_t *)heap_caps_calloc(RB_FRAMES * 2, sizeof(int16_t),
                                     MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!rb) {
        Serial.println("ring buffer allocation failed");
        while (true) delay(1000);
    }

    i2s_setup();

    a2dp.set_output(null_out);
    a2dp.set_stream_reader(bt_data, false);
    a2dp.set_sample_rate_callback(bt_rate);
    bt_ui_begin(a2dp);
    a2dp.start(BT_NAME);
    Serial.printf("A2DP sink \"%s\" started, free heap %u\n", BT_NAME,
                  ESP.getFreeHeap());
}

void loop() {
    produce_block();
    size_t written;
    i2s_write(I2S_PORT, out_buf, sizeof(out_buf), &written, portMAX_DELAY);
    update_leds();
    handle_serial();
    print_status();
}
