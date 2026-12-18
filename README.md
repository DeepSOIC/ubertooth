# ubertooth

Bluetooth audio receiver firmware for the ESP32 on
[uberamp1](https://github.com/DeepSOIC/uberamp1).

Presents a Bluetooth A2DP sink named **Uberamp1**. Resamples received audio to the board's 48 kHz clock, and sends it over I2S (slave mode) to the
ADAU1701 DSP.

Mostly written by Claude.ai under my command.

## User interface

### Button

| Action | Result |
|---|---|
| Short press (under 1 s) | Pairing mode on/off |
| Hold for 1 s (you'll see triple blink) | Disconnect the current phone (it stays paired) |
| Hold for 10 s | Disconnect and **erase all pairings** |

### Status LED

| LED | Meaning |
|---|---|
| Off | No phone connected |
| Dim glow | Phone connected |
| Blinking 3 Hz | Pairing mode |
| 3 quick blinks while holding | 1 s reached: release now to disconnect |
| Fast flicker for 1.5 s | Pairings erased |

### Switching phones (takeover)

Only one phone can play at a time. Attempting to connect from another phone ("invader") will kick out the one that's already connected (note that this is a bit hacky, and takes a while; the invader might say "connected" when it's not ready to play yet). You can use the long press of the button to disconnect the old phone first for a cleaner experience.

This will also happen if you try pairing while another phone is connected - entering pairing mode does not disconnect automatically.

Takeover process:

1. invader's connection attempt is noticed, but initially refused.
2. uberamp1 disconnects from the old phone.
3. uberamp1 tries to connect to the invader.

- For 10 s after takeover, connection attempts are rejected. This
  keeps the two phones from fighting over the connection.
- If the amp fails to connect to the invader, it will try reconnecting to the old phone.

## Hardware mods

Uberamp1 needs two extra parts for the pairing button and the status LED.
Solder them directly onto the ESP32 module pins:

| Part | ESP32 pin | Module pin | Connection |
|---|---|---|---|
| Pairing button | IO19 | 31 | Push button from the pin to GND, with a **1 µF** capacitor to ground, and 3 ohm resistor between the cap and the button, to form a hardware debouncer |
| Status LED | IO18 | 30 | LED from the pin to GND, with ~2.7 kΩ resistor |

The firmware enables the internal pull-up on IO19 and does no software
debouncing, so the 1 µF capacitor is required.

Other pins used:

| ESP32 pin | Function |
|---|---|
| IO14 | I2S BCLK (input) |
| IO25 | I2S LRCLK (input) |
| IO26 | I2S DATA (output) |
| IO13 | Debug LED, active high: buffer running empty / underrun |
| IO27 | Debug LED, active high: buffer running full / overrun |
| IO22 | i2c sda (to dsp) |
| IO22 | i2c scl (to dsp) |

## Building and flashing

This is a PlatformIO project (Arduino framework, board `featheresp32`).

```
git submodule update --init      # lib/ESP32-A2DP
pio run -t upload
pio device monitor               # 115200 baud
```

Change `upload_port` in [platformio.ini](platformio.ini) to match your serial
port. 

Programmer: FTDI usb-serial. Connect RX to TX, TX to RX, and DTR to DTR and CTS to CTS  (DTR and CTS must be wired up for autoreset flashing to work).

### Libraries

- [Arduino-ESP32](https://github.com/espressif/arduino-esp32) on ESP-IDF 4.4
  (PlatformIO `espressif32` platform). The firmware uses the IDF's Bluedroid
  stack, the legacy I2S driver (`driver/i2s.h`) and LEDC directly.
- [ESP32-A2DP](https://github.com/pschatzmann/ESP32-A2DP) by Phil Schatzmann,
  included as a git submodule in `lib/ESP32-A2DP`. It provides the A2DP sink.
  The firmware subclasses `BluetoothA2DPSink` (see [src/bt_ui.h](src/bt_ui.h))
  to stay connectable while a phone is connected (needed for takeover) and to
  get link events. It replaces the library's audio output with a dummy one,
  because the firmware handles I2S itself.
  ESP32-A2DP is built with `A2DP_I2S_AUDIOTOOLS=0`, so its optional
  [arduino-audio-tools](https://github.com/pschatzmann/arduino-audio-tools)
  dependency (GPL-3.0) is not used.

The filter design scripts in `fir/` need Python with numpy and scipy, and optionally [fir_crossover_design](https://github.com/DeepSOIC/fir_crossover_design) to plot the spectral response.

## Audio path

```
phone --A2DP--> ring buffer --> ASRC (sinc resampler) --> I2S slave --> ADAU1701
                 (300 ms)        rate locked to LRCLK      48 kHz
```

### I2S slave mode

On uberamp1 an external clock generator supplies both BCLK and LRCLK
(48 kHz, 32-bit slots, BCLK = 64 × fs = 3.072 MHz). The ESP32 runs as an
**I2S slave transmitter**. 

Set the ADAU1701 serial input to **left-justified**.

One quirk: in slave mode the ESP32 only shifts data out if its internal bit
clock is faster than the external BCLK. Otherwise DATA stays low. The IDF
driver sets it too slow, so `i2s_setup()` rewrites the clock dividers
directly (80 MHz module clock, 10 MHz internal bit clock).

The [examples/i2s_slave_sine](examples/i2s_slave_sine/main.cpp) sketch
outputs a 500 Hz sine with the same I2S setup. Use it to check the I2S link
without Bluetooth.

### ASRC

The phone sends 16-bit stereo, usually at 44.1 kHz, timed by the phone's
clock. The output runs at 48 kHz, timed by uberamp's quartz oscillator. The two
clocks are not synchronous (pacing the phone to Uberamp's clock over bluetooth is impossible, according to Claude.ai), so there is a software asynchronous sample rate
converter:

1. **Ring buffer.** The Bluetooth callback writes incoming audio into a
   16384-frame ring buffer. The resampler reads it through a fractional
   playhead (32.32 fixed point).
2. **Rate servo.** For each output frame the playhead advances by
   `fs_in / 48000 × (1 + corr)`. A PI controller sets `corr` to keep the
   buffer half full (150 ms of the 300 ms logical length). The controller
   time constant is 30 s and `corr` is limited to ±300 ppm. Its integrator
   settles to the actual clock mismatch between the phone and the board.
   If the fill level leaves the 20–80 % range, an extra fast term with a
   ±5000 ppm limit pulls it back, the integrator is frozen, and the
   matching debug LED lights.
3. **Interpolation.** Each output sample is computed with a polyphase
   windowed-sinc FIR: 32 taps, 64 phases, with linear interpolation of the
   coefficients between neighbouring phases. The table lives in internal RAM.

Playback starts once the buffer has refilled to the setpoint. 
On underrun the output goes silent and the buffer refills in the same way. 
On overrun the playhead jumps back to the setpoint, dropping audio.

The total buffering delay is about 150 ms on top of the Bluetooth codec's
own latency.

#### Interpolation filter

![FIR kernel and frequency response](fir/fir-31s-64xos.png)

The kernel is a least-squares FIR designed with `scipy.signal.firls`,
oversampled 64×. It spans 31 input samples. The passband runs to 18 kHz and
the stopband starts at 22 kHz (frequencies given for 44.1 kHz input).
Stopband rejection is about 50 dB. Left: impulse response. Right: magnitude
response (ignore the complement response - i've reused my crossover design tool for this, it generates the remainder too).

To regenerate the filter:

```
cd fir
python "fir maker.py"            # writes fir-31s-64xos.txt
python make_header.py fir-31s-64xos.txt 64 ../src/fir_table.h
```


## License

MIT, see [LICENSE](LICENSE). This covers the code in this repository.
Libraries used by the firmware keep their own licenses (ESP32-A2DP:
Apache-2.0).
