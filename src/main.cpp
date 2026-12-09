#include <Arduino.h>

#include "AudioTools.h"
#include "BluetoothA2DPSink.h"

I2SStream out;
//NumberFormatConverterStream convert(out);
ResampleStream resample(out);
BluetoothA2DPSink a2dp_sink(resample);

void setup() {
    Serial.begin(115200);
    Serial.println("ubertooth!");
    Serial1.println("serial1!");
    Serial2.println("serial2!");

    AudioLogger::instance().setLogLevel(AudioLogger::LogLevel::Warning);
    auto cfg = out.defaultConfig();
    cfg.pin_bck = 14;
    cfg.pin_ws = 25;
    cfg.pin_data = 26;
    cfg.is_master = false;
    cfg.bits_per_sample = 16;
    cfg.i2s_format = I2S_PHILIPS_FORMAT;
    cfg.use_apll = true;
    cfg.sample_rate = 48000;
    out.begin(cfg); 


    // setup resample from 42100 to 48000
    AudioInfo from_info(44100, 2, 16);
    AudioInfo to_info(48000, 2, 16);
    resample.begin(from_info, to_info.sample_rate);

    // Convert from 16 to 32 bits
    //convert.begin(16, 16);


    Serial.println("start sink");
    a2dp_sink.start("Uberamp1");
    Serial.println("after");
}

void loop() {
    delay(1000);
    out.driver()->config().logInfo();
}