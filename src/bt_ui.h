#pragma once

#include "BluetoothA2DPSink.h"

// A2DP sink with the hooks the UI needs (see bt_ui.cpp):
// - stays connectable while connected, so another phone can reach it
// - reports ACL links and A2DP connection changes to the UI task
class BtSink : public BluetoothA2DPSink {
  protected:
    void set_scan_mode_connectable(bool connectable) override;
    void app_gap_callback(esp_bt_gap_cb_event_t event,
                          esp_bt_gap_cb_param_t *param) override;
    void handle_connection_state(uint16_t event, void *p_param) override;
};

// Pairing button (IO19), Bluetooth status LED (IO18) and takeover.
// Call before a2dp.start() so the sink comes up non-discoverable.
void bt_ui_begin(BtSink &a2dp);
