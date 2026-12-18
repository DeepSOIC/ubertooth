// Bluetooth user interface: pairing button, status LED, takeover.
//
// Button on IO19 to ground (internal pull-up, 1 uF across it for debounce):
//   short press (< 1 s)   toggles pairing mode (discoverable)
//   released after 1-10 s disconnects the connected phone (stays paired)
//   hold for 10 s         disconnects and erases all pairing keys
// Pairing mode stays on until the button is pressed again or a phone
// connects. Outside pairing mode the sink is connectable but not
// discoverable: phones that are already paired can still connect.
//
// LED on IO18 to ground, driven by LEDC PWM:
//   3 Hz blink, full brightness   pairing mode
//   5 % glow                      connected
//   off                           disconnected
//   3 quick blinks                button held 1 s: release now disconnects
//   fast flicker for 1.5 s        keys erased
//
// Takeover: the sink stays connectable while a phone is connected. A second
// phone can then open a link (ACL), but the stack accepts only one A2DP
// connection, so its A2DP request is refused and it drops the link again.
// That link-down from a paired phone other than the connected one is taken
// as a takeover request: the current phone's A2DP connection is closed and
// the sink connects to the newcomer itself. (A link-up event would allow
// reacting earlier, but on IDF 4.4 none was seen for the newcomer; it is
// still handled in case it arrives.)
// The phone that was dropped is ignored for KICKED_IGNORE_MS, so its own
// link going down afterwards does not trigger a takeover back. If the
// newcomer cannot be reached, the sink reconnects to the dropped phone.
//
// All decisions run in one task (ui_task). The Bluetooth callbacks only post
// events to it. The task also keeps working when the audio loop is blocked in
// i2s_write() (for example while the external I2S clock is absent).

#include "bt_ui.h"

#include <Arduino.h>
#include <atomic>
#include <driver/ledc.h>
#include <esp_gap_bt_api.h>

static constexpr int PIN_BUTTON = 19;
static constexpr int PIN_LED = 18;

static constexpr uint32_t POLL_MS = 10;
static constexpr uint32_t SHORT_PRESS_MAX_MS = 1000;
static constexpr uint32_t ERASE_HOLD_MS = 10000;
static constexpr uint32_t BLINK_PERIOD_MS = 333;    // 3 Hz
static constexpr uint32_t ERASE_FLASH_MS = 1500;
static constexpr uint32_t ERASE_FLASH_PERIOD_MS = 100;
static constexpr uint32_t HOLD_BLINK_PERIOD_MS = 120;  // 3 blinks at the 1 s mark
static constexpr uint32_t HOLD_BLINK_MS = 3 * HOLD_BLINK_PERIOD_MS;

static constexpr uint32_t KICK_TIMEOUT_MS = 5000;     // old phone must be gone by then
static constexpr uint32_t SELF_CONNECT_WAIT_MS = 1500;// newcomer link still up: let it connect
static constexpr uint32_t SETTLE_MS = 300;            // newcomer link down: pause, then connect
static constexpr uint32_t CONNECT_TIMEOUT_MS = 15000; // outgoing connect must finish by then
static constexpr uint32_t KICKED_IGNORE_MS = 10000;

// PWM above the audio band so the LED current does not leak audible tones.
static constexpr ledc_mode_t LED_MODE = LEDC_LOW_SPEED_MODE;
static constexpr ledc_timer_t LED_TIMER = LEDC_TIMER_3;
static constexpr ledc_channel_t LED_CHANNEL = LEDC_CHANNEL_7;
static constexpr uint32_t LED_FREQ = 25000;
static constexpr uint32_t LED_FULL = (1 << 10) - 1;  // 10-bit duty
static constexpr uint32_t LED_GLOW = LED_FULL * 5 / 100;

static BtSink *sink;
static std::atomic<bool> pairing{false};

// ---------------------------------------------------------------- events

enum class EvType : uint8_t { AclUp, AclDown, A2dpState };

struct Event {
    EvType type;
    int status;  // A2dpState: esp_a2d_connection_state_t; Acl*: esp_bt_status_t
    esp_bd_addr_t bda;
};

static QueueHandle_t events;

static void post(EvType type, const uint8_t *bda, int status) {
    Event e;
    e.type = type;
    e.status = status;
    memcpy(e.bda, bda, ESP_BD_ADDR_LEN);
    xQueueSend(events, &e, 0);
}

static const char *bda_str(const uint8_t *b) {
    static char s[18];
    snprintf(s, sizeof(s), "%02x:%02x:%02x:%02x:%02x:%02x",
             b[0], b[1], b[2], b[3], b[4], b[5]);
    return s;
}

static bool same(const uint8_t *a, const uint8_t *b) {
    return memcmp(a, b, ESP_BD_ADDR_LEN) == 0;
}

// ---------------------------------------------------------------- BtSink

// The library asks for non-connectable when a phone connects. Stay
// connectable instead, so a second phone can reach the sink and take over.
void BtSink::set_scan_mode_connectable(bool) {
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, discoverability);
}

// Runs in the Bluetooth stack task.
void BtSink::app_gap_callback(esp_bt_gap_cb_event_t event,
                              esp_bt_gap_cb_param_t *param) {
    if (event == ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT) {
        post(EvType::AclUp, param->acl_conn_cmpl_stat.bda,
             param->acl_conn_cmpl_stat.stat);
    } else if (event == ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT) {
        post(EvType::AclDown, param->acl_disconn_cmpl_stat.bda,
             param->acl_disconn_cmpl_stat.reason);
    }
    BluetoothA2DPSink::app_gap_callback(event, param);
}

// Runs in the library's event task.
void BtSink::handle_connection_state(uint16_t event, void *p_param) {
    BluetoothA2DPSink::handle_connection_state(event, p_param);
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)p_param;
    post(EvType::A2dpState, a2d->conn_stat.remote_bda, a2d->conn_stat.state);
}

// ---------------------------------------------------------------- LED

static void led_setup() {
    ledc_timer_config_t t = {};
    t.speed_mode = LED_MODE;
    t.duty_resolution = LEDC_TIMER_10_BIT;
    t.timer_num = LED_TIMER;
    t.freq_hz = LED_FREQ;
    t.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&t);

    ledc_channel_config_t c = {};
    c.gpio_num = PIN_LED;
    c.speed_mode = LED_MODE;
    c.channel = LED_CHANNEL;
    c.intr_type = LEDC_INTR_DISABLE;
    c.timer_sel = LED_TIMER;
    c.duty = 0;
    c.hpoint = 0;
    ledc_channel_config(&c);
}

static void led_set(uint32_t duty) {
    static uint32_t current = UINT32_MAX;
    if (duty == current) return;
    current = duty;
    ledc_set_duty(LED_MODE, LED_CHANNEL, duty);
    ledc_update_duty(LED_MODE, LED_CHANNEL);
}

// ---------------------------------------------------------------- state
// Everything below runs in ui_task only.

static bool have_peer = false;      // A2DP connected to `peer`
static esp_bd_addr_t peer;

// Kicking:    A2DP disconnect sent to the old phone
// Waiting:    old phone gone; pause before connecting to the newcomer
// Connecting: outgoing connection to the newcomer in progress
enum class Takeover { None, Kicking, Waiting, Connecting };
static Takeover takeover = Takeover::None;
static esp_bd_addr_t newcomer;
static bool newcomer_link_up;
static uint32_t takeover_t;

static bool have_kicked = false;    // `kicked` is the phone dropped last
static esp_bd_addr_t kicked;
static uint32_t kicked_t;

static void set_pairing(bool on) {
    pairing.store(on);
    esp_bt_discovery_mode_t d = on ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE;
    // Stored by the library and used whenever it changes the scan mode.
    sink->set_discoverability(d);
    // set_discoverability() skips NON_DISCOVERABLE while connected; apply it
    // here in every state.
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, d);
    Serial.printf("pairing mode %s\n", on ? "on" : "off");
}

static bool is_bonded(const uint8_t *bda) {
    int n = esp_bt_gap_get_bond_device_num();
    if (n <= 0) return false;
    esp_bd_addr_t *list = (esp_bd_addr_t *)malloc(n * sizeof(esp_bd_addr_t));
    if (!list) return false;
    esp_bt_gap_get_bond_device_list(&n, list);
    bool found = false;
    for (int i = 0; i < n && !found; i++) found = same(list[i], bda);
    free(list);
    return found;
}

static bool takeover_allowed(const uint8_t *bda) {
    return have_peer && !same(bda, peer) && takeover == Takeover::None;
}

static void start_takeover(const uint8_t *bda, bool link_up, uint32_t now) {
    Serial.printf("takeover: %s wants in, dropping %s\n", bda_str(bda), bda_str(peer));
    memcpy(newcomer, bda, ESP_BD_ADDR_LEN);
    newcomer_link_up = link_up;
    memcpy(kicked, peer, ESP_BD_ADDR_LEN);
    have_kicked = true;
    kicked_t = now;
    esp_a2d_sink_disconnect(peer);
    takeover = Takeover::Kicking;
    takeover_t = now;
}

static void takeover_failed(const char *why) {
    Serial.printf("takeover: %s\n", why);
    takeover = Takeover::None;
    if (have_kicked && !have_peer &&
        sink->get_connection_state() == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
        Serial.printf("takeover: reconnecting %s\n", bda_str(kicked));
        sink->connect_to(kicked);
    }
}

static void handle_event(const Event &e, uint32_t now) {
    switch (e.type) {
        case EvType::AclUp: {
            bool bonded = is_bonded(e.bda);
            Serial.printf("link up   %s status=%d%s\n", bda_str(e.bda), e.status,
                          bonded ? " (paired)" : "");
            if (e.status != ESP_BT_STATUS_SUCCESS) break;
            if (takeover != Takeover::None && same(e.bda, newcomer)) {
                newcomer_link_up = true;
            } else if (takeover_allowed(e.bda) && (bonded || pairing.load())) {
                start_takeover(e.bda, true, now);
            }
            break;
        }

        case EvType::AclDown: {
            bool bonded = is_bonded(e.bda);
            Serial.printf("link down %s reason=0x%02x%s\n", bda_str(e.bda), e.status,
                          bonded ? " (paired)" : "");
            if (takeover != Takeover::None && same(e.bda, newcomer)) {
                newcomer_link_up = false;
            } else if (takeover_allowed(e.bda) && bonded &&
                       !(have_kicked && same(e.bda, kicked) &&
                         now - kicked_t < KICKED_IGNORE_MS)) {
                start_takeover(e.bda, false, now);
            }
            break;
        }

        case EvType::A2dpState:
            if (e.status == ESP_A2D_CONNECTION_STATE_CONNECTED) {
                memcpy(peer, e.bda, ESP_BD_ADDR_LEN);
                have_peer = true;
                if (pairing.load()) set_pairing(false);
                if (takeover != Takeover::None) {
                    Serial.println(same(e.bda, newcomer)
                                       ? "takeover: done"
                                       : "takeover: another phone connected, cancelled");
                    takeover = Takeover::None;
                }
            } else if (e.status == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                if (have_peer && same(e.bda, peer)) {
                    have_peer = false;
                    if (takeover == Takeover::Kicking) {
                        takeover = Takeover::Waiting;
                        takeover_t = now;
                    }
                } else if (takeover == Takeover::Connecting && same(e.bda, newcomer)) {
                    takeover_failed("could not connect to the new phone");
                }
            }
            break;
    }
}

static void takeover_timeouts(uint32_t now) {
    uint32_t dt = now - takeover_t;
    switch (takeover) {
        case Takeover::Kicking:
            if (dt > KICK_TIMEOUT_MS) {
                Serial.println("takeover: old phone did not disconnect, cancelled");
                takeover = Takeover::None;
            }
            break;
        case Takeover::Waiting:
            if (dt > (newcomer_link_up ? SELF_CONNECT_WAIT_MS : SETTLE_MS)) {
                // If the newcomer is already connecting by itself, just wait
                // for the outcome.
                if (sink->get_connection_state() == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                    Serial.printf("takeover: connecting to %s\n", bda_str(newcomer));
                    sink->connect_to(newcomer);
                }
                takeover = Takeover::Connecting;
                takeover_t = now;
            }
            break;
        case Takeover::Connecting:
            if (dt > CONNECT_TIMEOUT_MS) takeover_failed("connecting timed out");
            break;
        case Takeover::None:
            break;
    }
}

// The phone stays paired and can reconnect from its side. The disconnect
// reason is "normal", so the library does not auto-reconnect.
static void disconnect_phone() {
    takeover = Takeover::None;
    if (!have_peer) {
        Serial.println("disconnect: no phone connected");
        return;
    }
    Serial.printf("disconnecting %s\n", bda_str(peer));
    esp_a2d_sink_disconnect(peer);
}

static void erase_keys() {
    Serial.println("erasing pairing keys");
    takeover = Takeover::None;

    if (have_peer) {
        esp_a2d_sink_disconnect(peer);
        for (int i = 0; i < 50 && sink->get_connection_state() !=
                                      ESP_A2D_CONNECTION_STATE_DISCONNECTED; i++) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    int n = esp_bt_gap_get_bond_device_num();
    if (n > 0) {
        esp_bd_addr_t *list = (esp_bd_addr_t *)malloc(n * sizeof(esp_bd_addr_t));
        if (list) {
            esp_bt_gap_get_bond_device_list(&n, list);
            for (int i = 0; i < n; i++) esp_bt_gap_remove_bond_device(list[i]);
            free(list);
        }
    }
    // Also forget the library's auto-reconnect target (if it ever set one).
    sink->clean_last_connection();
    Serial.printf("removed %d paired device(s)\n", n > 0 ? n : 0);
}

// ---------------------------------------------------------------- task

static void ui_task(void *) {
    bool pressed = false;
    uint32_t press_start = 0;
    bool long_done = false;
    bool hold_signalled = false;
    uint32_t flash_start = 0;
    uint32_t flash_len = 0;
    uint32_t flash_period = 0;
    bool flashing = false;
    auto flash = [&](uint32_t t, uint32_t len, uint32_t period) {
        flash_start = t;
        flash_len = len;
        flash_period = period;
        flashing = true;
    };

    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));
        uint32_t now = millis();

        Event e;
        while (xQueueReceive(events, &e, 0) == pdTRUE) handle_event(e, now);
        takeover_timeouts(now);

        // No software debounce: relies on the RC filter on the button.
        bool raw = digitalRead(PIN_BUTTON) == LOW;
        if (raw != pressed) {
            pressed = raw;
            if (pressed) {
                press_start = now;
                long_done = false;
                hold_signalled = false;
            } else if (!long_done) {
                if (now - press_start < SHORT_PRESS_MAX_MS) {
                    set_pairing(!pairing.load());
                } else {
                    disconnect_phone();
                }
            }
        }

        if (pressed && !hold_signalled && now - press_start >= SHORT_PRESS_MAX_MS) {
            hold_signalled = true;
            flash(now, HOLD_BLINK_MS, HOLD_BLINK_PERIOD_MS);
        }

        if (pressed && !long_done && now - press_start >= ERASE_HOLD_MS) {
            long_done = true;
            led_set(LED_FULL);
            erase_keys();
            now = millis();
            flash(now, ERASE_FLASH_MS, ERASE_FLASH_PERIOD_MS);
        }

        uint32_t duty;
        if (flashing && now - flash_start < flash_len) {
            // Starts with the LED on.
            duty = ((now - flash_start) / (flash_period / 2)) & 1 ? 0 : LED_FULL;
        } else if (pairing.load()) {
            flashing = false;
            duty = now % BLINK_PERIOD_MS < BLINK_PERIOD_MS / 2 ? LED_FULL : 0;
        } else {
            flashing = false;
            duty = sink->is_connected() ? LED_GLOW : 0;
        }
        led_set(duty);
    }
}

// ---------------------------------------------------------------- public

void bt_ui_begin(BtSink &a2dp) {
    sink = &a2dp;
    events = xQueueCreate(16, sizeof(Event));
    pinMode(PIN_BUTTON, INPUT_PULLUP);
    led_setup();

    // Before start(): the library reads this when the stack comes up. The
    // scan-mode call it makes right now fails harmlessly (stack not up yet).
    a2dp.set_discoverability(ESP_BT_NON_DISCOVERABLE);

    xTaskCreate(ui_task, "bt_ui", 3072, nullptr, 2, nullptr);
}
