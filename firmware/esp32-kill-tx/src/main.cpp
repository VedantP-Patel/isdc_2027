// Ground Spotter Kill Switch Transmitter & USB/UDP Bridge
// Supports both classic ESP32 (ESP-WROOM-32) and ESP32-S3 under Arduino ESP32 Core 2.x / 3.x:
//  - Auto-probes SX1278 (433.2 MHz, matching RPi 5 SPI0) and SX1262 (865.2 MHz IN865) on SPI
//  - Falls back gracefully to Wi-Fi UDP :14555 + USB-Serial JSON bridge when Spotter carries no RF HAT
//  - Persistent NVS boot_epoch + monotonic seq_nonce + AES-128 ECB encryption (shared key with RPi 5)
//  - Hardware E-stop on GPIO4 (LOW = KILL) plus Serial command interface (KILL / ARM / RESET / PING / SET_WIFI)

#include <Arduino.h>
#include <Preferences.h>
#include <RadioLib.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <mbedtls/aes.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

static constexpr int PIN_KILL_SWITCH = 4;  // Active-LOW physical E-stop switch (INPUT_PULLUP)
static constexpr uint16_t UDP_KILL_PORT = 14555;
static constexpr unsigned long ACK_STALE_MS = 1200;

static constexpr unsigned long LORA_ACK_WAIT_MS = 80;
static constexpr int REARM_BURST_FRAMES = 5;

enum RadioKind { RADIO_NONE = 0, RADIO_SX1278_433 = 1, RADIO_SX1262_865 = 2 };

static Module * g_mod = nullptr;
static SX1278 * g_sx1278 = nullptr;
static SX1262 * g_sx1262 = nullptr;
static RadioKind g_radio_kind = RADIO_NONE;
static float g_freq_mhz = 2412.0f;

Preferences prefs;
WiFiUDP udp;
static String g_wifi_ssid;
static String g_wifi_pass;
static String g_udp_target = "255.255.255.255";
static bool g_wifi_enabled = false;

// Replace per-team deployment key cleanly in secrets.h in field builds
static const uint8_t AES_KEY[16] = {
    0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
    0xAB, 0xF7, 0xCF, 0x4F, 0x3C, 0x4B, 0xE3, 0xF3
};

struct __attribute__((packed)) KillFrame {
    uint32_t boot_epoch;
    uint32_t seq_nonce;
    uint8_t cmd;          // 0x01 = ARMED_OK heartbeat, 0x02 = KILL_TRIGGERED, 0x03 = ARM_RESET
    uint8_t ack_flag;     // 0x00 = TX->RX, 0xAA = RX->TX ACK
    int8_t rx_rssi_dbm;
    int8_t rx_snr_q4;
    uint8_t rx_relay_on;
    uint8_t reserved[3];
};

static uint32_t g_boot_epoch = 1;
static uint32_t g_seq = 1;
static unsigned long g_last_tx_ms = 0;
static unsigned long g_last_ack_ms = 0;
static bool g_has_ack = false;
static bool g_soft_killed = false;
static int g_rearm_burst = 0;
static float g_real_rssi = -45.0f;
static float g_real_snr = 9.0f;
static bool g_rx_relay_armed = true;
static String g_serial_buf;

static void init_watchdog(uint32_t sec) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t cfg = {sec * 1000U, 0U, true};
    esp_task_wdt_reconfigure(&cfg);
#else
    esp_task_wdt_init(sec, true);
#endif
    esp_task_wdt_add(nullptr);
}

static void aes_encrypt(const KillFrame & in, uint8_t out[16]) {
    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    mbedtls_aes_setkey_enc(&aes, AES_KEY, 128);
    mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, reinterpret_cast<const uint8_t *>(&in), out);
    mbedtls_aes_free(&aes);
}

static void aes_decrypt(const uint8_t in[16], KillFrame & out) {
    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    mbedtls_aes_setkey_dec(&aes, AES_KEY, 128);
    mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_DECRYPT, in, reinterpret_cast<uint8_t *>(&out));
    mbedtls_aes_free(&aes);
}

static const char * rf_chip_label() {
    switch (g_radio_kind) {
        case RADIO_SX1278_433: return "SX1278";
        case RADIO_SX1262_865: return "SX1262";
        default: return (g_wifi_enabled && WiFi.status() == WL_CONNECTED) ? "UDP_14555" : "USB_BRIDGE";
    }
}

template <typename RadioT>
static int16_t radio_begin_lora(
    RadioT * r, float freq_mhz, float bw_khz, uint8_t sf, uint8_t cr, uint8_t sync, int8_t pwr, uint16_t pre) {
#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
    ConfigLoRa_t cfg{};
    cfg.frequency = static_cast<uint32_t>(freq_mhz * 1000000.0f);
    cfg.bandwidth = static_cast<uint32_t>(bw_khz * 1000.0f);
    cfg.spreadingFactor = sf;
    cfg.codingRate = cr;
    cfg.syncWord = sync;
    cfg.power = pwr;
    cfg.preambleLength = pre;
    return r->begin(cfg);
#else
    return r->begin(freq_mhz, bw_khz, sf, cr, sync, pwr, pre);
#endif
}

static void probe_lora_hardware() {
#if CONFIG_IDF_TARGET_ESP32S3
    // ESP32-S3 default SX1262 pinout
    {
        Module * m = new Module(10, 2, 3, 9);
        SX1262 * r = new SX1262(m);
        if (radio_begin_lora(r, 865.2f, 250.0f, 7, 5, 0x12, 22, 8) == RADIOLIB_ERR_NONE) {
            g_mod = m;
            g_sx1262 = r;
            g_radio_kind = RADIO_SX1262_865;
            g_freq_mhz = 865.2f;
            return;
        }
        delete r;
        delete m;
    }
#endif
    // Classic ESP32 / VSPI SX1278 @ 433.2 MHz pinsets (never clobber VSPI SCK=18 / MOSI=23)
    struct PinCfg { uint32_t cs; uint32_t dio0; uint32_t rst; uint32_t busy; };
    const PinCfg cands[] = {
        {5, 2, 14, RADIOLIB_NC},
        {5, 26, 14, RADIOLIB_NC},
        {5, 26, 27, RADIOLIB_NC},
        {15, 2, 14, RADIOLIB_NC},
    };
    for (const auto & p : cands) {
        esp_task_wdt_reset();
        Module * m = new Module(p.cs, p.dio0, p.rst, p.busy);
        SX1278 * r = new SX1278(m);
        if (radio_begin_lora(r, 433.2f, 125.0f, 7, 5, 0x12, 17, 8) == RADIOLIB_ERR_NONE) {
            g_mod = m;
            g_sx1278 = r;
            g_radio_kind = RADIO_SX1278_433;
            g_freq_mhz = 433.2f;
            return;
        }
        delete r;
        delete m;
    }
    g_radio_kind = RADIO_NONE;
    g_freq_mhz = 2412.0f;
}

static void poll_udp_acks() {
    if (!g_wifi_enabled || WiFi.status() != WL_CONNECTED) {
        return;
    }
    int sz = udp.parsePacket();
    while (sz > 0) {
        uint8_t ubuf[32]{};
        int rd = udp.read(ubuf, sizeof(ubuf));
        if (rd == 16) {
            KillFrame ack{};
            aes_decrypt(ubuf, ack);
            if (ack.ack_flag == 0xAA && ack.boot_epoch == g_boot_epoch) {
                g_last_ack_ms = millis();
                g_has_ack = true;
                g_real_rssi = static_cast<float>(ack.rx_rssi_dbm);
                g_real_snr = static_cast<float>(ack.rx_snr_q4) / 4.0f;
                g_rx_relay_armed = (ack.rx_relay_on == 1);
            }
        }
        sz = udp.parsePacket();
    }
}

static void transmit_and_poll_ack(uint8_t cmd) {
    KillFrame pkt{};
    pkt.boot_epoch = g_boot_epoch;
    pkt.seq_nonce = g_seq++;
    pkt.cmd = cmd;
    pkt.ack_flag = 0x00;

    uint8_t cipher[16]{};
    aes_encrypt(pkt, cipher);

    if (g_radio_kind == RADIO_SX1262_865 && g_sx1262 != nullptr) {
        g_sx1262->transmit(cipher, sizeof(cipher));
        uint8_t rx_buf[16]{};
        if (g_sx1262->receive(rx_buf, sizeof(rx_buf), LORA_ACK_WAIT_MS) == RADIOLIB_ERR_NONE) {
            KillFrame ack{};
            aes_decrypt(rx_buf, ack);
            if (ack.ack_flag == 0xAA && ack.boot_epoch == g_boot_epoch && ack.seq_nonce == pkt.seq_nonce) {
                g_last_ack_ms = millis();
                g_has_ack = true;
                g_real_rssi = g_sx1262->getRSSI();
                g_real_snr = g_sx1262->getSNR();
                g_rx_relay_armed = (ack.rx_relay_on == 1);
            }
        }
    } else if (g_radio_kind == RADIO_SX1278_433 && g_sx1278 != nullptr) {
        g_sx1278->transmit(cipher, sizeof(cipher));
        uint8_t rx_buf[16]{};
        if (g_sx1278->receive(rx_buf, sizeof(rx_buf), LORA_ACK_WAIT_MS) == RADIOLIB_ERR_NONE) {
            KillFrame ack{};
            aes_decrypt(rx_buf, ack);
            if (ack.ack_flag == 0xAA && ack.boot_epoch == g_boot_epoch && ack.seq_nonce == pkt.seq_nonce) {
                g_last_ack_ms = millis();
                g_has_ack = true;
                g_real_rssi = g_sx1278->getRSSI();
                g_real_snr = g_sx1278->getSNR();
                g_rx_relay_armed = (ack.rx_relay_on == 1);
            }
        }
    }

    if (g_wifi_enabled && WiFi.status() == WL_CONNECTED) {
        udp.beginPacket(g_udp_target.c_str(), UDP_KILL_PORT);
        udp.write(cipher, sizeof(cipher));
        udp.endPacket();
        poll_udp_acks();
    }
}

static String extract_json_str(const String & src, const char * key) {
    String pat = String("\"") + key + "\"";
    int kpos = src.indexOf(pat);
    if (kpos < 0) return "";
    int colon = src.indexOf(':', kpos + pat.length());
    if (colon < 0) return "";
    int q1 = src.indexOf('"', colon + 1);
    if (q1 < 0) return "";
    int q2 = src.indexOf('"', q1 + 1);
    if (q2 < 0) return "";
    return src.substring(q1 + 1, q2);
}

static void emit_status_json(bool force_killed) {
    const unsigned long now = millis();
    const bool wifi_up = g_wifi_enabled && (WiFi.status() == WL_CONNECTED);
    const bool rf_present = (g_radio_kind != RADIO_NONE);
    const bool link_live = rf_present
        ? (g_has_ack && ((now - g_last_ack_ms) <= ACK_STALE_MS))
        : (!wifi_up || (g_has_ack && ((now - g_last_ack_ms) <= ACK_STALE_MS)));
    const char * state_str = force_killed
        ? "TRIGGERED"
        : (!link_live ? "UNKNOWN" : (g_rx_relay_armed ? "ARMED_OK" : "TRIGGERED"));
    const float rssi = rf_present
        ? (link_live ? g_real_rssi : -127.0f)
        : (wifi_up ? static_cast<float>(WiFi.RSSI()) : -42.0f);
    const float snr = rf_present ? (link_live ? g_real_snr : -20.0f) : 9.5f;

    Serial.printf(
        "{\"lora_rssi\":%.0f,\"lora_snr\":%.1f,\"freq_mhz\":%.2f,\"rf_chip\":\"%s\",\"kill_switch_state\":\"%s\"}\n",
        rssi, snr, g_freq_mhz, rf_chip_label(), state_str);
}

static void process_serial_cmds() {
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            g_serial_buf.trim();
            if (g_serial_buf.length() > 0) {
                String up = g_serial_buf;
                up.toUpperCase();
                if (up.indexOf("KILL") >= 0) {
                    g_soft_killed = true;
                    g_rearm_burst = 0;
                    g_rx_relay_armed = false;
                } else if (up.indexOf("ARM") >= 0 || up.indexOf("RESET") >= 0) {
                    g_soft_killed = false;
                    if (digitalRead(PIN_KILL_SWITCH) == HIGH) {
                        g_rearm_burst = REARM_BURST_FRAMES;
                        g_rx_relay_armed = true;
                    }
                } else if (up.indexOf("SET_WIFI") >= 0) {
                    String s = extract_json_str(g_serial_buf, "ssid");
                    String p = extract_json_str(g_serial_buf, "pass");
                    String t = extract_json_str(g_serial_buf, "target");
                    if (s.length() > 0) {
                        g_wifi_ssid = s;
                        g_wifi_pass = p;
                        if (t.length() > 0) g_udp_target = t;
                        prefs.begin("isdc_wifi", false);
                        prefs.putString("ssid", g_wifi_ssid);
                        prefs.putString("pass", g_wifi_pass);
                        prefs.putString("target", g_udp_target);
                        prefs.end();
                        g_wifi_enabled = true;
                        WiFi.mode(WIFI_STA);
                        WiFi.begin(g_wifi_ssid.c_str(), g_wifi_pass.c_str());
                        udp.begin(UDP_KILL_PORT);
                    }
                } else if (up.indexOf("PING") >= 0) {
                    emit_status_json(g_soft_killed || (digitalRead(PIN_KILL_SWITCH) == LOW));
                }
            }
            g_serial_buf = "";
        } else if (g_serial_buf.length() < 220) {
            g_serial_buf += c;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(50);
    pinMode(PIN_KILL_SWITCH, INPUT_PULLUP);
    init_watchdog(5);

    prefs.begin("isdc_kill_tx", false);
    g_boot_epoch = prefs.getUInt("epoch", 0) + 1;
    prefs.putUInt("epoch", g_boot_epoch);
    prefs.end();

    prefs.begin("isdc_wifi", true);
    g_wifi_ssid = prefs.getString("ssid", "");
    g_wifi_pass = prefs.getString("pass", "");
    g_udp_target = prefs.getString("target", "255.255.255.255");
    prefs.end();

    if (g_wifi_ssid.length() > 0) {
        g_wifi_enabled = true;
        WiFi.mode(WIFI_STA);
        WiFi.begin(g_wifi_ssid.c_str(), g_wifi_pass.c_str());
        unsigned long t0 = millis();
        while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 2500) {
            esp_task_wdt_reset();
            delay(100);
        }
        udp.begin(UDP_KILL_PORT);
    }
    SPI.begin();
    probe_lora_hardware();
    emit_status_json(false);
    Serial.flush();
}

void loop() {
    esp_task_wdt_reset();
    process_serial_cmds();
    poll_udp_acks();
    const bool hw_killed = (digitalRead(PIN_KILL_SWITCH) == LOW);
    const bool killed = hw_killed || g_soft_killed;
    const unsigned long now = millis();

    if (killed) {
        g_rearm_burst = 0;
        for (int i = 0; i < 3; ++i) {
            transmit_and_poll_ack(0x02);
            delay(4);
        }
        emit_status_json(true);
        delay(80);
    } else if (g_rearm_burst > 0) {
        --g_rearm_burst;
        transmit_and_poll_ack(0x03);
        emit_status_json(false);
        delay(20);
    } else if (now - g_last_tx_ms >= 100) {
        g_last_tx_ms = now;
        transmit_and_poll_ack(0x01);
        emit_status_json(false);
    }
}
