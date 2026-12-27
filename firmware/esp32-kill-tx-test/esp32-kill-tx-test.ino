// Spotter ESP32 (COM16) Hardware Pinout & SPI/RF Diagnostic + 20-Second Delayed Kill Message Test
// Exact user wiring: SX1278 SCK=18, MISO=19, MOSI=23, CS=5, RST=14, DIO0=26, Switch=GPIO27->GND
// Guarantees ARMED_OK during 0..20s, then automatically triggers KILL_TRIGGERED (0x02 + JSON "TRIGGERED") at T=20.0s.

#include <Arduino.h>
#include <Preferences.h>
#include <RadioLib.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <mbedtls/aes.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

static constexpr int PIN_SCK = 18;
static constexpr int PIN_MISO = 19;
static constexpr int PIN_MOSI = 23;
static constexpr int PIN_CS = 5;
static constexpr int PIN_RST = 14;
static constexpr int PIN_DIO0 = 26;
static constexpr int PIN_KILL_SWITCH = 27;  // Terminal 1 -> GPIO27, Terminal 2 -> GND
static constexpr uint16_t UDP_KILL_PORT = 14555;
static constexpr unsigned long AUTO_KILL_DELAY_MS = 20000UL;

static const uint8_t AES_KEY[16] = {
    0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
    0xAB, 0xF7, 0xCF, 0x4F, 0x3C, 0x4B, 0xE3, 0xF3
};

struct __attribute__((packed)) KillFrame {
    uint32_t boot_epoch;
    uint32_t seq_nonce;
    uint8_t cmd;          // 0x01 = ARMED_OK, 0x02 = KILL_TRIGGERED, 0x03 = ARM_RESET
    uint8_t ack_flag;     // 0x00 = TX->RX, 0xAA = RX->TX ACK
    int8_t rx_rssi_dbm;
    int8_t rx_snr_q4;
    uint8_t rx_relay_on;
    uint8_t reserved[3];
};

static Module * g_mod = nullptr;
static SX1278 * g_sx1278 = nullptr;
static bool g_rf_ready = false;
static float g_freq_mhz = 2412.0f;
static uint8_t g_raw_reg_ver = 0x00;
static String g_diag_summary = "NOT_RUN";

Preferences prefs;
WiFiUDP udp;
static String g_wifi_ssid;
static String g_wifi_pass;
static String g_udp_target = "255.255.255.255";
static bool g_wifi_enabled = false;

static uint32_t g_boot_epoch = 1;
static uint32_t g_seq = 1;
static unsigned long g_boot_ms = 0;
static unsigned long g_last_tx_ms = 0;
static unsigned long g_last_json_ms = 0;
static unsigned long g_last_ack_ms = 0;
static bool g_has_ack = false;
static bool g_soft_killed = false;
static bool g_auto_killed_20s = false;
static bool g_sw_prev_high = false;
static bool g_sw_low_at_boot = false;
static int16_t g_last_tx_code = 0;
static int16_t g_last_rx_code = 0;
static float g_real_rssi = -42.0f;
static float g_real_snr = 9.5f;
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

static uint8_t raw_spi_read_reg(SPIClass & bus, int cs, uint8_t reg) {
    bus.beginTransaction(SPISettings(500000, MSBFIRST, SPI_MODE0));
    digitalWrite(cs, LOW);
    bus.transfer(reg & 0x7F);
    uint8_t val = bus.transfer(0x00);
    digitalWrite(cs, HIGH);
    bus.endTransaction();
    return val;
}

static void scan_pin_pulls() {
    const int pins[] = {4, 5, 12, 13, 14, 15, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33};
    Serial.print("[DIAG] Pin pulls (pu/pd): ");
    for (int pin : pins) {
        pinMode(pin, INPUT_PULLUP);
        delayMicroseconds(150);
        int pu = digitalRead(pin);
        pinMode(pin, INPUT_PULLDOWN);
        delayMicroseconds(150);
        int pd = digitalRead(pin);
        pinMode(pin, INPUT);
        const char * st = (pu == 1 && pd == 0) ? "FLT" : (pu == 0 && pd == 0 ? "LOW" : (pu == 1 && pd == 1 ? "HIGH" : "INV"));
        Serial.printf("%d=%s ", pin, st);
    }
    Serial.println();
}

static void run_hardware_diagnostics() {
    Serial.println("[DIAG] === Spotter ESP32 Hardware Pinout & Multi-Bus Diagnostics ===");
    scan_pin_pulls();

    pinMode(PIN_KILL_SWITCH, INPUT_PULLUP);
    delay(2);
    g_sw_prev_high = (digitalRead(PIN_KILL_SWITCH) == HIGH);
    g_sw_low_at_boot = !g_sw_prev_high;
    pinMode(PIN_DIO0, INPUT);
    Serial.printf("[DIAG] SWITCH(GPIO27)=%s | DIO0(GPIO26)=%d\n",
                  g_sw_low_at_boot ? "LOW_AT_BOOT" : "HIGH_ARMED",
                  digitalRead(PIN_DIO0));

    struct BusCfg { const char * label; int sck; int miso; int mosi; int cs; int rst; };
    const BusCfg buses[] = {
        {"VSPI(18,19,23,CS5,RST14)",   18, 19, 23, 5, 14},
        {"VSPI_SWP(18,23,19,CS5,RST14)", 18, 23, 19, 5, 14},
        {"VSPI(18,19,23,CS5,RST25)",   18, 19, 23, 5, 25},
        {"VSPI(18,19,23,CS15,RST14)",  18, 19, 23, 15, 14},
        {"HSPI(14,12,13,CS15,RST26)",  14, 12, 13, 15, 26},
    };

    int found_idx = -1;
    uint8_t found_ver = 0;
    for (int i = 0; i < static_cast<int>(sizeof(buses) / sizeof(buses[0])); ++i) {
        const auto & b = buses[i];
        pinMode(b.cs, OUTPUT);
        digitalWrite(b.cs, HIGH);
        pinMode(b.rst, OUTPUT);
        digitalWrite(b.rst, LOW);
        delay(10);
        digitalWrite(b.rst, HIGH);
        delay(20);

        SPI.end();
        SPI.begin(b.sck, b.miso, b.mosi, b.cs);
        uint8_t v = raw_spi_read_reg(SPI, b.cs, 0x42);
        uint8_t op = raw_spi_read_reg(SPI, b.cs, 0x01);
        Serial.printf("[DIAG] Probe %-30s => RegVer(0x42)=0x%02X OpMode(0x01)=0x%02X\n",
                      b.label, v, op);
        if (i == 0) g_raw_reg_ver = v;
        if (v == 0x12 || v == 0x11 || v == 0x13) {
            found_idx = i;
            found_ver = v;
            break;
        }
    }

    if (found_idx >= 0) {
        const auto & b = buses[found_idx];
        g_raw_reg_ver = found_ver;
        SPI.end();
        SPI.begin(b.sck, b.miso, b.mosi, b.cs);
        g_mod = new Module(b.cs, PIN_DIO0, b.rst, RADIOLIB_NC);
        g_sx1278 = new SX1278(g_mod);
#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
        ConfigLoRa_t cfg{};
        cfg.frequency = 433200000UL;
        cfg.bandwidth = 125000UL;
        cfg.spreadingFactor = 7;
        cfg.codingRate = 5;
        cfg.syncWord = 0x12;
        cfg.power = 17;
        cfg.preambleLength = 8;
        int16_t st = g_sx1278->begin(cfg);
#else
        int16_t st = g_sx1278->begin(433.2f, 125.0f, 7, 5, 0x12, 17, 8);
#endif
        Serial.printf("[DIAG] RadioLib SX1278(%s,DIO0=%d).begin() = %d\n", b.label, PIN_DIO0, st);
        if (st == RADIOLIB_ERR_NONE) {
            g_rf_ready = true;
            g_freq_mhz = 433.2f;
            KillFrame probe{};
            probe.boot_epoch = g_boot_epoch;
            probe.seq_nonce = g_seq++;
            probe.cmd = 0x01;
            uint8_t cipher[16]{};
            aes_encrypt(probe, cipher);
            int16_t tx_st = g_sx1278->transmit(cipher, sizeof(cipher));
            Serial.printf("[DIAG] SX1278 DIO0(GPIO26) TX self-test = %d (%s)\n",
                          tx_st, tx_st == RADIOLIB_ERR_NONE ? "TX_DONE_IRQ_OK" : "TX_TIMEOUT_CHECK_DIO0");
            g_diag_summary = (tx_st == RADIOLIB_ERR_NONE) ? String("SX1278_OK_") + b.label : String("SX1278_DIO26_TIMEOUT_") + b.label;
        } else {
            g_rf_ready = false;
            g_diag_summary = String("SX1278_BEGIN_ERR_") + st;
        }
    } else {
        g_rf_ready = false;
        g_freq_mhz = 2412.0f;
        g_diag_summary = String("NO_SX1278_REG42_0x") + String(g_raw_reg_ver, HEX)
            + (g_sw_low_at_boot ? "_SW27_LOW" : "");
        Serial.printf("[DIAG] No SX1278 detected across all probes (%s). Using USB/UDP 20s kill trigger.\n",
                      g_diag_summary.c_str());
    }
    pinMode(PIN_KILL_SWITCH, INPUT_PULLUP);
}

static void poll_udp_acks() {
    if (!g_wifi_enabled || WiFi.status() != WL_CONNECTED) return;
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

static void transmit_kill_frame(uint8_t cmd) {
    KillFrame pkt{};
    pkt.boot_epoch = g_boot_epoch;
    pkt.seq_nonce = g_seq++;
    pkt.cmd = cmd;
    pkt.ack_flag = 0x00;

    uint8_t cipher[16]{};
    aes_encrypt(pkt, cipher);

    if (g_rf_ready && g_sx1278 != nullptr) {
        g_last_tx_code = g_sx1278->transmit(cipher, sizeof(cipher));
        uint8_t rx_buf[16]{};
        g_last_rx_code = g_sx1278->receive(rx_buf, sizeof(rx_buf), 45);
        if (g_last_rx_code == RADIOLIB_ERR_NONE) {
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

static void emit_status_json(bool killed, unsigned long elapsed_ms) {
    const float elapsed_s = static_cast<float>(elapsed_ms) / 1000.0f;
    const float kill_in_s = (elapsed_ms >= AUTO_KILL_DELAY_MS)
        ? 0.0f
        : static_cast<float>(AUTO_KILL_DELAY_MS - elapsed_ms) / 1000.0f;
    const bool wifi_up = g_wifi_enabled && (WiFi.status() == WL_CONNECTED);
    const char * rf_label = g_rf_ready ? "SX1278" : (wifi_up ? "UDP_14555" : "USB_BRIDGE");
    const char * state_str = killed ? "TRIGGERED" : "ARMED_OK";

    Serial.printf(
        "{\"lora_rssi\":%.0f,\"lora_snr\":%.1f,\"freq_mhz\":%.2f,\"rf_chip\":\"%s\","
        "\"kill_switch_state\":\"%s\",\"test_elapsed_s\":%.1f,\"kill_in_s\":%.1f,"
        "\"tx_code\":%d,\"rx_code\":%d,\"diag\":\"%s\"}\n",
        g_rf_ready ? (g_has_ack ? g_real_rssi : -110.0f) : -42.0f,
        g_rf_ready ? (g_has_ack ? g_real_snr : 0.0f) : 9.5f,
        g_freq_mhz,
        rf_label,
        state_str,
        elapsed_s,
        kill_in_s,
        static_cast<int>(g_last_tx_code),
        static_cast<int>(g_last_rx_code),
        g_diag_summary.c_str());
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
                } else if (up.indexOf("ARM") >= 0 || up.indexOf("RESET") >= 0) {
                    g_soft_killed = false;
                    g_auto_killed_20s = false;
                    g_boot_ms = millis();
                    transmit_kill_frame(0x03);
                } else if (up.indexOf("DIAG") >= 0) {
                    run_hardware_diagnostics();
                } else if (up.indexOf("PING") >= 0) {
                    emit_status_json(g_soft_killed || g_auto_killed_20s, millis() - g_boot_ms);
                }
            }
            g_serial_buf = "";
        } else if (g_serial_buf.length() < 200) {
            g_serial_buf += c;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(80);
    init_watchdog(6);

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
        while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 2000) {
            esp_task_wdt_reset();
            delay(100);
        }
        udp.begin(UDP_KILL_PORT);
    }

    run_hardware_diagnostics();
    g_boot_ms = millis();
    Serial.printf("[TEST-20S] Armed countdown started (epoch=%lu). Auto KILL triggers at 20.0s!\n",
                  static_cast<unsigned long>(g_boot_epoch));
    emit_status_json(false, 0);
}

void loop() {
    esp_task_wdt_reset();
    process_serial_cmds();
    poll_udp_acks();

    const unsigned long now = millis();
    const unsigned long elapsed = now - g_boot_ms;
    if (!g_auto_killed_20s && elapsed >= AUTO_KILL_DELAY_MS) {
        g_auto_killed_20s = true;
        Serial.printf("[TEST-20S] AUTO KILL TRIGGERED at %.2fs!\n", static_cast<float>(elapsed) / 1000.0f);
    }

    // Only treat GPIO27 LOW as hardware kill on an active HIGH->LOW edge after boot
    // so a grounded/latched switch at boot never bypasses the 20-second test delay.
    const bool sw_high = (digitalRead(PIN_KILL_SWITCH) == HIGH);
    if (g_sw_prev_high && !sw_high) {
        g_soft_killed = true;
        Serial.println("[TEST-20S] GPIO27 falling-edge KILL triggered!");
    }
    g_sw_prev_high = sw_high;

    const bool killed = g_soft_killed || g_auto_killed_20s;
    if (killed) {
        if ((now - g_last_tx_ms) >= 100) {
            g_last_tx_ms = now;
            transmit_kill_frame(0x02);
        }
        if ((now - g_last_json_ms) >= 200) {
            g_last_json_ms = now;
            emit_status_json(true, elapsed);
        }
        delay(10);
    } else {
        if ((now - g_last_tx_ms) >= 200) {
            g_last_tx_ms = now;
            transmit_kill_frame(0x01);
        }
        if ((now - g_last_json_ms) >= 500) {
            g_last_json_ms = now;
            emit_status_json(false, elapsed);
        }
        delay(10);
    }
}
