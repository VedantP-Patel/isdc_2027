// Airborne Drone LoRa Kill Switch Receiver (Pure 433.2 MHz LoRa RF -> RPi 5 USB Serial + GPIO27)
// Classic ESP32 + SX1278 exact same SPI pinout as Spotter:
//  - SCK=18, MISO=19, MOSI=23, NSS/CS=5, RST=14, DIO0=26, Status LED=GPIO2
//  - GPIO27 = Discrete kill output (LOW=Safe/ARMED_OK, HIGH=KILL_TRIGGERED)
//  - Blue LED (GPIO2): 5Hz = NO LoRa SPI, 1Hz = waiting for Spotter, Solid ON = paired ARMED_OK, Triple-pulse = KILL
//  - USB Serial @ 115200 emits {"role":"ISDC_LORA_RX",...} for RPi 5 isdc_lora_kill.py

#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>
#include <mbedtls/aes.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

static constexpr int PIN_SCK = 18;
static constexpr int PIN_MISO = 19;
static constexpr int PIN_MOSI = 23;
static constexpr int PIN_CS = 5;
static constexpr int PIN_DIO0 = 26;
static constexpr int PIN_RST = 14;
static constexpr int PIN_LED = 2;
static constexpr int PIN_KILL_OUT = 27;  // HIGH = KILL_TRIGGERED, LOW = Safe
static constexpr unsigned long DEAD_MAN_MS = 2500;

enum RadioKind { RADIO_NONE = 0, RADIO_SX1278_433 = 1, RADIO_SX1262_865 = 2 };

static Module * g_mod = nullptr;
static SX1278 * g_sx1278 = nullptr;
static SX1262 * g_sx1262 = nullptr;
static RadioKind g_radio_kind = RADIO_NONE;
static float g_freq_mhz = 433.2f;
static uint8_t g_last_reg42 = 0x00;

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

static volatile bool g_rx_flag = false;
static uint32_t g_last_epoch = 0;
static uint32_t g_last_nonce = 0;
static bool g_has_resync_cand = false;
static uint32_t g_resync_epoch = 0;
static uint32_t g_resync_nonce = 0;
static bool g_has_rx = false;
static bool g_killed = false;
static unsigned long g_last_rx_ms = 0;
static unsigned long g_last_report_ms = 0;
static unsigned long g_last_probe_ms = 0;
static float g_last_rssi = -127.0f;
static float g_last_snr = -20.0f;

void IRAM_ATTR on_dio_rx() { g_rx_flag = true; }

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
        default: return "NO_LORA_SPI_FAIL";
    }
}

static uint8_t raw_spi_read_reg(int cs, uint8_t reg, uint32_t spi_hz = 500000) {
    SPI.beginTransaction(SPISettings(spi_hz, MSBFIRST, SPI_MODE0));
    digitalWrite(cs, LOW);
    SPI.transfer(reg & 0x7F);
    uint8_t val = SPI.transfer(0x00);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();
    return val;
}

static uint8_t bitbang_spi_read_reg_ex(
    int sck, int miso, int mosi, int cs, int rst, uint8_t reg, int miso_mode = INPUT) {
    pinMode(cs, OUTPUT);
    digitalWrite(cs, HIGH);
    pinMode(sck, OUTPUT);
    digitalWrite(sck, LOW);
    pinMode(mosi, OUTPUT);
    digitalWrite(mosi, LOW);
    pinMode(miso, miso_mode);
    if (rst >= 0) {
        pinMode(rst, OUTPUT);
        digitalWrite(rst, LOW);
        delay(10);
        digitalWrite(rst, HIGH);
        delay(20);
    }
    digitalWrite(cs, LOW);
    uint8_t rx = 0;
    for (int b = 0; b < 2; ++b) {
        uint8_t tx = (b == 0) ? (reg & 0x7F) : 0x00;
        rx = 0;
        for (int bit = 7; bit >= 0; --bit) {
            digitalWrite(mosi, (tx >> bit) & 1);
            delayMicroseconds(10);
            digitalWrite(sck, HIGH);
            rx = (rx << 1) | (digitalRead(miso) & 1);
            delayMicroseconds(10);
            digitalWrite(sck, LOW);
        }
    }
    digitalWrite(cs, HIGH);
    return rx;
}

static uint8_t bitbang_spi_read_reg42(int sck, int miso, int mosi, int cs, int rst) {
    return bitbang_spi_read_reg_ex(sck, miso, mosi, cs, rst, 0x42, INPUT);
}

static const char * probe_pin_state(int pin) {
    pinMode(pin, INPUT_PULLDOWN);
    delayMicroseconds(60);
    int pd = digitalRead(pin);
    pinMode(pin, INPUT_PULLUP);
    delayMicroseconds(60);
    int pu = digitalRead(pin);
    pinMode(pin, (pin == PIN_KILL_OUT) ? OUTPUT : INPUT);
    if (pin == PIN_KILL_OUT) {
        digitalWrite(pin, g_killed ? HIGH : LOW);
    }
    if (pd == HIGH && pu == HIGH) return "HIGH";
    if (pd == LOW && pu == LOW) return "LOW";
    return "FLT";
}

static void print_pin_pull_diag() {
    const int pins[] = {4, 5, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 32, 33};
    const char * names[] = {
        "G4", "CS5", "G12", "G13", "RST14", "G15", "G16", "G17",
        "SCK18", "MISO19", "G21", "G22", "MOSI23", "G25", "DIO26", "G32", "G33"
    };
    String msg = "[LORA-RX-DIAG] pulls:";
    for (int i = 0; i < 17; ++i) {
        msg += " ";
        msg += names[i];
        msg += "=";
        msg += probe_pin_state(pins[i]);
    }
    Serial.println(msg);
}

#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
static ConfigLoRa_t make_lora_cfg(
    float freq_mhz, float bw_khz, uint8_t sf, uint8_t cr, uint8_t sync, int8_t pwr, uint16_t pre) {
    ConfigLoRa_t cfg{};
    cfg.frequency = static_cast<uint32_t>(freq_mhz * 1000000.0f);
    cfg.bandwidth = static_cast<uint32_t>(bw_khz * 1000.0f);
    cfg.spreadingFactor = sf;
    cfg.codingRate = cr;
    cfg.syncWord = sync;
    cfg.power = pwr;
    cfg.preambleLength = pre;
    return cfg;
}
#define RADIO_BEGIN_LORA(r, f, bw, sf, cr, sy, pw, pr) (r)->begin(make_lora_cfg((f), (bw), (sf), (cr), (sy), (pw), (pr)))
#else
#define RADIO_BEGIN_LORA(r, f, bw, sf, cr, sy, pw, pr) (r)->begin((f), (bw), (sf), (cr), (sy), (pw), (pr))
#endif

static void probe_lora_hardware() {
#if CONFIG_IDF_TARGET_ESP32S3
    {
        Module * m = new Module(10, 2, 3, 9);
        SX1262 * r = new SX1262(m);
        if (RADIO_BEGIN_LORA(r, 865.2f, 250.0f, 7, 5, 0x12, 22, 8) == RADIOLIB_ERR_NONE) {
            r->setDio1Action(on_dio_rx);
            r->startReceive();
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
    struct PinCfg { int sck; int miso; int mosi; int cs; int dio0; int rst; };
    const PinCfg cands[] = {
        {PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS, PIN_DIO0, PIN_RST},
        {PIN_SCK, PIN_MOSI, PIN_MISO, PIN_CS, PIN_DIO0, PIN_RST},
        {PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS, PIN_DIO0, -1},
        {PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS, PIN_DIO0, 25},
        {PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS, PIN_DIO0, 22},
        {PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS, PIN_DIO0, 4},
        {PIN_SCK, 21, PIN_MOSI, PIN_CS, PIN_DIO0, PIN_RST},
        {PIN_SCK, PIN_MISO, 22, PIN_CS, PIN_DIO0, PIN_RST},
        {PIN_SCK, PIN_MISO, PIN_MOSI, 15, PIN_DIO0, PIN_RST},
        {14, 12, 13, 15, PIN_DIO0, 25},
    };
    g_last_reg42 = 0x00;
    SPI.end();
    uint8_t bb_pd = bitbang_spi_read_reg_ex(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS, PIN_RST, 0x42, INPUT_PULLDOWN);
    uint8_t bb_pu = bitbang_spi_read_reg_ex(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS, -1, 0x42, INPUT_PULLUP);
    uint8_t bb_7f = bitbang_spi_read_reg_ex(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS, -1, 0x7F, INPUT);
    String scan_log = "[LORA-RX-SCAN] bb_pd=0x" + String(bb_pd, HEX) + " bb_pu=0x" + String(bb_pu, HEX)
        + " reg7F=0x" + String(bb_7f, HEX);
    for (int idx = 0; idx < static_cast<int>(sizeof(cands) / sizeof(cands[0])); ++idx) {
        const auto & p = cands[idx];
        esp_task_wdt_reset();
        if (p.rst >= 0) {
            pinMode(p.rst, OUTPUT);
            digitalWrite(p.rst, LOW);
            delay(10);
            digitalWrite(p.rst, HIGH);
            delay(15);
        }
        SPI.end();
        SPI.begin(p.sck, p.miso, p.mosi, -1);
        pinMode(p.cs, OUTPUT);
        digitalWrite(p.cs, HIGH);
        uint8_t rv = raw_spi_read_reg(p.cs, 0x42, 500000);
        if (rv != 0x12 && rv != 0x11 && rv != 0x13) {
            delay(5);
            rv = raw_spi_read_reg(p.cs, 0x42, 200000);
        }
        if (idx == 0) g_last_reg42 = rv;
        scan_log += " #" + String(idx) + "(CS" + String(p.cs) + "/RST" + String(p.rst) + ")=0x" + String(rv, HEX);
        if (rv != 0x12 && rv != 0x11 && rv != 0x13 && idx > 0) {
            continue;
        }
        uint32_t mod_rst = (p.rst >= 0) ? static_cast<uint32_t>(p.rst) : RADIOLIB_NC;
        Module * m = new Module(static_cast<uint32_t>(p.cs), static_cast<uint32_t>(p.dio0), mod_rst, RADIOLIB_NC);
        SX1278 * r = new SX1278(m);
        int16_t rc = RADIO_BEGIN_LORA(r, 433.2f, 125.0f, 7, 5, 0x12, 17, 8);
        if (rc == RADIOLIB_ERR_NONE) {
            r->setDio0Action(on_dio_rx, RISING);
            r->startReceive();
            g_mod = m;
            g_sx1278 = r;
            g_radio_kind = RADIO_SX1278_433;
            g_freq_mhz = 433.2f;
            g_last_reg42 = (rv == 0x12 || rv == 0x11 || rv == 0x13) ? rv : 0x12;
            Serial.printf("[LORA-RX] Locked SX1278 @ 433.2MHz (CS=%d RST=%d DIO0=%d Reg42=0x%02X)\n",
                          p.cs, p.rst, p.dio0, g_last_reg42);
            return;
        }
        if (idx == 0) {
            scan_log += "(rc=" + String(rc) + ")";
        }
        delete r;
        delete m;
    }
    // Try all 24 permutations of {18, 19, 23, 5} with RST=14 or -1 in case any SPI wires are swapped
    const int spi4[4] = {18, 19, 23, 5};
    for (int i0 = 0; i0 < 4; ++i0) {
        for (int i1 = 0; i1 < 4; ++i1) {
            if (i1 == i0) continue;
            for (int i2 = 0; i2 < 4; ++i2) {
                if (i2 == i0 || i2 == i1) continue;
                int i3 = 6 - i0 - i1 - i2;
                int psck = spi4[i0], pmiso = spi4[i1], pmosi = spi4[i2], pcs = spi4[i3];
                for (int rpin : {14, -1}) {
                    esp_task_wdt_reset();
                    uint8_t v1 = bitbang_spi_read_reg42(psck, pmiso, pmosi, pcs, rpin);
                    uint8_t v2 = (v1 == 0x12 || v1 == 0x11 || v1 == 0x13)
                        ? bitbang_spi_read_reg42(psck, pmiso, pmosi, pcs, -1) : 0x00;
                    if (v1 == v2 && (v1 == 0x12 || v1 == 0x11 || v1 == 0x13)) {
                        SPI.end();
                        SPI.begin(psck, pmiso, pmosi, -1);
                        pinMode(pcs, OUTPUT);
                        digitalWrite(pcs, HIGH);
                        uint32_t mod_rst = (rpin >= 0) ? static_cast<uint32_t>(rpin) : RADIOLIB_NC;
                        Module * m = new Module(static_cast<uint32_t>(pcs), PIN_DIO0, mod_rst, RADIOLIB_NC);
                        SX1278 * r = new SX1278(m);
                        if (RADIO_BEGIN_LORA(r, 433.2f, 125.0f, 7, 5, 0x12, 17, 8) == RADIOLIB_ERR_NONE) {
                            r->setDio0Action(on_dio_rx, RISING);
                            r->startReceive();
                            g_mod = m;
                            g_sx1278 = r;
                            g_radio_kind = RADIO_SX1278_433;
                            g_freq_mhz = 433.2f;
                            g_last_reg42 = v1;
                            Serial.printf("[LORA-RX] Perm-Locked SX1278 SCK=%d MISO=%d MOSI=%d CS=%d RST=%d Reg42=0x%02X\n",
                                          psck, pmiso, pmosi, pcs, rpin, v1);
                            return;
                        }
                        delete r;
                        delete m;
                    }
                }
            }
        }
    }
    // Broad 17-GPIO CS->MISO reactivity & (SCK, MOSI) discovery (<50 ms)
    const int safe_gpios[17] = {4, 5, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 32, 33};
    int cand_cs[4] = {5, -1, -1, -1};
    int cand_miso[4] = {19, -1, -1, -1};
    int n_pairs = 1;
    for (int p : safe_gpios) pinMode(p, INPUT_PULLUP);
    delayMicroseconds(40);
    uint32_t base_hi = 0;
    for (int i = 0; i < 17; ++i) {
        if (digitalRead(safe_gpios[i]) == HIGH) base_hi |= (1UL << i);
    }
    for (int ci = 0; ci < 17 && n_pairs < 4; ++ci) {
        int pcs = safe_gpios[ci];
        pinMode(pcs, OUTPUT);
        digitalWrite(pcs, LOW);
        delayMicroseconds(30);
        for (int mi = 0; mi < 17 && n_pairs < 4; ++mi) {
            if (mi == ci) continue;
            if ((base_hi & (1UL << mi)) && digitalRead(safe_gpios[mi]) == LOW) {
                scan_log += " CS" + String(pcs) + "->M" + String(safe_gpios[mi]);
                cand_cs[n_pairs] = pcs;
                cand_miso[n_pairs] = safe_gpios[mi];
                n_pairs++;
            }
        }
        pinMode(pcs, INPUT_PULLUP);
    }
    for (int pair_i = 0; pair_i < n_pairs; ++pair_i) {
        int pcs = cand_cs[pair_i], pmiso = cand_miso[pair_i];
        for (int psck : safe_gpios) {
            if (psck == pcs || psck == pmiso) continue;
            for (int pmosi : safe_gpios) {
                if (pmosi == pcs || pmosi == pmiso || pmosi == psck) continue;
                esp_task_wdt_reset();
                pinMode(pcs, OUTPUT); digitalWrite(pcs, HIGH);
                pinMode(psck, OUTPUT); digitalWrite(psck, LOW);
                pinMode(pmosi, OUTPUT); digitalWrite(pmosi, LOW);
                pinMode(pmiso, INPUT);
                digitalWrite(pcs, LOW);
                uint8_t rx = 0;
                for (int b = 0; b < 2; ++b) {
                    uint8_t tx = (b == 0) ? 0x42 : 0x00;
                    rx = 0;
                    for (int bit = 7; bit >= 0; --bit) {
                        digitalWrite(pmosi, (tx >> bit) & 1);
                        delayMicroseconds(2);
                        digitalWrite(psck, HIGH);
                        rx = (rx << 1) | (digitalRead(pmiso) & 1);
                        delayMicroseconds(2);
                        digitalWrite(psck, LOW);
                    }
                }
                digitalWrite(pcs, HIGH);
                if (rx == 0x12 || rx == 0x11 || rx == 0x13) {
                    uint8_t v2 = bitbang_spi_read_reg42(psck, pmiso, pmosi, pcs, -1);
                    if (v2 == rx) {
                        SPI.end();
                        SPI.begin(psck, pmiso, pmosi, -1);
                        pinMode(pcs, OUTPUT);
                        digitalWrite(pcs, HIGH);
                        Module * m = new Module(static_cast<uint32_t>(pcs), PIN_DIO0, RADIOLIB_NC, RADIOLIB_NC);
                        SX1278 * r = new SX1278(m);
                        if (RADIO_BEGIN_LORA(r, 433.2f, 125.0f, 7, 5, 0x12, 17, 8) == RADIOLIB_ERR_NONE) {
                            r->setDio0Action(on_dio_rx, RISING);
                            r->startReceive();
                            g_mod = m;
                            g_sx1278 = r;
                            g_radio_kind = RADIO_SX1278_433;
                            g_freq_mhz = 433.2f;
                            g_last_reg42 = v2;
                            Serial.printf("[LORA-RX] Auto-Locked SX1278 SCK=%d MISO=%d MOSI=%d CS=%d Reg42=0x%02X\n",
                                          psck, pmiso, pmosi, pcs, v2);
                            return;
                        }
                        delete r;
                        delete m;
                    }
                }
                pinMode(psck, INPUT);
                pinMode(pmosi, INPUT);
            }
        }
    }
    g_radio_kind = RADIO_NONE;
    g_freq_mhz = 433.2f;
    print_pin_pull_diag();
    Serial.println(scan_log);
}

static bool is_fresh_frame(uint32_t epoch, uint32_t nonce, unsigned long now) {
    if (epoch > g_last_epoch) {
        g_has_resync_cand = false;
        return true;
    }
    if (epoch == g_last_epoch && nonce > g_last_nonce) {
        g_has_resync_cand = false;
        return true;
    }
    const bool link_lost = !g_has_rx || ((now - g_last_rx_ms) > DEAD_MAN_MS);
    if (link_lost && epoch > 0) {
        if (g_has_resync_cand && g_resync_epoch == epoch && nonce > g_resync_nonce) {
            g_has_resync_cand = false;
            return true;
        }
        g_has_resync_cand = true;
        g_resync_epoch = epoch;
        g_resync_nonce = nonce;
    }
    return false;
}

static inline bool rx_link_live(unsigned long t) {
    return (g_radio_kind != RADIO_NONE) && g_has_rx && (t >= g_last_rx_ms ? (t - g_last_rx_ms) : 0UL) <= DEAD_MAN_MS;
}

static void emit_rx_json(unsigned long now) {
    const bool rf_present = (g_radio_kind != RADIO_NONE);
    const bool link_live = rx_link_live(now);
    const char * state_str = !rf_present
        ? "NO_LORA"
        : (g_killed ? "TRIGGERED" : (link_live ? "ARMED_OK" : "UNKNOWN"));
    const float rssi = link_live ? g_last_rssi : -127.0f;
    const float snr = link_live ? g_last_snr : -20.0f;
    Serial.printf(
        "{\"role\":\"ISDC_LORA_RX\",\"rf_chip\":\"%s\",\"freq_mhz\":%.2f,"
        "\"lora_rssi\":%.0f,\"lora_snr\":%.1f,\"kill_switch_state\":\"%s\",\"reg42\":\"0x%02X\"}\n",
        rf_chip_label(), g_freq_mhz, rssi, snr, state_str, g_last_reg42);
}

static void update_status_led(unsigned long now) {
    if (g_radio_kind == RADIO_NONE) {
        // Fast 5Hz blink = no SX1278 SPI chip
        digitalWrite(PIN_LED, ((now / 100UL) % 2UL) ? HIGH : LOW);
        return;
    }
    const bool link_live = rx_link_live(now);
    if (g_killed) {
        // Rapid triple-pulse while KILL active
        const unsigned long ph = now % 600UL;
        const bool on = (ph < 80UL) || (ph >= 160UL && ph < 240UL) || (ph >= 320UL && ph < 400UL);
        digitalWrite(PIN_LED, on ? HIGH : LOW);
    } else if (link_live) {
        // Solid ON = paired with Spotter over 433.2 MHz LoRa RF
        digitalWrite(PIN_LED, HIGH);
    } else {
        // Slow 1Hz blink = radio healthy, waiting for Spotter packets
        digitalWrite(PIN_LED, ((now / 500UL) % 2UL) ? HIGH : LOW);
    }
}

static void handle_rx_packet(const uint8_t raw[16], float rssi, float snr, unsigned long now) {
    KillFrame pkt{};
    aes_decrypt(raw, pkt);
    if (pkt.ack_flag != 0x00 || pkt.boot_epoch == 0) {
        return;
    }
    if (pkt.cmd != 0x01 && pkt.cmd != 0x02 && pkt.cmd != 0x03) {
        return;
    }
    if (!is_fresh_frame(pkt.boot_epoch, pkt.seq_nonce, now)) {
        return;
    }

    g_last_epoch = pkt.boot_epoch;
    g_last_nonce = pkt.seq_nonce;
    const bool prev_killed = g_killed;
    const bool prev_rx = g_has_rx;
    g_has_rx = true;
    g_last_rx_ms = now;
    g_last_rssi = rssi;
    g_last_snr = snr;

    if (pkt.cmd == 0x02) {
        g_killed = true;
    } else if (pkt.cmd == 0x03) {
        g_killed = false;
    }
    digitalWrite(PIN_KILL_OUT, g_killed ? HIGH : LOW);

    // Give Spotter TX ~3 ms to enter receive(120 ms) before sending encrypted ACK back
    delay(3);
    KillFrame ack{};
    ack.boot_epoch = pkt.boot_epoch;
    ack.seq_nonce = pkt.seq_nonce;
    ack.cmd = pkt.cmd;
    ack.ack_flag = 0xAA;
    ack.rx_rssi_dbm = static_cast<int8_t>(constrain(static_cast<int>(rssi), -127, 0));
    ack.rx_snr_q4 = static_cast<int8_t>(constrain(static_cast<int>(snr * 4.0f), -127, 127));
    ack.rx_relay_on = g_killed ? 0 : 1;

    uint8_t cipher[16]{};
    aes_encrypt(ack, cipher);
    if (g_radio_kind == RADIO_SX1278_433 && g_sx1278 != nullptr) {
        if (g_sx1278->startTransmit(cipher, sizeof(cipher)) == RADIOLIB_ERR_NONE) {
            const unsigned long t0 = millis();
            while ((millis() - t0) < 160 && (g_sx1278->getIRQFlags() & 0x08) == 0) {
                delay(1);
            }
            g_sx1278->finishTransmit();
        }
        g_sx1278->startReceive();
    } else if (g_radio_kind == RADIO_SX1262_865 && g_sx1262 != nullptr) {
        g_sx1262->transmit(cipher, sizeof(cipher));
        g_sx1262->startReceive();
    }

    if (g_killed != prev_killed || !prev_rx) {
        emit_rx_json(now);
        g_last_report_ms = now;
    }
}

void setup() {
    Serial.begin(115200);
    delay(50);
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LOW);
    pinMode(PIN_KILL_OUT, OUTPUT);
    digitalWrite(PIN_KILL_OUT, LOW);
    init_watchdog(5);

    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);
    pinMode(PIN_CS, OUTPUT);
    digitalWrite(PIN_CS, HIGH);
    probe_lora_hardware();
    g_last_probe_ms = millis();
    emit_rx_json(g_last_probe_ms);
    Serial.flush();
}

void loop() {
    esp_task_wdt_reset();
    const unsigned long now = millis();

    if (g_radio_kind == RADIO_NONE && (now - g_last_probe_ms) >= 5000) {
        g_last_probe_ms = now;
        probe_lora_hardware();
    }

    // Check interrupt flag OR fallback IRQ RxDone polling (resilient even if DIO0 wire is loose)
    bool irq_ready = g_rx_flag;
    if (!irq_ready && g_radio_kind == RADIO_SX1278_433 && g_sx1278 != nullptr) {
        if ((g_sx1278->getIRQFlags() & 0x40) != 0) {
            irq_ready = true;
        }
    }
    if (irq_ready) {
        g_rx_flag = false;
        uint8_t raw[16]{};
        if (g_radio_kind == RADIO_SX1278_433 && g_sx1278 != nullptr) {
            if (g_sx1278->readData(raw, sizeof(raw)) == RADIOLIB_ERR_NONE) {
                handle_rx_packet(raw, g_sx1278->getRSSI(), g_sx1278->getSNR(), millis());
            } else {
                g_sx1278->startReceive();
            }
        } else if (g_radio_kind == RADIO_SX1262_865 && g_sx1262 != nullptr) {
            if (g_sx1262->readData(raw, sizeof(raw)) == RADIOLIB_ERR_NONE) {
                handle_rx_packet(raw, g_sx1262->getRSSI(), g_sx1262->getSNR(), millis());
            } else {
                g_sx1262->startReceive();
            }
        }
    }

    // Link-loss dead-man clear (>2.5 s silence): forget TRIGGERED/ARMED_OK -> UNKNOWN
    const unsigned long cur = millis();
    if (g_has_rx && (cur >= g_last_rx_ms) && ((cur - g_last_rx_ms) > DEAD_MAN_MS)) {
        g_has_rx = false;
        g_killed = false;
        g_has_resync_cand = false;
        digitalWrite(PIN_KILL_OUT, LOW);
        emit_rx_json(cur);
        g_last_report_ms = cur;
    }

    update_status_led(cur);

    if (cur >= g_last_report_ms && (cur - g_last_report_ms) >= 100) {
        g_last_report_ms = cur;
        emit_rx_json(cur);
    }
    delay(2);
}
