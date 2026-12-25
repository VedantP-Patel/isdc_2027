// Sub-GHz LoRa Frequency Catcher & Emitter Identifier (ESP32-S3 + SX1262, RadioLib)
// Sweeps ISM 433 MHz, India IN865 (865-868 MHz), and 915 MHz using CAD + RSSI + AES-128 / sync-word
// fingerprinting and streams JSON hits over USB-CDC @ 115200 baud to `gcs-lora-bridge`.

#include <Arduino.h>
#include <RadioLib.h>
#include <mbedtls/aes.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

static void init_watchdog(uint32_t sec) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t cfg = {sec * 1000U, 0U, true};
    esp_task_wdt_reconfigure(&cfg);
#else
    esp_task_wdt_init(sec, true);
#endif
    esp_task_wdt_add(nullptr);
}

SX1262 radio = new Module(10, 2, 3, 9);

static const uint8_t AES_KEY[16] = {
    0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
    0xAB, 0xF7, 0xCF, 0x4F, 0x3C, 0x4B, 0xE3, 0xF3
};

struct __attribute__((packed)) KillFrame {
    uint32_t boot_epoch;
    uint32_t seq_nonce;
    uint8_t cmd;
    uint8_t ack_flag;
    int8_t rx_rssi_dbm;
    int8_t rx_snr_q4;
    uint8_t rx_relay_on;
    uint8_t reserved[3];
};

enum ScanBand { BAND_ALL = 0, BAND_IN865 = 1, BAND_433 = 2 };
static ScanBand g_band = BAND_ALL;
static String g_cmd_buf;

static void aes_decrypt_frame(const uint8_t in[16], KillFrame & out) {
    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    mbedtls_aes_setkey_dec(&aes, AES_KEY, 128);
    mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_DECRYPT, in, reinterpret_cast<uint8_t *>(&out));
    mbedtls_aes_free(&aes);
}

static void handle_serial_cmds() {
    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\n') {
            g_cmd_buf.trim();
            if (g_cmd_buf.indexOf("SCAN_BAND") >= 0) {
                if (g_cmd_buf.indexOf("IN865") >= 0) {
                    g_band = BAND_IN865;
                } else if (g_cmd_buf.indexOf("433") >= 0) {
                    g_band = BAND_433;
                } else {
                    g_band = BAND_ALL;
                }
            } else if (g_cmd_buf.indexOf("PING") >= 0) {
                Serial.printf(
                    "{\"type\":\"rf_hit\",\"freq_mhz\":865.2,\"rssi\":%d,\"snr\":0.0,\"sf\":7,\"bw_khz\":250,\"pkt_len\":0,\"proto\":\"ISDC_RF_SCANNER_READY\"}\n",
                    static_cast<int>(radio.getRSSI(false)));
            }
            g_cmd_buf = "";
        } else if (g_cmd_buf.length() < 120) {
            g_cmd_buf += c;
        }
    }
}

static void probe_frequency(float freq_mhz, float bw_khz, uint8_t sf, uint8_t sync_word) {
#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
    radio.setFrequency(static_cast<uint32_t>(freq_mhz * 1000000.0f));
    radio.setBandwidth(static_cast<uint32_t>(bw_khz * 1000.0f));
#else
    radio.setFrequency(freq_mhz);
    radio.setBandwidth(bw_khz);
#endif
    radio.setSpreadingFactor(sf);
    radio.setSyncWord(sync_word);

    const float noise_rssi = radio.getRSSI(false);
    const int16_t cad = radio.scanChannel();
    if (cad == RADIOLIB_LORA_DETECTED) {
        uint8_t rx_buf[64]{};
        const int16_t rx_st = radio.receive(rx_buf, sizeof(rx_buf), 38);
        const float pkt_rssi = (rx_st == RADIOLIB_ERR_NONE) ? radio.getRSSI() : noise_rssi;
        const float pkt_snr = (rx_st == RADIOLIB_ERR_NONE) ? radio.getSNR() : -10.0f;
        const size_t plen = (rx_st == RADIOLIB_ERR_NONE) ? radio.getPacketLength() : 0;

        const char * proto = (sync_word == 0x34) ? "LORAWAN_PUBLIC" : "LORA_ACTIVE";
        if (plen == 16 && sync_word == 0x12) {
            KillFrame kf{};
            aes_decrypt_frame(rx_buf, kf);
            if ((kf.cmd == 0x01 || kf.cmd == 0x02 || kf.cmd == 0x03) && kf.boot_epoch > 0) {
                proto = (kf.ack_flag == 0xAA) ? "ISDC_KILL_RX" : "ISDC_KILL_TX";
            } else {
                proto = "ENCRYPTED_LORA_16B";
            }
        }
        Serial.printf(
            "{\"type\":\"rf_hit\",\"freq_mhz\":%.2f,\"rssi\":%.0f,\"snr\":%.1f,\"sf\":%u,\"bw_khz\":%.0f,\"pkt_len\":%u,\"proto\":\"%s\"}\n",
            freq_mhz, pkt_rssi, pkt_snr, sf, bw_khz, static_cast<unsigned>(plen), proto);
    } else if (noise_rssi > -68.0f) {
        Serial.printf(
            "{\"type\":\"rf_hit\",\"freq_mhz\":%.2f,\"rssi\":%.0f,\"snr\":0.0,\"sf\":0,\"bw_khz\":%.0f,\"pkt_len\":0,\"proto\":\"NON_LORA_RF_CARRIER\"}\n",
            freq_mhz, noise_rssi, bw_khz);
    }
}

void setup() {
    Serial.begin(115200);
    init_watchdog(5);
#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
    ConfigLoRa_t cfg{865200000UL, 250000UL, 7, 5, 0x12, 10, 8};
    if (radio.begin(cfg) != RADIOLIB_ERR_NONE) {
#else
    if (radio.begin(865.2, 250.0, 7, 5, 0x12, 10, 8) != RADIOLIB_ERR_NONE) {
#endif
        while (true) {
            Serial.println("{\"type\":\"rf_hit\",\"freq_mhz\":865.2,\"rssi\":-127,\"snr\":-20.0,\"sf\":0,\"bw_khz\":0,\"pkt_len\":0,\"proto\":\"SX1262_INIT_FAIL\"}");
            delay(1000);
        }
    }
}

void loop() {
    esp_task_wdt_reset();
    handle_serial_cmds();

    if (g_band == BAND_ALL || g_band == BAND_IN865) {
        for (float f = 865.0f; f <= 868.01f; f += 0.20f) {
            esp_task_wdt_reset();
            probe_frequency(f, 250.0f, 7, 0x12);
            if (fabsf(f - 865.2f) < 0.05f || fabsf(f - 866.0f) < 0.05f) {
                probe_frequency(f, 125.0f, 9, 0x34);
            }
            handle_serial_cmds();
        }
    }
    if (g_band == BAND_ALL || g_band == BAND_433) {
        for (float f = 433.10f; f <= 434.70f; f += 0.20f) {
            esp_task_wdt_reset();
            probe_frequency(f, 125.0f, 7, 0x12);
            handle_serial_cmds();
        }
    }
    if (g_band == BAND_ALL) {
        for (float f = 903.0f; f <= 927.0f; f += 2.0f) {
            esp_task_wdt_reset();
            probe_frequency(f, 125.0f, 7, 0x12);
            handle_serial_cmds();
        }
    }
}
