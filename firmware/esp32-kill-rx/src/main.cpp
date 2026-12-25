// Airborne ESP32-S3 + SX1262 Kill Switch Receiver (IN865: 865.2 MHz, 1500 ms Dead-Man Cutoff)
// Fixes TX reboot lockout via (boot_epoch, seq_nonce) tuple & returns real ACK status to Spotter B.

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

static constexpr int PIN_PROPULSION_ENABLE = 5;  // LOW = Immediate Propulsion Cut
static constexpr unsigned long DEAD_MAN_MS = 1500;
SX1262 radio = new Module(10, 2, 3, 9);

static const uint8_t AES_KEY[16] = {
    0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
    0xAB, 0xF7, 0xCF, 0x4F, 0x3C, 0x4B, 0xE3, 0xF3
};

struct __attribute__((packed)) KillFrame {
    uint32_t boot_epoch;
    uint32_t seq_nonce;
    uint8_t cmd;          // 0x01 = ARMED_OK, 0x02 = KILL_TRIGGERED, 0x03 = ARM_RESET
    uint8_t ack_flag;
    int8_t rx_rssi_dbm;
    int8_t rx_snr_q4;
    uint8_t rx_relay_on;
    uint8_t reserved[3];
};

static volatile bool g_rx_flag = false;
static uint32_t g_last_boot_epoch = 0;
static uint32_t g_last_seq_nonce = 0;
static unsigned long g_last_heartbeat_ms = 0;
static unsigned long g_last_serial_report_ms = 0;
static bool g_latched_kill = false;
static int8_t g_last_rssi = -127;
static float g_last_snr = -20.0f;

void IRAM_ATTR on_dio1() { g_rx_flag = true; }

static void engage_hardware_cutoff() {
    g_latched_kill = true;
    digitalWrite(PIN_PROPULSION_ENABLE, LOW);
}

static bool is_fresh_frame(const KillFrame & pkt) {
    if (pkt.boot_epoch > g_last_boot_epoch) {
        return true;  // TX cleanly rebooted with higher persisted NVS epoch
    }
    return (pkt.boot_epoch == g_last_boot_epoch) && (pkt.seq_nonce > g_last_seq_nonce);
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_PROPULSION_ENABLE, OUTPUT);
    digitalWrite(PIN_PROPULSION_ENABLE, LOW);
    init_watchdog(3);

#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
    ConfigLoRa_t cfg{865200000UL, 250000UL, 7, 5, 0x12, 22, 8};
    if (radio.begin(cfg) != RADIOLIB_ERR_NONE) {
#else
    if (radio.begin(865.2, 250.0, 7, 5, 0x12, 22, 8) != RADIOLIB_ERR_NONE) {
#endif
        engage_hardware_cutoff();
        while (true) { delay(100); }
    }
    radio.setDio1Action(on_dio1);
    radio.startReceive();
    g_last_heartbeat_ms = millis();
}

void loop() {
    esp_task_wdt_reset();

    // Only enforce dead-man cutoff after pairing with TX (prevents boot lockout before TX starts)
    if (g_last_boot_epoch > 0 && (millis() - g_last_heartbeat_ms > DEAD_MAN_MS)) {
        engage_hardware_cutoff();
    }

    if (g_rx_flag) {
        g_rx_flag = false;
        uint8_t raw[16]{};
        if (radio.readData(raw, sizeof(raw)) == RADIOLIB_ERR_NONE) {
            KillFrame pkt{};
            mbedtls_aes_context aes;
            mbedtls_aes_init(&aes);
            mbedtls_aes_setkey_dec(&aes, AES_KEY, 128);
            mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_DECRYPT, raw, reinterpret_cast<uint8_t *>(&pkt));
            mbedtls_aes_free(&aes);

            if (pkt.ack_flag == 0x00 && is_fresh_frame(pkt)) {
                g_last_boot_epoch = pkt.boot_epoch;
                g_last_seq_nonce = pkt.seq_nonce;
                if (pkt.cmd == 0x02) {
                    engage_hardware_cutoff();
                } else if (pkt.cmd == 0x03) {
                    g_latched_kill = false;
                    g_last_heartbeat_ms = millis();
                    digitalWrite(PIN_PROPULSION_ENABLE, HIGH);
                } else if (pkt.cmd == 0x01 && !g_latched_kill) {
                    g_last_heartbeat_ms = millis();
                    digitalWrite(PIN_PROPULSION_ENABLE, HIGH);
                }

                // Send encrypted ACK carrying true measured RF link quality & relay state
                KillFrame ack{};
                ack.boot_epoch = pkt.boot_epoch;
                ack.seq_nonce = pkt.seq_nonce;
                ack.cmd = pkt.cmd;
                ack.ack_flag = 0xAA;
                ack.rx_rssi_dbm = static_cast<int8_t>(constrain(static_cast<int>(radio.getRSSI()), -127, 0));
                ack.rx_snr_q4 = static_cast<int8_t>(constrain(static_cast<int>(radio.getSNR() * 4.0f), -127, 127));
                ack.rx_relay_on = g_latched_kill ? 0 : 1;
                g_last_rssi = ack.rx_rssi_dbm;
                g_last_snr = radio.getSNR();

                uint8_t cipher[16]{};
                mbedtls_aes_init(&aes);
                mbedtls_aes_setkey_enc(&aes, AES_KEY, 128);
                mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, reinterpret_cast<const uint8_t *>(&ack), cipher);
                mbedtls_aes_free(&aes);
                radio.transmit(cipher, sizeof(cipher));
            }
        }
        radio.startReceive();
    }

    if (millis() - g_last_serial_report_ms >= 1000) {
        g_last_serial_report_ms = millis();
        const bool alive = (g_last_boot_epoch > 0)
            && (millis() - g_last_heartbeat_ms <= DEAD_MAN_MS)
            && !g_latched_kill;
        Serial.printf(
            "{\"lora_rssi\":%d,\"lora_snr\":%.1f,\"freq_mhz\":865.2,\"kill_switch_state\":\"%s\"}\n",
            static_cast<int>(g_last_rssi), g_last_snr, g_latched_kill ? "TRIGGERED" : (alive ? "ARMED_OK" : "UNKNOWN"));
    }
}
