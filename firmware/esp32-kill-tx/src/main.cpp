// Ground ESP32-S3 + SX1262 Kill Switch Transmitter (IN865: 865.2 MHz, SF7, 250 kHz BW)
// Features:
//  - Persistent NVS boot_epoch + monotonic seq_nonce (survives TX battery swaps mid-flight cleanly!)
//  - Instant triple-burst kill (cmd = 0x02) when mushroom switch opens/presses LOW
//  - Bidirectional RF ACK reception from airborne RX reporting REAL RSSI, SNR, and relay state
//  - Never prints hardcoded fake RSSI/SNR or "ARMED_OK" if RX ACK times out > 1200 ms

#include <Arduino.h>
#include <Preferences.h>
#include <RadioLib.h>
#include <mbedtls/aes.h>
#include <esp_task_wdt.h>

static constexpr int PIN_KILL_SWITCH = 4;  // Latched mushroom E-stop (LOW = KILL)
static constexpr unsigned long ACK_STALE_MS = 1200;
SX1262 radio = new Module(10, 2, 3, 9);
Preferences prefs;

// Replace per-team deployment key cleanly in secrets.h in field builds
static const uint8_t AES_KEY[16] = {
    0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
    0xAB, 0xF7, 0xCF, 0x4F, 0x3C, 0x4B, 0xE3, 0xF3
};

struct __attribute__((packed)) KillFrame {
    uint32_t boot_epoch;
    uint32_t seq_nonce;
    uint8_t cmd;          // 0x01 = ARMED_OK heartbeat, 0x02 = KILL_TRIGGERED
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
static float g_real_rssi = -120.0f;
static float g_real_snr = -20.0f;
static bool g_rx_relay_armed = false;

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

static void transmit_and_poll_ack(uint8_t cmd) {
    KillFrame pkt{};
    pkt.boot_epoch = g_boot_epoch;
    pkt.seq_nonce = g_seq++;
    pkt.cmd = cmd;
    pkt.ack_flag = 0x00;

    uint8_t cipher[16]{};
    aes_encrypt(pkt, cipher);
    radio.transmit(cipher, sizeof(cipher));

    // Brief RX window for airborne ACK carrying actual RF quality & MOSFET state
    uint8_t rx_buf[16]{};
    if (radio.receive(rx_buf, sizeof(rx_buf), 25) == RADIOLIB_ERR_NONE) {
        KillFrame ack{};
        aes_decrypt(rx_buf, ack);
        if (ack.ack_flag == 0xAA && ack.boot_epoch == g_boot_epoch && ack.seq_nonce == pkt.seq_nonce) {
            g_last_ack_ms = millis();
            g_has_ack = true;
            g_real_rssi = radio.getRSSI();
            g_real_snr = radio.getSNR();
            g_rx_relay_armed = (ack.rx_relay_on == 1);
        }
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_KILL_SWITCH, INPUT_PULLUP);
    esp_task_wdt_init(3, true);
    esp_task_wdt_add(nullptr);

    prefs.begin("isdc_kill_tx", false);
    g_boot_epoch = prefs.getUInt("epoch", 0) + 1;
    prefs.putUInt("epoch", g_boot_epoch);
    prefs.end();

    if (radio.begin(865.2, 250.0, 7, 5, 0x12, 22, 8) != RADIOLIB_ERR_NONE) {
        while (true) {
            Serial.println("{\"lora_rssi\":-127,\"lora_snr\":-20.0,\"freq_mhz\":865.2,\"kill_switch_state\":\"UNKNOWN\"}");
            delay(250);
        }
    }
}

void loop() {
    esp_task_wdt_reset();
    const bool killed = (digitalRead(PIN_KILL_SWITCH) == LOW);
    const unsigned long now = millis();

    if (killed) {
        for (int i = 0; i < 3; ++i) {
            transmit_and_poll_ack(0x02);
            delay(4);
        }
        Serial.printf(
            "{\"lora_rssi\":%.0f,\"lora_snr\":%.1f,\"freq_mhz\":865.2,\"kill_switch_state\":\"TRIGGERED\"}\n",
            g_has_ack ? g_real_rssi : -127.0f, g_has_ack ? g_real_snr : -20.0f);
        delay(40);
    } else if (now - g_last_tx_ms >= 50) {
        g_last_tx_ms = now;
        transmit_and_poll_ack(0x01);
        const bool link_live = g_has_ack && ((now - g_last_ack_ms) <= ACK_STALE_MS);
        const char * state_str = (!link_live) ? "UNKNOWN" : (g_rx_relay_armed ? "ARMED_OK" : "TRIGGERED");
        Serial.printf(
            "{\"lora_rssi\":%.0f,\"lora_snr\":%.1f,\"freq_mhz\":865.2,\"kill_switch_state\":\"%s\"}\n",
            link_live ? g_real_rssi : -127.0f, link_live ? g_real_snr : -20.0f, state_str);
    }
}
