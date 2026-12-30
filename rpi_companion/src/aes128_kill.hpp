#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <tuple>
#include <vector>

namespace isdc {

extern const std::array<uint8_t, 16> kAesKey;

std::array<uint8_t, 16> aes128_encrypt_block(const std::array<uint8_t, 16>& block,
                                             const std::array<uint8_t, 16>& key = kAesKey);
std::array<uint8_t, 16> aes128_decrypt_block(const std::array<uint8_t, 16>& block,
                                             const std::array<uint8_t, 16>& key = kAesKey);

struct DecodedKillFrame {
    uint32_t epoch = 0;
    uint32_t nonce = 0;
    uint8_t cmd = 0;
    uint8_t ack_flag = 0;
};

std::optional<DecodedKillFrame> decode_kill_frame(const uint8_t* raw, size_t len);
std::array<uint8_t, 16> encode_kill_ack(uint32_t epoch, uint32_t nonce, uint8_t cmd,
                                        int rssi_dbm, double snr_db, int relay_on);

}  // namespace isdc
