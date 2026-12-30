#include "mavlink_uart.hpp"
#include "activity_logger.hpp"
#include "common.hpp"

#include <arpa/inet.h>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <netinet/in.h>
#include <sstream>
#include <sys/select.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace fs = std::filesystem;

namespace isdc {

namespace {

int mav_crc_extra(uint32_t msg_id) {
    switch (msg_id) {
        case 0: return 50;
        case 1: return 124;
        case 2: return 137;
        case 11: return 89;
        case 24: return 24;
        case 27: return 144;
        case 29: return 115;
        case 30: return 39;
        case 33: return 104;
        case 35: return 244;
        case 65: return 118;
        case 66: return 148;
        case 74: return 20;
        case 76: return 152;
        case 77: return 143;
        case 116: return 76;
        case 125: return 203;
        case 137: return 195;
        case 147: return 154;
        case 163: return 127;
        case 165: return 21;
        case 168: return 1;
        case 193: return 71;
        case 241: return 90;
        case 245: return 130;
        case 251: return 170;
        case 253: return 83;
        case 12920: return 20;
        default: return -1;
    }
}

template <typename T>
T read_le(const uint8_t* p) {
    T val{};
    std::memcpy(&val, p, sizeof(T));
    return val;
}

std::string realpath_safe(const std::string& p) {
    if (p.empty()) return "";
    std::error_code ec;
    auto c = fs::canonical(p, ec);
    return ec ? p : c.string();
}

}  // namespace

uint16_t mav_x25_crc(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        uint8_t tmp = data[i] ^ static_cast<uint8_t>(crc & 0xFF);
        tmp ^= static_cast<uint8_t>((tmp << 4) & 0xFF);
        crc = static_cast<uint16_t>((crc >> 8) ^ (static_cast<uint16_t>(tmp) << 8) ^
                                    (static_cast<uint16_t>(tmp) << 3) ^ (tmp >> 4));
    }
    return crc;
}

bool has_valid_mavlink_packet(const uint8_t* buf, size_t len) {
    if (!buf) return false;
    size_t i = 0;
    while (i < len) {
        uint8_t stx = buf[i];
        if (stx == 0xFD && (i + 12) <= len) {
            size_t plen = buf[i + 1];
            uint8_t incompat = buf[i + 2];
            size_t flen = 12 + plen + ((incompat & 0x01) ? 13 : 0);
            if ((incompat == 0 || incompat == 1) && (i + flen) <= len) {
                uint32_t msg_id = static_cast<uint32_t>(buf[i + 7]) |
                                  (static_cast<uint32_t>(buf[i + 8]) << 8) |
                                  (static_cast<uint32_t>(buf[i + 9]) << 16);
                int extra = mav_crc_extra(msg_id);
                if (extra >= 0) {
                    std::vector<uint8_t> tmp(buf + i + 1, buf + i + 10 + plen);
                    tmp.push_back(static_cast<uint8_t>(extra));
                    uint16_t calc = mav_x25_crc(tmp.data(), tmp.size());
                    uint16_t got = read_le<uint16_t>(buf + i + 10 + plen);
                    if (calc == got) return true;
                }
            }
        } else if (stx == 0xFE && (i + 8) <= len) {
            size_t plen = buf[i + 1];
            size_t flen = 8 + plen;
            if ((i + flen) <= len) {
                uint32_t msg_id = buf[i + 5];
                int extra = mav_crc_extra(msg_id);
                if (extra >= 0) {
                    std::vector<uint8_t> tmp(buf + i + 1, buf + i + 6 + plen);
                    tmp.push_back(static_cast<uint8_t>(extra));
                    uint16_t calc = mav_x25_crc(tmp.data(), tmp.size());
                    uint16_t got = read_le<uint16_t>(buf + i + 6 + plen);
                    if (calc == got) return true;
                }
            }
        }
        ++i;
    }
    return false;
}

std::vector<uint8_t> pack_mav2(uint32_t msg_id, const uint8_t* payload, size_t plen,
                               uint8_t seq, uint8_t sys_id, uint8_t comp_id) {
    size_t trimmed_len = plen;
    while (trimmed_len > 0 && payload[trimmed_len - 1] == 0) --trimmed_len;
    std::vector<uint8_t> pkt;
    pkt.reserve(12 + std::max<size_t>(1, trimmed_len));
    pkt.push_back(0xFD);
    pkt.push_back(static_cast<uint8_t>(trimmed_len == 0 ? 1 : trimmed_len));
    pkt.push_back(0);
    pkt.push_back(0);
    pkt.push_back(seq);
    pkt.push_back(sys_id);
    pkt.push_back(comp_id);
    pkt.push_back(static_cast<uint8_t>(msg_id & 0xFF));
    pkt.push_back(static_cast<uint8_t>((msg_id >> 8) & 0xFF));
    pkt.push_back(static_cast<uint8_t>((msg_id >> 16) & 0xFF));
    if (trimmed_len == 0) {
        pkt.push_back(0);
    } else {
        pkt.insert(pkt.end(), payload, payload + trimmed_len);
    }
    int extra = mav_crc_extra(msg_id);
    std::vector<uint8_t> crc_buf(pkt.begin() + 1, pkt.end());
    crc_buf.push_back(static_cast<uint8_t>(extra >= 0 ? extra : 0));
    uint16_t crc = mav_x25_crc(crc_buf.data(), crc_buf.size());
    pkt.push_back(static_cast<uint8_t>(crc & 0xFF));
    pkt.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
    return pkt;
}

std::vector<uint8_t> build_cmd_long(uint16_t cmd_id, float p1, float p2, uint8_t seq, uint8_t target_sys) {
    uint8_t payload[33]{};
    std::memcpy(payload + 0, &p1, 4);
    std::memcpy(payload + 4, &p2, 4);
    std::memcpy(payload + 28, &cmd_id, 2);
    payload[30] = target_sys;
    payload[31] = 1;
    payload[32] = 0;
    return pack_mav2(76, payload, sizeof(payload), seq, 255, 191);
}

const char* copter_mode_name(uint32_t custom_mode) {
    switch (custom_mode) {
        case 0: return "STABILIZE";
        case 1: return "ACRO";
        case 2: return "ALT_HOLD";
        case 3: return "AUTO";
        case 4: return "GUIDED";
        case 5: return "LOITER";
        case 6: return "RTL";
        case 7: return "CIRCLE";
        case 9: return "LAND";
        case 11: return "DRIFT";
        case 13: return "SPORT";
        case 16: return "POSHOLD";
        case 17: return "BRAKE";
        default: return "";
    }
}

RpiPixhawkUartBridge::RpiPixhawkUartBridge(const std::string& exclude) : exclude_port(trim_copy(exclude)) {
    rc_channels.fill(1500);
}

RpiPixhawkUartBridge::~RpiPixhawkUartBridge() {
    close_probe();
    close();
}

std::vector<std::string> RpiPixhawkUartBridge::candidate_uart_ports(const std::string& exclude) {
    std::vector<std::string> cands;
    std::error_code ec;
    if (fs::exists("/dev/ttyAMA0", ec)) cands.push_back("/dev/ttyAMA0");

    auto scan_prefix = [&](const char* prefix) {
        std::vector<std::string> matches;
        if (!fs::exists("/dev", ec)) return;
        for (const auto& entry : fs::directory_iterator("/dev", ec)) {
            std::string name = entry.path().filename().string();
            if (name == "ttyAMA10") continue;
            if (name.rfind(prefix, 0) == 0) matches.push_back(entry.path().string());
        }
        std::sort(matches.begin(), matches.end());
        for (const auto& m : matches) {
            if (std::find(cands.begin(), cands.end(), m) == cands.end()) cands.push_back(m);
        }
    };
    scan_prefix("ttyACM");
    scan_prefix("ttyUSB");
    scan_prefix("ttyAMA");

    std::string excl_real = realpath_safe(exclude);
    std::vector<std::string> out;
    for (const auto& p : cands) {
        if (!excl_real.empty() && realpath_safe(p) == excl_real) continue;
        out.push_back(p);
    }
    return out;
}

void RpiPixhawkUartBridge::close_probe() {
    if (probe_fd_ >= 0) {
        ::close(probe_fd_);
        probe_fd_ = -1;
    }
    probe_buf_.clear();
}

void RpiPixhawkUartBridge::ensure_connected() {
    double now = monotonic_sec();
    if (fd >= 0) {
        if (last_rx_at > 0.0 && (now - last_rx_at) > 5.0) close();
        return;
    }

    if (probe_fd_ >= 0) {
        while (true) {
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(probe_fd_, &rfds);
            timeval tv{0, 0};
            int sel = ::select(probe_fd_ + 1, &rfds, nullptr, nullptr, &tv);
            if (sel <= 0 || !FD_ISSET(probe_fd_, &rfds)) break;
            uint8_t tmp[512];
            ssize_t n = ::read(probe_fd_, tmp, sizeof(tmp));
            if (n <= 0) break;
            probe_buf_.insert(probe_buf_.end(), tmp, tmp + n);
        }

        std::string as_str(probe_buf_.begin(), probe_buf_.end());
        if (as_str.find("ISDC_LORA_RX") != std::string::npos || as_str.find("{\"role\":") != std::string::npos) {
            if (!probe_dev_.empty()) non_fc_until_[probe_dev_] = now + 20.0;
            close_probe();
            return;
        }

        if (has_valid_mavlink_packet(probe_buf_.data(), probe_buf_.size())) {
            fd = probe_fd_;
            port_label = probe_dev_;
            baud = probe_baud_;
            rx_buf.insert(rx_buf.end(), probe_buf_.begin(), probe_buf_.end());
            probe_fd_ = -1;
            probe_buf_.clear();
            last_rx_at = now;
            std::printf("[ISDC-FC-UART] Pixhawk detected on %s @ %d\n", port_label.c_str(), baud);
            std::fflush(stdout);
            if (activity_logger) {
                activity_logger->set_feature_connected("pixhawk_uart", true, port_label + "@" + std::to_string(baud));
                LogOptions opt;
                opt.details_json = "{\"port\":\"" + json_escape(port_label) + "\",\"baud\":" + std::to_string(baud) + "}";
                activity_logger->log("PIXHAWK", "INTERNAL", "PIXHAWK_UART", "FC_UART_CONNECTED",
                                     "Pixhawk UART detected on " + port_label + " @ " + std::to_string(baud), opt);
            }
            inspect_mav_frames();
            request_data_streams(now);
            return;
        }

        if ((now - probe_started_at_) >= 1.25) {
            close_probe();
        } else {
            return;
        }
    }

    if (probe_idx_ >= probe_queue_.size()) {
        if ((now - last_scan) < 1.5) return;
        last_scan = now;
        const std::pair<int, unsigned long> bauds[] = {
            {115200, B115200},
            {57600, B57600},
#ifdef B921600
            {921600, B921600},
#endif
#ifdef B230400
            {230400, B230400},
#endif
#ifdef B460800
            {460800, B460800},
#endif
        };
        probe_queue_.clear();
        for (const auto& dev : candidate_uart_ports(exclude_port)) {
            auto it = non_fc_until_.find(dev);
            if (it != non_fc_until_.end() && it->second > now) continue;
            for (const auto& b : bauds) {
                probe_queue_.push_back({dev, b.first, b.second});
            }
        }
        probe_idx_ = 0;
    }

    while (probe_idx_ < probe_queue_.size()) {
        const auto item = probe_queue_[probe_idx_++];
        int pfd = ::open(item.dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (pfd < 0) continue;
        termios attrs{};
        if (tcgetattr(pfd, &attrs) != 0) {
            ::close(pfd);
            continue;
        }
        attrs.c_iflag = 0;
        attrs.c_oflag = 0;
        attrs.c_lflag = 0;
        attrs.c_cflag = (attrs.c_cflag & ~static_cast<tcflag_t>(CBAUD | CRTSCTS | HUPCL)) | CS8 | CREAD | CLOCAL;
        cfsetispeed(&attrs, static_cast<speed_t>(item.b_const));
        cfsetospeed(&attrs, static_cast<speed_t>(item.b_const));
        if (tcsetattr(pfd, TCSANOW, &attrs) != 0) {
            ::close(pfd);
            continue;
        }
        tcflush(pfd, TCIFLUSH);
        uint8_t hb_pay[9] = {0, 0, 0, 0, 6, 8, 0, 0, 3};
        auto hb = pack_mav2(0, hb_pay, sizeof(hb_pay), 0, 255, 190);
        ssize_t wr = ::write(pfd, hb.data(), hb.size());
        (void)wr;
        probe_fd_ = pfd;
        probe_dev_ = item.dev;
        probe_baud_ = item.baud;
        probe_started_at_ = now;
        probe_buf_.clear();
        return;
    }
}

void RpiPixhawkUartBridge::write_bytes(const uint8_t* data, size_t len) {
    if (!data || len == 0) return;
    if (tx_hook) {
        tx_hook(std::vector<uint8_t>(data, data + len));
        return;
    }
    if (fd < 0) return;
    ssize_t wr = ::write(fd, data, len);
    if (wr < 0 && errno != EAGAIN && errno != EWOULDBLOCK) close();
}

void RpiPixhawkUartBridge::trigger_safe_land_kill() {
    if (kill_stage == "IDLE") {
        hover_mode_id = (gps_sats >= 6) ? 5.0 : 2.0;
        kill_stage = "HOVER_WAIT";
        kill_started_at = monotonic_sec();
        land_started_at = 0.0;
        last_stage_tx = 0.0;
        std::printf("[ISDC-KILL-FSM] STAGE=HOVER_WAIT (mode=%d, gps_sats=%d)\n",
                    static_cast<int>(hover_mode_id), gps_sats);
        std::fflush(stdout);
        if (activity_logger && (fd >= 0 || tx_hook)) {
            LogOptions opt;
            opt.kill_stage = kill_stage;
            opt.details_json = "{\"hover_mode_id\":" + std::to_string(static_cast<int>(hover_mode_id)) +
                               ",\"gps_sats\":" + std::to_string(gps_sats) + "}";
            activity_logger->log("COMMAND", "INTERNAL", "KILL_FSM", "KILL_FSM_STAGE",
                                 "Kill FSM -> HOVER_WAIT (mode=" + std::to_string(static_cast<int>(hover_mode_id)) +
                                 ", gps_sats=" + std::to_string(gps_sats) + ")", opt);
        }
    }
}

void RpiPixhawkUartBridge::reset_kill_fsm() {
    std::string prev = kill_stage;
    if (prev != "IDLE") {
        std::printf("[ISDC-KILL-FSM] RESET %s -> IDLE\n", prev.c_str());
        std::fflush(stdout);
    }
    kill_stage = "IDLE";
    land_started_at = 0.0;
    if (prev != "IDLE" && activity_logger && (fd >= 0 || tx_hook)) {
        LogOptions opt;
        opt.kill_stage = kill_stage;
        opt.details_json = "{\"previous_stage\":\"" + json_escape(prev) + "\"}";
        activity_logger->log("COMMAND", "INTERNAL", "KILL_FSM", "KILL_FSM_RESET",
                             "Kill FSM reset " + prev + " -> IDLE", opt);
    }
}

void RpiPixhawkUartBridge::send_kill_cmd(uint16_t cmd_id, float p1, float p2, const char* cmd_label) {
    auto pkt = build_cmd_long(cmd_id, p1, p2, tx_seq, fc_sys_id);
    write_bytes(pkt);
    tx_seq = static_cast<uint8_t>((tx_seq + 1) & 0xFF);
    if (activity_logger) {
        std::ostringstream sum;
        sum << "Sent " << cmd_label << " (cmd=" << cmd_id << ", p1=" << p1 << ", p2=" << p2
            << ") to FC sys=" << static_cast<int>(fc_sys_id);
        std::ostringstream cmd;
        cmd << cmd_label << "(" << p1 << "," << p2 << ")";
        std::ostringstream det;
        det << "{\"cmd_id\":" << cmd_id << ",\"cmd_name\":\"" << cmd_label
            << "\",\"param1\":" << p1 << ",\"param2\":" << p2
            << ",\"target_sys\":" << static_cast<int>(fc_sys_id)
            << ",\"port\":\"" << json_escape(port_label) << "\"}";
        LogOptions opt;
        opt.kill_stage = kill_stage;
        opt.command = cmd.str();
        opt.details_json = det.str();
        activity_logger->log("COMMAND", "TX", "KILL_FSM", "CMD_KILL_FSM_TX", sum.str(), opt);
    }
}

void RpiPixhawkUartBridge::step_safe_kill() {
    if ((fd < 0 && !tx_hook) || kill_stage == "IDLE") return;
    double now = monotonic_sec();
    if (kill_stage == "HOVER_WAIT") {
        if ((now - kill_started_at) >= 2.0) {
            kill_stage = "LAND_SENT";
            land_started_at = now;
            std::puts("[ISDC-KILL-FSM] STAGE=LAND_SENT (mode=9)");
            std::fflush(stdout);
            send_kill_cmd(176, 1.0f, 9.0f, "MAV_CMD_DO_SET_MODE");
            last_stage_tx = now;
        } else if (last_stage_tx == 0.0 || (now - last_stage_tx) >= 0.4) {
            last_stage_tx = now;
            send_kill_cmd(176, 1.0f, static_cast<float>(hover_mode_id), "MAV_CMD_DO_SET_MODE");
        }
    } else if (kill_stage == "LAND_SENT") {
        double land_elapsed = now - (land_started_at > 0.0 ? land_started_at : kill_started_at);
        if (land_elapsed >= 0.35 &&
            (landed_state == 1 || (!fc_armed && land_elapsed > 0.5) || (rel_alt_m <= 0.25 && land_elapsed > 1.8))) {
            kill_stage = "DISARM_SENT";
            last_stage_tx = 0.0;
            std::puts("[ISDC-KILL-FSM] STAGE=DISARM_SENT (cmd=400)");
            std::fflush(stdout);
            if (activity_logger) {
                char det[128];
                std::snprintf(det, sizeof(det), "{\"landed_state\":%d,\"rel_alt_m\":%.2f}",
                              static_cast<int>(landed_state), rel_alt_m);
                LogOptions opt;
                opt.kill_stage = kill_stage;
                opt.details_json = det;
                activity_logger->log("COMMAND", "INTERNAL", "KILL_FSM", "KILL_FSM_STAGE",
                                     "Kill FSM -> DISARM_SENT (touchdown confirmed)", opt);
            }
        } else if (last_stage_tx == 0.0 || (now - last_stage_tx) >= 0.4) {
            last_stage_tx = now;
            send_kill_cmd(176, 1.0f, 9.0f, "MAV_CMD_DO_SET_MODE");
        }
    } else if (kill_stage == "DISARM_SENT") {
        if (!fc_armed) return;
        if (last_stage_tx == 0.0 || (now - last_stage_tx) >= 0.4) {
            last_stage_tx = now;
            send_kill_cmd(400, 0.0f, 0.0f, "MAV_CMD_COMPONENT_ARM_DISARM");
        }
    }
}

void RpiPixhawkUartBridge::request_data_streams(double now) {
    if (fd < 0 && !tx_hook) return;
    if (now < 0.0) now = monotonic_sec();
    last_stream_req_at_ = now;
    const uint8_t target_sys = fc_sys_id ? fc_sys_id : 1;
    // Request ALL streams @ 4 Hz and RC_CHANNELS (#3 -> #35/#65) @ 5 Hz on TELEM2
    struct StreamReq {
        uint8_t stream_id;
        uint16_t rate_hz;
    };
    const StreamReq reqs[] = {{0, 4}, {2, 2}, {3, 5}, {6, 5}};
    for (const auto& r : reqs) {
        uint8_t pay[6]{};
        pay[0] = static_cast<uint8_t>(r.rate_hz & 0xFF);
        pay[1] = static_cast<uint8_t>((r.rate_hz >> 8) & 0xFF);
        pay[2] = target_sys;
        pay[3] = 1;
        pay[4] = r.stream_id;
        pay[5] = 1;
        auto pkt = pack_mav2(66, pay, sizeof(pay), tx_seq, 255, 190);
        write_bytes(pkt);
        tx_seq = static_cast<uint8_t>((tx_seq + 1) & 0xFF);
    }
    if (activity_logger) {
        LogOptions opt;
        opt.command = "REQUEST_DATA_STREAM(ALL@4Hz,EXT@2Hz,RC@5Hz,POS@5Hz)";
        opt.details_json = "{\"target_sys\":" + std::to_string(target_sys) +
                           ",\"streams\":[{\"id\":0,\"hz\":4},{\"id\":2,\"hz\":2},{\"id\":3,\"hz\":5},{\"id\":6,\"hz\":5}]}";
        activity_logger->log("PIXHAWK", "TX", "PIXHAWK_UART", "FC_STREAM_REQ_TX",
                             "Requested Pixhawk MAVLink streams (ALL@4Hz, EXT_STAT@2Hz, RC@5Hz, POS@5Hz)", opt);
    }
}

void RpiPixhawkUartBridge::poll_forward_to_gcs(int gcs_sock_fd, const std::vector<std::string>& targets, int mav_port) {
    ensure_connected();
    step_safe_kill();
    if (fd < 0 && !tx_hook) return;
    double now = monotonic_sec();
    if (!rc_channels_seen_ && (last_stream_req_at_ <= 0.0 || (now - last_stream_req_at_) >= 5.0)) {
        request_data_streams(now);
    }
    if (fd < 0) return;

    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(fd, &rfds);
    timeval tv{0, 0};
    if (::select(fd + 1, &rfds, nullptr, nullptr, &tv) <= 0 || !FD_ISSET(fd, &rfds)) return;

    uint8_t chunk[4096];
    ssize_t n = ::read(fd, chunk, sizeof(chunk));
    if (n <= 0) {
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) close();
        return;
    }
    last_rx_at = monotonic_sec();
    rx_buf.insert(rx_buf.end(), chunk, chunk + n);
    if (rx_buf.size() > 8192) rx_buf.erase(rx_buf.begin(), rx_buf.end() - 2048);

    auto packets = inspect_mav_frames();
    if (packets.empty() || targets.empty() || gcs_sock_fd < 0) return;

    auto send_batch = [&](const std::vector<uint8_t>& raw) {
        for (const auto& host : targets) {
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_port = htons(static_cast<uint16_t>(mav_port));
            if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) == 1) {
                ::sendto(gcs_sock_fd, raw.data(), raw.size(), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
            }
        }
    };

    std::vector<uint8_t> batch;
    for (const auto& pkt : packets) {
        if (batch.size() + pkt.size() > 1200 && !batch.empty()) {
            send_batch(batch);
            batch.clear();
        }
        batch.insert(batch.end(), pkt.begin(), pkt.end());
    }
    if (!batch.empty()) send_batch(batch);
}

std::vector<std::vector<uint8_t>> RpiPixhawkUartBridge::inspect_mav_frames() {
    std::vector<std::vector<uint8_t>> packets_out;
    while (rx_buf.size() >= 12) {
        if (rx_buf[0] != 0xFD && rx_buf[0] != 0xFE) {
            size_t cut = rx_buf.size();
            for (size_t i = 0; i < rx_buf.size(); ++i) {
                if (rx_buf[i] == 0xFD || rx_buf[i] == 0xFE) {
                    cut = i;
                    break;
                }
            }
            rx_buf.erase(rx_buf.begin(), rx_buf.begin() + static_cast<ptrdiff_t>(cut));
            if (rx_buf.empty()) return packets_out;
            continue;
        }

        size_t plen = 0;
        size_t flen = 0;
        uint32_t msg_id = 0;
        uint8_t sys_id = 1;
        size_t pay_ofs = 0;

        if (rx_buf[0] == 0xFE) {
            plen = rx_buf[1];
            flen = plen + 8;
            if (rx_buf.size() < flen) return packets_out;
            msg_id = rx_buf[5];
            sys_id = rx_buf[3];
            pay_ofs = 6;
        } else {
            plen = rx_buf[1];
            uint8_t incompat = rx_buf[2];
            flen = 12 + plen + ((incompat & 0x01) ? 13 : 0);
            if (rx_buf.size() < flen) return packets_out;
            msg_id = static_cast<uint32_t>(rx_buf[7]) | (static_cast<uint32_t>(rx_buf[8]) << 8) |
                     (static_cast<uint32_t>(rx_buf[9]) << 16);
            sys_id = rx_buf[5];
            pay_ofs = 10;
        }

        std::vector<uint8_t> raw_pkt(rx_buf.begin(), rx_buf.begin() + static_cast<ptrdiff_t>(flen));
        uint8_t p[64]{};
        std::memcpy(p, raw_pkt.data() + pay_ofs, std::min<size_t>(plen, sizeof(p)));
        rx_buf.erase(rx_buf.begin(), rx_buf.begin() + static_cast<ptrdiff_t>(flen));

        packets_out.push_back(std::move(raw_pkt));
        fc_sys_id = sys_id ? sys_id : 1;

        if (msg_id == 0) {
            fc_custom_mode = read_le<uint32_t>(p);
            uint8_t base_mode = p[6];
            fc_armed = (base_mode & 128) != 0;
            if (activity_logger && fd >= 0) {
                if (!prev_armed_.has_value() || *prev_armed_ != fc_armed ||
                    !prev_custom_mode_.has_value() || *prev_custom_mode_ != fc_custom_mode) {
                    prev_armed_ = fc_armed;
                    prev_custom_mode_ = fc_custom_mode;
                    const char* mn = copter_mode_name(fc_custom_mode);
                    std::string mode_name = (*mn) ? mn : ("MODE_" + std::to_string(fc_custom_mode));
                    char det[256];
                    std::snprintf(det, sizeof(det),
                                  "{\"armed\":%s,\"mode\":\"%s\",\"custom_mode\":%u,\"rel_alt_m\":%.2f,\"gps_fix\":%d,\"gps_sats\":%d}",
                                  fc_armed ? "true" : "false", mode_name.c_str(), fc_custom_mode, rel_alt_m, gps_fix_type, gps_sats);
                    char alt_buf[32];
                    std::snprintf(alt_buf, sizeof(alt_buf), "%.2f", rel_alt_m);
                    LogOptions opt;
                    opt.kill_stage = kill_stage;
                    opt.details_json = det;
                    activity_logger->log("PIXHAWK", "RX", "PIXHAWK_UART", "FC_STATE_CHANGE",
                                         std::string("FC ") + (fc_armed ? "ARMED" : "DISARMED") +
                                         " mode=" + mode_name + " alt=" + alt_buf + "m", opt);
                }
            }
        } else if (msg_id == 2) {
            uint64_t t_unix_us = read_le<uint64_t>(p);
            if (t_unix_us > 1600000000000000ULL) {
                time_offset_s = (static_cast<double>(t_unix_us) / 1e6) - unix_sec();
                if (activity_logger) activity_logger->set_time_offset(*time_offset_s);
            }
        } else if (msg_id == 24) {
            int32_t lat_i = read_le<int32_t>(p + 8);
            int32_t lon_i = read_le<int32_t>(p + 12);
            gps_fix_type = p[28];
            gps_sats = p[29];
            if (gps_fix_type >= 2 && (std::abs(lat_i) > 1000 || std::abs(lon_i) > 1000)) {
                lat_deg = lat_i / 1e7;
                lon_deg = lon_i / 1e7;
            }
            if (activity_logger) {
                if (!gps_seen_) {
                    gps_seen_ = true;
                    char det[192];
                    std::snprintf(det, sizeof(det),
                                  "{\"fix_type\":%d,\"sats\":%d,\"lat\":%.7f,\"lon\":%.7f}",
                                  gps_fix_type, gps_sats, lat_deg, lon_deg);
                    LogOptions opt;
                    opt.details_json = det;
                    activity_logger->log("PIXHAWK", "RX", "PIXHAWK_UART", "FC_GPS_DETECTED",
                                         "Pixhawk GPS_RAW_INT active (fix_type=" + std::to_string(gps_fix_type) +
                                         " sats=" + std::to_string(gps_sats) + ")", opt);
                }
                if (prev_gps_fix_type_ != gps_fix_type) {
                    prev_gps_fix_type_ = gps_fix_type;
                    char det[192];
                    std::snprintf(det, sizeof(det),
                                  "{\"fix_type\":%d,\"sats\":%d,\"lat\":%.7f,\"lon\":%.7f}",
                                  gps_fix_type, gps_sats, lat_deg, lon_deg);
                    LogOptions opt;
                    opt.details_json = det;
                    activity_logger->log("PIXHAWK", "RX", "PIXHAWK_GPS", "FC_GPS_FIX",
                                         "GPS fix_type=" + std::to_string(gps_fix_type) +
                                         " sats=" + std::to_string(gps_sats) +
                                         (gps_fix_type >= 2 ? (" (" + std::to_string(lat_deg) + ", " + std::to_string(lon_deg) + ")") : " (NO_FIX)"),
                                         opt);
                }
            } else {
                gps_seen_ = true;
            }
        } else if (msg_id == 29) {
            float p_abs = read_le<float>(p + 4);
            int16_t t_cdeg = read_le<int16_t>(p + 12);
            if (p_abs >= 200.0f && p_abs <= 1200.0f) {
                baro1_press_temp = std::make_pair(static_cast<double>(p_abs), t_cdeg * 0.01);
            }
        } else if (msg_id == 33) {
            int32_t lat_i = read_le<int32_t>(p + 4);
            int32_t lon_i = read_le<int32_t>(p + 8);
            int32_t rel_mm = read_le<int32_t>(p + 16);
            rel_alt_m = rel_mm / 1000.0;
            if (gps_fix_type >= 2 && (std::abs(lat_i) > 1000 || std::abs(lon_i) > 1000)) {
                lat_deg = lat_i / 1e7;
                lon_deg = lon_i / 1e7;
            }
        } else if (msg_id == 35 || msg_id == 65) {
            const int n_ch = (msg_id == 35) ? 8 : 18;
            for (int i = 0; i < n_ch; ++i) rc_channels[i] = read_le<uint16_t>(p + 4 + i * 2);
            if (activity_logger) {
                if (!rc_channels_seen_) {
                    rc_channels_seen_ = true;
                    std::ostringstream det;
                    det << "{\"msg_id\":" << msg_id << ",\"ch1\":" << rc_channels[0]
                        << ",\"ch5\":" << rc_channels[4] << ",\"ch6\":" << rc_channels[5]
                        << ",\"ch7\":" << rc_channels[6] << ",\"ch8\":" << rc_channels[7] << "}";
                    LogOptions opt;
                    opt.details_json = det.str();
                    activity_logger->log("PIXHAWK", "RX", "PIXHAWK_UART", "FC_RC_DETECTED",
                                         "Pixhawk RC_CHANNELS stream active (CH5=" + std::to_string(rc_channels[4]) + "us)", opt);
                }
                const int ch5 = static_cast<int>(rc_channels[4]);
                if (ch5 > 0 && ch5 <= 2500) {
                    const int band = (ch5 > 1700) ? 2 : ((ch5 < 1625) ? 0 : 1);
                    if (prev_ch5_band_ != band) {
                        prev_ch5_band_ = band;
                        const char* bname = (band == 2) ? "LOG_ON(>1700)" : ((band == 0) ? "LOG_OFF(<1625)" : "HOLD(1625..1700)");
                        LogOptions opt;
                        opt.details_json = "{\"ch5_pwm\":" + std::to_string(ch5) + ",\"band\":\"" + bname + "\"}";
                        activity_logger->log("PIXHAWK", "RX", "RC_CHANNELS", "RC_CH5_STATE",
                                             "RC CH5=" + std::to_string(ch5) + "us [" + bname + "]", opt);
                    }
                }
            } else {
                rc_channels_seen_ = true;
            }
        } else if (msg_id == 137) {
            float p_abs = read_le<float>(p + 4);
            int16_t t_cdeg = read_le<int16_t>(p + 12);
            if (p_abs >= 200.0f && p_abs <= 1200.0f) {
                double tc = t_cdeg * 0.01;
                baro2_press_temp = std::make_pair(static_cast<double>(p_abs), tc);
                bme_press_hpa = static_cast<double>(p_abs);
                if (!bme_temp_c.has_value()) bme_temp_c = tc;
            }
        } else if (msg_id == 245) {
            landed_state = p[1];
        } else if (msg_id == 251) {
            float val = read_le<float>(p + 4);
            size_t kn = 0;
            while (kn < 10 && p[8 + kn] != 0) ++kn;
            std::string key(reinterpret_cast<const char*>(p + 8), kn);
            if (std::isfinite(val)) {
                if (key == "bme_chip") bme_chip_id = static_cast<int>(std::llround(val));
                else if (key == "temp_c") bme_temp_c = val;
                else if (key == "press_hpa") bme_press_hpa = val;
                else if (key == "hum_pct") bme_hum_pct = std::max(0.0, std::min(100.0, static_cast<double>(val)));
            }
        } else if (msg_id == 12920) {
            int16_t t_cdeg = read_le<int16_t>(p);
            uint16_t h_cper = read_le<uint16_t>(p + 2);
            if (t_cdeg != 32767) bme_temp_c = t_cdeg * 0.01;
            if (h_cper != 65535 && h_cper <= 10000) bme_hum_pct = h_cper * 0.01;
        }
    }
    return packets_out;
}

void RpiPixhawkUartBridge::close() {
    if (fd >= 0) {
        std::string old_port = port_label;
        ::close(fd);
        fd = -1;
        port_label.clear();
        rc_channels_seen_ = false;
        gps_seen_ = false;
        last_stream_req_at_ = 0.0;
        prev_ch5_band_ = -1;
        prev_gps_fix_type_ = -1;
        prev_armed_.reset();
        prev_custom_mode_.reset();
        if (activity_logger && activity_logger->is_feature_connected("pixhawk_uart")) {
            activity_logger->set_feature_connected("pixhawk_uart", false);
            LogOptions opt;
            opt.details_json = "{\"port\":\"" + json_escape(old_port) + "\"}";
            activity_logger->log("PIXHAWK", "INTERNAL", "PIXHAWK_UART", "FC_UART_DISCONNECTED",
                                 "Pixhawk UART disconnected (" + (old_port.empty() ? "unknown" : old_port) + ")", opt);
        }
    }
}

RpiBmeRcCsvLogger::RpiBmeRcCsvLogger(const std::string& out_dir, int rc_channel, double hz)
    : out_dir_(out_dir.empty() ? default_evidence_dir() : out_dir),
      rc_channel_(std::max(1, std::min(18, rc_channel))),
      period_s_(1.0 / std::max(0.5, hz)) {}

RpiBmeRcCsvLogger::~RpiBmeRcCsvLogger() { close(); }

bool RpiBmeRcCsvLogger::want_logging(int pwm, double now_s) {
    if (pwm <= 0 || pwm > 2500) {
        hold_since_.reset();
        pause_since_.reset();
        return logging_active;
    }
    if (rc_channel_ != 5) return pwm > 1500;
    // CH5: >1700 held 200ms starts; <1625 held 1.5s pauses
    if (logging_active) {
        if (pwm >= 1625) {
            pause_since_.reset();
            return true;
        }
        if (!pause_since_.has_value()) pause_since_ = now_s;
        return (now_s - *pause_since_) < 1.50;
    }
    pause_since_.reset();
    if (pwm > 1700) {
        if (!hold_since_.has_value()) hold_since_ = now_s;
        return (now_s - *hold_since_) >= 0.20;
    }
    hold_since_.reset();
    return false;
}

void RpiBmeRcCsvLogger::ensure_open(double cur_now, const RpiPixhawkUartBridge& bridge) {
    if (fp_.is_open()) return;
    std::string tel_dir = out_dir_ + "/Telemetry";
    std::error_code ec;
    fs::create_directories(tel_dir, ec);
    auto ist = format_ist_now(bridge.time_offset_s.value_or(0.0));
    csv_path = tel_dir + "/Flight_Log_" + ist.tag + ".csv";
    summary_path = tel_dir + "/Flight_Summary_" + ist.tag + ".txt";
    file_t0_ = cur_now;
    fp_.open(csv_path, std::ios::out);
    fp_ << "ist_time,elapsed_s,flight_mode,armed,agl_m,agl_ft,"
           "temp_c,pressure_hpa,humidity_pct,dew_point_c,air_density_kg_m3,"
           "baro1_hpa,baro1_temp_c,baro2_hpa,baro2_temp_c,"
           "gps_lat,gps_lon,kill_state,kill_stage,lora_rssi_dbm,"
           "sensor_source,ist_date,session_id,rc_ch_pwm\n";
    fp_.flush();
}

void RpiBmeRcCsvLogger::write_summary() {
    if (summary_path.empty() || rows_written_ == 0) return;
    double dur_s = std::round((last_row_at_ - file_t0_.value_or(last_row_at_)) * 2.0) / 2.0;
    auto stats = [](const std::vector<double>& vals, const char* unit, int prec) -> std::string {
        if (vals.empty()) return "N/A";
        double mn = *std::min_element(vals.begin(), vals.end());
        double mx = *std::max_element(vals.begin(), vals.end());
        double sum = 0.0;
        for (double v : vals) sum += v;
        double avg = sum / static_cast<double>(vals.size());
        char buf[128];
        std::snprintf(buf, sizeof(buf), "min=%.*f%s avg=%.*f%s max=%.*f%s", prec, mn, unit, prec, avg, unit, prec, mx, unit);
        return buf;
    };
    std::ofstream sf(summary_path);
    if (!sf.is_open()) return;
    sf << "ISDC 2027 Flight Atmospheric & Telemetry Summary (IST UTC+05:30)\n"
       << "CSV File      : " << fs::path(csv_path).filename().string() << "\n"
       << "Start (IST)   : " << start_ist_str_ << "\n"
       << "End (IST)     : " << end_ist_str_ << "\n"
       << "Duration      : " << std::fixed << std::setprecision(1) << dur_s << " s (" << rows_written_ << " rows, " << session_id << " session(s))\n"
       << "Max AGL       : " << std::setprecision(2) << max_agl_m_ << " m (" << (max_agl_m_ * 3.28084) << " ft)\n"
       << "Temperature   : " << stats(temps_, " C", 2) << "\n"
       << "Pressure      : " << stats(press_, " hPa", 2) << "\n"
       << "Humidity      : " << stats(hums_, " %", 1) << "\n"
       << "Kill Events   : " << kill_hits_ << "\n";
}

std::string RpiBmeRcCsvLogger::update(const RpiPixhawkUartBridge& bridge,
                                      const std::optional<AtmoReading>& extra_atmo,
                                      const std::string& kill_state,
                                      std::optional<int> lora_rssi_dbm,
                                      std::optional<double> now_s,
                                      std::optional<int> bme_chip_override) {
    int idx = rc_channel_ - 1;
    int pwm = (idx >= 0 && idx < 18) ? bridge.rc_channels[static_cast<size_t>(idx)] : 1500;
    double cur_now = now_s.value_or(monotonic_sec());
    bool active_now = want_logging(pwm, cur_now);
    std::string event;

    if (active_now && !logging_active) {
        logging_active = true;
        ++session_id;
        session_t0_ = cur_now;
        last_row_at_ = 0.0;
        event = "RPI_BME_LOG_ON_S" + std::to_string(session_id);
    } else if (!active_now && logging_active) {
        logging_active = false;
        if (fp_.is_open()) fp_.flush();
        write_summary();
        event = "RPI_BME_LOG_OFF_S" + std::to_string(session_id);
    }

    if (!logging_active) return event;
    if (last_row_at_ > 0.0 && (cur_now - last_row_at_) < (period_s_ - 0.02)) return event;
    last_row_at_ = cur_now;

    auto temp_c = bridge.bme_temp_c;
    auto press_hpa = bridge.bme_press_hpa;
    auto hum_pct = bridge.bme_hum_pct;
    if (extra_atmo.has_value()) {
        if (!temp_c.has_value() && extra_atmo->temp_c.has_value()) temp_c = extra_atmo->temp_c;
        if (!press_hpa.has_value() && extra_atmo->press_hpa.has_value()) press_hpa = extra_atmo->press_hpa;
        if (!hum_pct.has_value() && extra_atmo->hum_pct.has_value()) hum_pct = extra_atmo->hum_pct;
    }
    bool used_baro1_fallback = false;
    if (!press_hpa.has_value() && bridge.baro1_press_temp.has_value()) {
        press_hpa = bridge.baro1_press_temp->first;
        if (!temp_c.has_value()) temp_c = bridge.baro1_press_temp->second;
        used_baro1_fallback = true;
    }

    ensure_open(cur_now, bridge);
    auto ist = format_ist_now(bridge.time_offset_s.value_or(0.0));
    double raw_elapsed = file_t0_.has_value() ? (cur_now - *file_t0_) : 0.0;
    double log_elapsed = std::round(raw_elapsed * 2.0) / 2.0;

    auto fmt_opt = [](const std::optional<double>& v, int prec) -> std::string {
        if (!v.has_value()) return "";
        char b[32];
        std::snprintf(b, sizeof(b), "%.*f", prec, *v);
        return b;
    };

    std::string air_density;
    if (temp_c.has_value() && press_hpa.has_value() && *press_hpa > 10.0) {
        double rho = (*press_hpa * 100.0) / (287.05 * std::max(50.0, *temp_c + 273.15));
        char b[32];
        std::snprintf(b, sizeof(b), "%.4f", rho);
        air_density = b;
    }
    std::string dew_point;
    if (temp_c.has_value() && hum_pct.has_value() && *hum_pct >= 0.5 && *hum_pct <= 99.8) {
        double g = std::log(*hum_pct / 100.0) + (17.625 * *temp_c) / (243.04 + *temp_c);
        char b[32];
        std::snprintf(b, sizeof(b), "%.2f", (243.04 * g) / (17.625 - g));
        dew_point = b;
    }

    int chip_eff = (bme_chip_override.has_value() && (*bme_chip_override == 0x60 || *bme_chip_override == 0x58))
                       ? *bme_chip_override
                       : bridge.bme_chip_id.value_or(0);
    std::string sensor_src = "NONE";
    if (bme_chip_override == 0x60) sensor_src = "RPI_I2C_BME280_0x60";
    else if (bme_chip_override == 0x58) sensor_src = "RPI_I2C_BMP280_0x58";
    else if (chip_eff == 0x60) sensor_src = "BME280_0x60";
    else if (chip_eff == 0x58) sensor_src = "BMP280_0x58";
    else if (bridge.baro2_press_temp.has_value()) sensor_src = "BARO2_EXT";
    else if (used_baro1_fallback || bridge.baro1_press_temp.has_value()) sensor_src = "BARO1_FC_FALLBACK";

    bool has_gps = bridge.gps_fix_type >= 2 && (std::abs(bridge.lat_deg) > 0.05 || std::abs(bridge.lon_deg) > 0.05);
    const char* mn = copter_mode_name(bridge.fc_custom_mode);
    std::string mode_str = (*mn) ? mn : ("MODE_" + std::to_string(bridge.fc_custom_mode));

    char lat_b[32] = "", lon_b[32] = "";
    if (has_gps) {
        std::snprintf(lat_b, sizeof(lat_b), "%.7f", bridge.lat_deg);
        std::snprintf(lon_b, sizeof(lon_b), "%.7f", bridge.lon_deg);
    }

    char el_b[32], alt_m_b[32], alt_ft_b[32];
    std::snprintf(el_b, sizeof(el_b), "%.1f", log_elapsed);
    std::snprintf(alt_m_b, sizeof(alt_m_b), "%.2f", bridge.rel_alt_m);
    std::snprintf(alt_ft_b, sizeof(alt_ft_b), "%.2f", bridge.rel_alt_m * 3.28084);

    fp_ << ist.time_hms << ',' << el_b << ',' << mode_str << ','
        << (bridge.fc_armed ? "ARMED" : "DISARMED") << ','
        << alt_m_b << ',' << alt_ft_b << ','
        << fmt_opt(temp_c, 2) << ',' << fmt_opt(press_hpa, 2) << ',' << fmt_opt(hum_pct, 1) << ','
        << dew_point << ',' << air_density << ','
        << (bridge.baro1_press_temp ? fmt_opt(bridge.baro1_press_temp->first, 2) : "") << ','
        << (bridge.baro1_press_temp ? fmt_opt(bridge.baro1_press_temp->second, 2) : "") << ','
        << (bridge.baro2_press_temp ? fmt_opt(bridge.baro2_press_temp->first, 2) : "") << ','
        << (bridge.baro2_press_temp ? fmt_opt(bridge.baro2_press_temp->second, 2) : "") << ','
        << lat_b << ',' << lon_b << ','
        << kill_state << ',' << bridge.kill_stage << ','
        << (lora_rssi_dbm ? std::to_string(*lora_rssi_dbm) : "") << ','
        << sensor_src << ',' << ist.date << ',' << session_id << ',' << pwm << "\n";
    fp_.flush();
    ++rows_written_;

    std::string ist_full = ist.date + " " + ist.time_hms + " IST";
    if (start_ist_str_.empty()) start_ist_str_ = ist_full;
    end_ist_str_ = ist_full;
    max_agl_m_ = std::max(max_agl_m_, bridge.rel_alt_m);
    if (temp_c) temps_.push_back(*temp_c);
    if (press_hpa) press_.push_back(*press_hpa);
    if (hum_pct) hums_.push_back(*hum_pct);
    if (kill_state == "TRIGGERED" || kill_state == "KILLING_INITIATED") ++kill_hits_;
    if (rows_written_ % 20 == 0) write_summary();
    return event;
}

void RpiBmeRcCsvLogger::close() {
    write_summary();
    if (fp_.is_open()) {
        fp_.flush();
        fp_.close();
    }
}

}  // namespace isdc
