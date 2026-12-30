#include "activity_logger.hpp"
#include "camera_backend.hpp"
#include "common.hpp"
#include "lora_hardware.hpp"
#include "mavlink_uart.hpp"

#include <arpa/inet.h>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <netinet/in.h>
#include <signal.h>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>

namespace fs = std::filesystem;

namespace isdc {
namespace {

std::atomic<bool> g_running{true};

void handle_sig(int) { g_running.store(false); }

std::pair<std::optional<double>, std::optional<uint32_t>> read_rpi_health() {
    std::optional<double> temp_c;
    std::optional<uint32_t> thrott;
    {
        std::ifstream tf("/sys/class/thermal/thermal_zone0/temp");
        std::string s;
        if (std::getline(tf, s)) {
            try { temp_c = std::stod(trim_copy(s)) / 1000.0; } catch (...) {}
        }
    }
    if (FILE* pp = ::popen("vcgencmd get_throttled 2>/dev/null", "r")) {
        char buf[128]{};
        if (std::fgets(buf, sizeof(buf), pp)) {
            std::string line(buf);
            size_t pos = line.find("0x");
            if (pos != std::string::npos) {
                try { thrott = static_cast<uint32_t>(std::stoul(line.substr(pos + 2), nullptr, 16)); } catch (...) {}
            }
        }
        ::pclose(pp);
    }
    return {temp_c, thrott};
}

int make_udp_socket(int port) {
    int s = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (s < 0) return -1;
    int yes = 1;
    ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    ::setsockopt(s, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
    int snd = 4 * 1024 * 1024, rcv = 512 * 1024;
    ::setsockopt(s, SOL_SOCKET, SO_SNDBUF, &snd, sizeof(snd));
    ::setsockopt(s, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof(rcv));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    addr.sin_addr.s_addr = INADDR_ANY;
    ::bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    return s;
}

std::optional<std::string> json_str(const std::string& s, const std::string& key) {
    size_t k = s.find("\"" + key + "\"");
    if (k == std::string::npos) return std::nullopt;
    size_t col = s.find(':', k);
    if (col == std::string::npos) return std::nullopt;
    size_t q1 = s.find('"', col + 1);
    if (q1 == std::string::npos) return std::nullopt;
    size_t q2 = s.find('"', q1 + 1);
    if (q2 == std::string::npos) return std::nullopt;
    return s.substr(q1 + 1, q2 - q1 - 1);
}

std::optional<double> json_num(const std::string& s, const std::string& key) {
    size_t k = s.find("\"" + key + "\"");
    if (k == std::string::npos) return std::nullopt;
    size_t col = s.find(':', k);
    if (col == std::string::npos) return std::nullopt;
    size_t i = col + 1;
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
    try {
        size_t end = 0;
        double v = std::stod(s.substr(i), &end);
        return end > 0 ? std::optional<double>(v) : std::nullopt;
    } catch (...) { return std::nullopt; }
}

class StandaloneCamCompanion {
public:
    struct Args {
        std::string device = "auto";
        std::string role = "front";
        int width = 640;
        int height = 480;
        double fps = 15.0;
        int quality = 55;
        std::string gcs_host = "auto";
        int cam1_port = 5600;
        int cam2_port = 5601;
        int mav_port = 14550;
    };

    explicit StandaloneCamCompanion(const Args& args)
        : role_(args.role),
          cam_id_(role_ == "downward" ? 1 : 0),
          cam_port_(cam_id_ == 1 ? args.cam2_port : args.cam1_port),
          mav_port_(args.mav_port),
          device_req_(args.device),
          width_(args.width),
          height_(args.height),
          fps_(std::max(1.0, std::min(30.0, args.fps))),
          quality_(std::max(20, std::min(95, args.quality))),
          peers_(12.0, parse_static(args.gcs_host)),
          cam_sock_(make_udp_socket(cam_port_)),
          mav_sock_(make_udp_socket(mav_port_)),
          t0_(monotonic_sec()),
          frame_seq_(static_cast<uint32_t>((static_cast<uint64_t>(unix_sec() * 100.0) & 0xFFFFULL) * 100ULL)),
          kill_mon_("", "", 5),
          activity_logger_(kill_mon_.activity_logger),
          auto_rec_("", 600.0, 512, fps_, activity_logger_) {
        init_cam_power_gpio();
        kill_mon_.start_background_loop(mav_sock_, [this]() { return peers_.active(); }, mav_port_, 50.0);

        if (const char* home = std::getenv("HOME")) {
            std::string desktop = std::string(home) + "/Desktop";
            std::error_code ec;
            if (fs::is_directory(desktop, ec)) {
                std::string link = desktop + "/ISDC_Evidence";
                if (!fs::exists(link, ec)) {
                    std::string ev = default_evidence_dir();
                    fs::create_directories(ev, ec);
                    fs::create_directory_symlink(ev, link, ec);
                }
            }
        }

        std::string rf_desc = kill_mon_.radio ? kill_mon_.radio->name()
                            : (!kill_mon_.usb_rx.claimed_port.empty() ? kill_mon_.usb_rx.rf_label : "none");
        std::printf("[ISDC-CAM] LoRa RF=%s | Kill UDP :14555 active | Pixhawk UART auto-scan ready\n", rf_desc.c_str());
        std::fflush(stdout);

        char det[256];
        std::snprintf(det, sizeof(det),
                      "{\"role\":\"%s\",\"device\":\"%s\",\"width\":%d,\"height\":%d,\"fps\":%.1f,\"quality\":%d,\"cam_port\":%d,\"mav_port\":%d}",
                      role_.c_str(), device_req_.c_str(), width_, height_, fps_, quality_, cam_port_, mav_port_);
        LogOptions opt; opt.details_json = det;
        activity_logger_->log("SYSTEM", "INTERNAL", "RPI_COMPANION", "SYSTEM_START",
                              "RPi C++ companion started (role=" + role_ + ", cam_port=" + std::to_string(cam_port_) + ")", opt);
    }

    ~StandaloneCamCompanion() {
        auto_rec_.close();
        close_camera();
        kill_mon_.stop();
        release_cam_power_gpio();
        if (cam_sock_ >= 0) ::close(cam_sock_);
        if (mav_sock_ >= 0) ::close(mav_sock_);
    }

    void run() {
        open_or_reprobe(true);
        int fails = 0;
        std::vector<uint8_t> jpeg;
        while (g_running.load()) {
            poll_rx();
            tick_health();
            open_or_reprobe(false);
            if (!stream_) {
                ::usleep(100000);
                continue;
            }
            double now = monotonic_sec();
            double min_dt = 1.0 / std::max(1.0, fps_);
            if (!stream_->read_frame(jpeg, 0.25) || jpeg.empty()) {
                ++fails;
                if (fails >= 20) {
                    std::fprintf(stderr, "[ISDC-CAM] Camera stalled; re-probing device...\n");
                    close_camera();
                    fails = 0;
                }
                continue;
            }
            fails = 0;
            if (fps_ < 28.0 && (now - last_frame_at_) < min_dt * 0.72) continue;
            last_frame_at_ = now;
            auto_rec_.write_frame(jpeg.data(), jpeg.size(), width_, height_, fps_, now);

            auto targets = peers_.active(now);
            if (targets.empty()) continue;
            ++frame_seq_;
            ++frames_sent_;
            auto chunks = build_isdc_chunks(jpeg.data(), jpeg.size(), frame_seq_, 1280);
            for (size_t idx = 0; idx < chunks.size(); ++idx) {
                for (const auto& host : targets) send_udp(cam_sock_, host, cam_port_, chunks[idx]);
                if (chunks.size() > 20 && (idx % 6) == 5) ::usleep(200);
            }
        }
        activity_logger_->log("SYSTEM", "INTERNAL", "RPI_COMPANION", "SYSTEM_STOP", "RPi C++ companion shutting down");
        auto_rec_.close();
        close_camera();
        kill_mon_.stop();
        release_cam_power_gpio();
    }

private:
    static std::vector<std::string> parse_static(const std::string& s) {
        if (s.empty() || s == "auto") return {};
        std::vector<std::string> out;
        std::stringstream ss(s);
        std::string item;
        while (std::getline(ss, item, ',')) {
            std::string t = trim_copy(item);
            if (!t.empty()) out.push_back(t);
        }
        return out;
    }

    static void send_udp(int sock_fd, const std::string& host, int port, const std::vector<uint8_t>& data) {
        if (sock_fd < 0 || data.empty()) return;
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port));
        if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) == 1) {
            ::sendto(sock_fd, data.data(), data.size(), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
        }
    }

    void init_cam_power_gpio() {
        auto env_map = load_companion_env();
        int pin = -1;
        if (!env_opt_int(env_map, "CAM_PWR_GPIO", pin)) return;
        std::string al = get_env_setting(env_map, "CAM_PWR_ACTIVE_LOW", "0");
        bool active_low = (al == "1" || al == "true" || al == "yes");
        cam_pwr_chip_ = open_rpi_gpiochip();
        if (cam_pwr_chip_ >= 0 && cam_pwr_line_.request_output(cam_pwr_chip_, pin, active_low ? 0 : 1)) {
            ::usleep(150000);
            std::printf("[ISDC-CAM] Enabled camera power GPIO%d (active_low=%d)\n", pin, active_low ? 1 : 0);
            std::fflush(stdout);
        }
    }

    void release_cam_power_gpio() {
        cam_pwr_line_.release();
        if (cam_pwr_chip_ >= 0) { ::close(cam_pwr_chip_); cam_pwr_chip_ = -1; }
    }

    void send_caps(const std::optional<std::vector<std::string>>& targets_opt = std::nullopt) {
        if (!desc_.has_value()) return;
        std::ostringstream oss;
        oss << "{\"kind\":\"cam_caps\",\"cam_id\":" << cam_id_
            << ",\"name\":\"" << json_escape(desc_->name)
            << "\",\"active\":[" << width_ << "," << height_ << "," << fps_ << "," << quality_
            << "],\"modes\":[";
        for (size_t i = 0; i < desc_->modes.size(); ++i) {
            if (i > 0) oss << ',';
            oss << "[" << desc_->modes[i].width << "," << desc_->modes[i].height << "," << desc_->modes[i].max_fps << "]";
        }
        oss << "]}";
        std::string s = oss.str();
        std::vector<uint8_t> raw(s.begin(), s.end());
        auto targets = targets_opt.value_or(peers_.active());
        for (const auto& h : targets) send_udp(cam_sock_, h, cam_port_, raw);
    }

    void send_mav(uint32_t msg_id, const uint8_t* payload, size_t plen) {
        auto targets = peers_.active();
        if (targets.empty()) return;
        auto pkt = pack_mav2(msg_id, payload, plen, mav_seq_, 1, 191);
        mav_seq_ = static_cast<uint8_t>((mav_seq_ + 1) & 0xFF);
        for (const auto& h : targets) send_udp(mav_sock_, h, mav_port_, pkt);
    }

    void close_camera() {
        if (stream_) {
            std::string dname = desc_ ? desc_->name : "unknown";
            std::string dpath = desc_ ? desc_->device : "unknown";
            stream_->close();
            stream_.reset();
            activity_logger_->set_feature_connected("camera", false);
            LogOptions opt;
            opt.details_json = "{\"name\":\"" + json_escape(dname) + "\",\"device\":\"" + json_escape(dpath) + "\"}";
            activity_logger_->log("CAMERA", "INTERNAL", "CAMERA", "CAM_CLOSED",
                                  "Closed camera " + dname + " (" + dpath + ")", opt);
        }
    }

    void open_or_reprobe(bool force) {
        if (stream_) return;
        double now = monotonic_sec();
        if (!force && (now - last_probe_at_) < 3.0) return;
        last_probe_at_ = now;
        disable_usb_autosuspend_runtime();
        auto cams = discover_cameras();
        auto desc = resolve_camera_selection(device_req_, cams, 0);
        if (!desc.has_value()) {
            desc_.reset();
            cam_err_msg_ = "RPi5: No CSI or USB camera detected";
            activity_logger_->set_feature_connected("camera", false);
            return;
        }
        try {
            auto res = open_camera_stream(*desc, width_, height_, fps_, quality_);
            desc_ = *desc;
            stream_ = std::move(res.stream);
            width_ = res.width;
            height_ = res.height;
            fps_ = res.fps;
            cam_err_msg_.clear();
            std::printf("[ISDC-CAM] Streaming %s (%s) at %dx%d @ %.0ffps -> UDP :%d\n",
                        desc_->name.c_str(), desc_->device.c_str(), width_, height_, fps_, cam_port_);
            std::fflush(stdout);
            activity_logger_->set_feature_connected("camera", true, desc_->name + " (" + desc_->device + ")");
            char det[512];
            std::snprintf(det, sizeof(det),
                          "{\"kind\":\"%s\",\"name\":\"%s\",\"device\":\"%s\",\"width\":%d,\"height\":%d,\"fps\":%.1f,\"quality\":%d,\"cam_port\":%d}",
                          desc_->kind.c_str(), json_escape(desc_->name).c_str(), json_escape(desc_->device).c_str(),
                          width_, height_, fps_, quality_, cam_port_);
            LogOptions opt; opt.now_s = now; opt.details_json = det;
            activity_logger_->log("CAMERA", "INTERNAL", "CAMERA", "CAM_OPENED",
                                  "Camera connected: " + desc_->name + " (" + desc_->device + ")", opt);
            send_caps();
        } catch (const std::exception& ex) {
            cam_err_msg_ = std::string("RPi5 Cam open err: ") + ex.what();
            if (cam_err_msg_.size() > 48) cam_err_msg_.resize(48);
            std::fprintf(stderr, "[ISDC-CAM] %s\n", cam_err_msg_.c_str());
            activity_logger_->set_feature_connected("camera", false);
        }
    }

    void apply_cfg(const std::string& raw_json) {
        int req_id = static_cast<int>(json_num(raw_json, "cam_id").value_or(cam_id_));
        if (req_id != cam_id_) return;
        int nw = static_cast<int>(json_num(raw_json, "width").value_or(width_));
        int nh = static_cast<int>(json_num(raw_json, "height").value_or(height_));
        double nfps = std::max(1.0, std::min(30.0, json_num(raw_json, "fps").value_or(fps_)));
        if (auto q = json_num(raw_json, "quality")) quality_ = std::max(20, std::min(95, static_cast<int>(*q)));
        bool need_reopen = (nw != width_ || nh != height_ || std::llround(nfps * 10.0) != std::llround(fps_ * 10.0));
        width_ = nw; height_ = nh; fps_ = nfps;
        LogOptions opt;
        opt.command = "SET_CAM_CFG";
        opt.details_json = "{\"cfg\":" + raw_json + ",\"camera_connected\":" + (stream_ ? "true" : "false") + "}";
        activity_logger_->log("COMMAND", "RX", "GCS_PEER", "CMD_CAM_CFG",
                              "Applied SET_CAM_CFG " + std::to_string(nw) + "x" + std::to_string(nh), opt);
        if (need_reopen) {
            close_camera();
            open_or_reprobe(true);
        }
        send_caps();
    }

    void poll_rx() {
        int socks[2] = {cam_sock_, mav_sock_};
        for (int sock : socks) {
            if (sock < 0) continue;
            while (true) {
                uint8_t buf[2048];
                sockaddr_in peer{};
                socklen_t plen = sizeof(peer);
                ssize_t n = ::recvfrom(sock, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&peer), &plen);
                if (n <= 0) break;
                char ipbuf[INET_ADDRSTRLEN]{};
                inet_ntop(AF_INET, &peer.sin_addr, ipbuf, sizeof(ipbuf));
                std::string peer_ip(ipbuf);
                int peer_port = ntohs(peer.sin_port);
                if (peers_.touch(peer_ip)) {
                    std::printf("[ISDC-CAM] Active GCS peer -> %s\n", peer_ip.c_str());
                    std::fflush(stdout);
                    activity_logger_->set_feature_connected("gcs_peer", true, peer_ip);
                    LogOptions opt;
                    opt.details_json = "{\"ip\":\"" + json_escape(peer_ip) + "\",\"port\":" + std::to_string(peer_port) + "}";
                    activity_logger_->log("GCS", "RX", "GCS_PEER", "GCS_PEER_CONNECTED",
                                          "Active GCS peer discovered: " + peer_ip, opt);
                }
                if (n >= 10 && std::memcmp(buf, "ISDC_HELLO", 10) == 0) {
                    LogOptions opt;
                    opt.details_json = "{\"ip\":\"" + json_escape(peer_ip) + "\",\"port\":" + std::to_string(peer_port) + "}";
                    activity_logger_->log("GCS", "RX", "GCS_PEER", "GCS_HELLO_RX",
                                          "ISDC_HELLO received from " + peer_ip + ":" + std::to_string(peer_port), opt);
                    send_caps(std::vector<std::string>{peer_ip});
                    if (sock == mav_sock_) {
                        uint8_t hb[9] = {0, 0, 0, 0, 18, 8, 0, 4, 3};
                        send_mav(0, hb, sizeof(hb));
                    }
                } else if (n >= 8 && (buf[0] == 0xFD || buf[0] == 0xFE)) {
                    if (kill_mon_.fc_uart.fd >= 0) {
                        auto mav_info = summarize_mavlink_packet(buf, static_cast<size_t>(n));
                        kill_mon_.fc_uart.write_bytes(buf, static_cast<size_t>(n));
                        if (mav_info.msg_id != 0) {
                            std::string lbl = !mav_info.cmd_name.empty() ? mav_info.cmd_name : mav_info.msg_name;
                            LogOptions opt;
                            opt.command = lbl;
                            opt.details_json = "{\"from_ip\":\"" + json_escape(peer_ip) + "\",\"mavlink\":" + mav_info.to_json() + "}";
                            activity_logger_->log("COMMAND", "TX", "GCS_TO_FC", "CMD_GCS_MAV_RELAY",
                                                  "Relayed GCS " + lbl + " to Pixhawk UART", opt);
                        }
                    }
                } else if (buf[0] == '{') {
                    std::string js(reinterpret_cast<const char*>(buf), static_cast<size_t>(n));
                    if (json_str(js, "cmd") == "SET_CAM_CFG") apply_cfg(js);
                }
            }
        }
    }

    void tick_health() {
        double now = monotonic_sec();
        if ((now - last_caps_at_) >= 2.0) {
            last_caps_at_ = now;
            auto active_peers = peers_.active(now);
            if (!active_peers.empty()) {
                send_caps(active_peers);
            } else {
                if (activity_logger_->is_feature_connected("gcs_peer")) {
                    activity_logger_->set_feature_connected("gcs_peer", false);
                }
                auto bcasts = local_ipv4_bcasts();
                if (!bcasts.empty()) send_caps(bcasts);
            }
        }
        if ((now - last_health_at_) < 2.0) return;
        last_health_at_ = now;
        uint32_t t_ms = static_cast<uint32_t>((now - t0_) * 1000.0);
        auto [temp_c, thrott] = read_rpi_health();
        uint8_t hb[9] = {0, 0, 0, 0, 18, 8, 0, 4, 3};
        send_mav(0, hb, sizeof(hb));

        auto send_nvf = [&](const char* name, float val) {
            uint8_t pay[18]{};
            std::memcpy(pay, &t_ms, 4);
            std::memcpy(pay + 4, &val, 4);
            std::memcpy(pay + 8, name, std::min<size_t>(10, std::strlen(name)));
            send_mav(251, pay, sizeof(pay));
        };
        if (temp_c.has_value()) send_nvf("rpi_temp_c", static_cast<float>(*temp_c));
        if (thrott.has_value()) {
            send_nvf("rpi_thrott", static_cast<float>(*thrott));
            if ((*thrott & 0x1U) && (now - last_uv_warn_at_) >= 10.0) {
                last_uv_warn_at_ = now;
                char msg[64];
                std::snprintf(msg, sizeof(msg), "RPi5 UNDERVOLTAGE 0x%X", *thrott);
                uint8_t st[51]{};
                st[0] = 3;
                std::memcpy(st + 1, msg, std::min<size_t>(50, std::strlen(msg)));
                send_mav(253, st, sizeof(st));
                LogOptions opt; opt.now_s = now;
                char det[48];
                std::snprintf(det, sizeof(det), "{\"throttled\":\"0x%X\"}", *thrott);
                opt.details_json = det;
                activity_logger_->log("SYSTEM", "INTERNAL", "RPI_HEALTH", "RPI_UNDERVOLTAGE", msg, opt);
            }
        }
        if (!cam_err_msg_.empty() && (now - last_uv_warn_at_) >= 8.0) {
            last_uv_warn_at_ = now;
            uint8_t st[51]{};
            st[0] = 4;
            std::memcpy(st + 1, cam_err_msg_.data(), std::min<size_t>(50, cam_err_msg_.size()));
            send_mav(253, st, sizeof(st));
        }

        char h_sum[128], h_det[192];
        std::snprintf(h_sum, sizeof(h_sum), "RPi health: temp=%s",
                      temp_c ? (std::to_string(*temp_c).substr(0, 5) + "C").c_str() : "N/A");
        std::snprintf(h_det, sizeof(h_det), "{\"temp_c\":%s,\"throttled\":%u}",
                      temp_c ? std::to_string(*temp_c).substr(0, 5).c_str() : "null",
                      thrott.value_or(0));
        LogOptions hopt; hopt.now_s = now; hopt.details_json = h_det;
        activity_logger_->log_throttled("rpi_health", 15.0, "SYSTEM", "INTERNAL", "RPI_HEALTH", "RPI_HEALTH_TICK", h_sum, "", hopt);

        if (stream_) {
            char c_sum[128], c_det[192];
            std::snprintf(c_sum, sizeof(c_sum), "Camera streaming %dx%d@%.0ffps (frames_sent=%llu)",
                          width_, height_, fps_, static_cast<unsigned long long>(frames_sent_));
            std::snprintf(c_det, sizeof(c_det), "{\"width\":%d,\"height\":%d,\"fps\":%.1f,\"frames_sent\":%llu}",
                          width_, height_, fps_, static_cast<unsigned long long>(frames_sent_));
            LogOptions copt; copt.now_s = now; copt.details_json = c_det;
            activity_logger_->log_throttled("cam_stats", 15.0, "CAMERA", "TX", "CAMERA", "CAM_STREAM_STATS", c_sum, "camera", copt);
        }
    }

    std::string role_;
    int cam_id_;
    int cam_port_;
    int mav_port_;
    std::string device_req_;
    int width_;
    int height_;
    double fps_;
    int quality_;
    PeerRegistry peers_;
    int cam_sock_ = -1;
    int mav_sock_ = -1;
    std::optional<CameraDescriptor> desc_;
    std::unique_ptr<ICameraStream> stream_;
    double last_probe_at_ = 0.0;
    double last_health_at_ = 0.0;
    double last_caps_at_ = 0.0;
    double last_uv_warn_at_ = 0.0;
    double last_frame_at_ = 0.0;
    double t0_;
    uint32_t frame_seq_ = 0;
    uint64_t frames_sent_ = 0;
    uint8_t mav_seq_ = 0;
    std::string cam_err_msg_;
    int cam_pwr_chip_ = -1;
    GpioLine cam_pwr_line_;
    RpiKillMonitor kill_mon_;
    std::shared_ptr<RpiActivityLogger> activity_logger_;
    RpiAutoVideoRecorder auto_rec_;
};

}  // namespace
}  // namespace isdc

int main(int argc, char** argv) {
    isdc::StandaloneCamCompanion::Args args;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--diag-wiring") return isdc::diag_rpi5_lora_cli(true);
        if (a == "--diag-lora") return isdc::diag_rpi5_lora_cli(false);
        auto next_val = [&](std::string& out) -> bool {
            if (i + 1 >= argc) return false;
            out = argv[++i];
            return true;
        };
        std::string v;
        if (a == "--device" && next_val(v)) args.device = v;
        else if (a == "--role" && next_val(v)) args.role = v;
        else if (a == "--width" && next_val(v)) args.width = std::stoi(v);
        else if (a == "--height" && next_val(v)) args.height = std::stoi(v);
        else if (a == "--fps" && next_val(v)) args.fps = std::stod(v);
        else if (a == "--quality" && next_val(v)) args.quality = std::stoi(v);
        else if (a == "--gcs-host" && next_val(v)) args.gcs_host = v;
        else if (a == "--cam1-port" && next_val(v)) args.cam1_port = std::stoi(v);
        else if (a == "--cam2-port" && next_val(v)) args.cam2_port = std::stoi(v);
        else if (a == "--mav-port" && next_val(v)) args.mav_port = std::stoi(v);
        else if (a == "-h" || a == "--help") {
            std::puts("Usage: isdc_companion [--device auto] [--role front|downward] [--width 640] [--height 480] [--fps 15] [--quality 55] [--gcs-host auto] [--cam1-port 5600] [--cam2-port 5601] [--mav-port 14550] [--diag-lora] [--diag-wiring]");
            return 0;
        }
    }

    ::signal(SIGTERM, isdc::handle_sig);
    ::signal(SIGINT, isdc::handle_sig);
    isdc::StandaloneCamCompanion comp(args);
    comp.run();
    return 0;
}
