#include "lora_hardware.hpp"
#include "aes128_kill.hpp"
#include "common.hpp"

#include <arpa/inet.h>
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <linux/gpio.h>
#include <linux/i2c-dev.h>
#include <linux/spi/spidev.h>
#include <netinet/in.h>
#include <sstream>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace fs = std::filesystem;

namespace isdc {

namespace {

std::string realpath_safe(const std::string& p) {
    if (p.empty()) return "";
    std::error_code ec;
    auto c = fs::canonical(p, ec);
    return ec ? p : c.string();
}

std::string normalize_wire_kill_state(std::string st) {
    for (char& c : st) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    if (st == "NORMAL") return "ARMED_OK";
    if (st == "KILLING_INITIATED" || st == "KILL" || st == "KILL_TRIGGERED") return "TRIGGERED";
    if (st == "ARMED_OK" || st == "TRIGGERED" || st == "UNKNOWN" || st == "NO_LORA") return st;
    return "UNKNOWN";
}

std::string spotter_display_state(const std::string& wire_state) {
    if (wire_state == "TRIGGERED" || wire_state == "KILLING_INITIATED") return "KILLING_INITIATED";
    if (wire_state == "ARMED_OK" || wire_state == "NORMAL") return "NORMAL";
    if (wire_state == "NO_LORA") return "NO_LORA";
    return "UNKNOWN";
}

const char* spotter_kill_opted_json(const std::string& disp_state) {
    if (disp_state == "KILLING_INITIATED") return "true";
    if (disp_state == "NORMAL") return "false";
    return "null";
}

std::string spotter_toggle_phrase(const std::string& disp_state) {
    if (disp_state == "KILLING_INITIATED") return "KILLING_INITIATED (Spotter toggle ON)";
    if (disp_state == "NORMAL") return "NORMAL (Spotter toggle OFF)";
    if (disp_state == "NO_LORA") return "UNKNOWN (no LoRa RF chip)";
    return "UNKNOWN (Spotter TX offline)";
}

// Lightweight JSON extractors for {"role":"ISDC_LORA_RX",...} lines
std::optional<std::string> json_extract_str(const std::string& s, const std::string& key) {
    std::string pat = "\"" + key + "\"";
    size_t k = s.find(pat);
    if (k == std::string::npos) return std::nullopt;
    size_t col = s.find(':', k + pat.size());
    if (col == std::string::npos) return std::nullopt;
    size_t q1 = s.find('"', col + 1);
    if (q1 == std::string::npos) return std::nullopt;
    size_t q2 = s.find('"', q1 + 1);
    if (q2 == std::string::npos) return std::nullopt;
    return s.substr(q1 + 1, q2 - q1 - 1);
}

std::optional<double> json_extract_num(const std::string& s, const std::string& key) {
    std::string pat = "\"" + key + "\"";
    size_t k = s.find(pat);
    if (k == std::string::npos) return std::nullopt;
    size_t col = s.find(':', k + pat.size());
    if (col == std::string::npos) return std::nullopt;
    size_t i = col + 1;
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
    if (i >= s.size()) return std::nullopt;
    if (s[i] == '"') {
        size_t q2 = s.find('"', i + 1);
        if (q2 == std::string::npos) return std::nullopt;
        try { return std::stod(s.substr(i + 1, q2 - i - 1)); } catch (...) { return std::nullopt; }
    }
    try {
        size_t end = 0;
        double v = std::stod(s.substr(i), &end);
        return end > 0 ? std::optional<double>(v) : std::nullopt;
    } catch (...) {
        return std::nullopt;
    }
}

double g_last_probe_diag_at = 0.0;

}  // namespace

GpioLine::~GpioLine() { release(); }

bool GpioLine::request_output(int chip_fd, int pin, int initial_val) {
    release();
    if (chip_fd < 0 || pin < 0) return false;
#ifdef GPIO_V2_GET_LINE_IOCTL
    gpio_v2_line_request req{};
    req.offsets[0] = static_cast<uint32_t>(pin);
    req.num_lines = 1;
    std::snprintf(req.consumer, sizeof(req.consumer), "isdc-companion");
    req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
    req.config.num_attrs = 1;
    req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
    req.config.attrs[0].attr.values = initial_val ? 1ULL : 0ULL;
    req.config.attrs[0].mask = 1ULL;
    if (::ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req) == 0 && req.fd >= 0) {
        line_fd_ = req.fd;
        pin_ = pin;
        v2_ = true;
        return true;
    }
#endif
    gpiohandle_request hreq{};
    hreq.lineoffsets[0] = static_cast<uint32_t>(pin);
    hreq.lines = 1;
    hreq.flags = GPIOHANDLE_REQUEST_OUTPUT;
    hreq.default_values[0] = initial_val ? 1 : 0;
    std::snprintf(hreq.consumer_label, sizeof(hreq.consumer_label), "isdc-companion");
    if (::ioctl(chip_fd, GPIO_GET_LINEHANDLE_IOCTL, &hreq) == 0 && hreq.fd >= 0) {
        line_fd_ = hreq.fd;
        pin_ = pin;
        v2_ = false;
        return true;
    }
    return false;
}

bool GpioLine::request_input(int chip_fd, int pin, int pull_mode) {
    release();
    if (chip_fd < 0 || pin < 0) return false;
#ifdef GPIO_V2_GET_LINE_IOCTL
    gpio_v2_line_request req{};
    req.offsets[0] = static_cast<uint32_t>(pin);
    req.num_lines = 1;
    std::snprintf(req.consumer, sizeof(req.consumer), "isdc-companion");
    req.config.flags = GPIO_V2_LINE_FLAG_INPUT;
    if (pull_mode == 1) req.config.flags |= GPIO_V2_LINE_FLAG_BIAS_PULL_UP;
    else if (pull_mode == 2) req.config.flags |= GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
    if (::ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req) == 0 && req.fd >= 0) {
        line_fd_ = req.fd;
        pin_ = pin;
        v2_ = true;
        return true;
    }
#endif
    gpiohandle_request hreq{};
    hreq.lineoffsets[0] = static_cast<uint32_t>(pin);
    hreq.lines = 1;
    hreq.flags = GPIOHANDLE_REQUEST_INPUT;
    std::snprintf(hreq.consumer_label, sizeof(hreq.consumer_label), "isdc-companion");
    if (::ioctl(chip_fd, GPIO_GET_LINEHANDLE_IOCTL, &hreq) == 0 && hreq.fd >= 0) {
        line_fd_ = hreq.fd;
        pin_ = pin;
        v2_ = false;
        return true;
    }
    return false;
}

bool GpioLine::write(int val) {
    if (line_fd_ < 0) return false;
#ifdef GPIO_V2_LINE_SET_VALUES_IOCTL
    if (v2_) {
        gpio_v2_line_values vals{};
        vals.mask = 1ULL;
        vals.bits = val ? 1ULL : 0ULL;
        return ::ioctl(line_fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &vals) == 0;
    }
#endif
    gpiohandle_data data{};
    data.values[0] = val ? 1 : 0;
    return ::ioctl(line_fd_, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) == 0;
}

int GpioLine::read() const {
    if (line_fd_ < 0) return -1;
#ifdef GPIO_V2_LINE_GET_VALUES_IOCTL
    if (v2_) {
        gpio_v2_line_values vals{};
        vals.mask = 1ULL;
        if (::ioctl(line_fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &vals) == 0) {
            return (vals.bits & 1ULL) ? 1 : 0;
        }
        return -1;
    }
#endif
    gpiohandle_data data{};
    if (::ioctl(line_fd_, GPIOHANDLE_GET_LINE_VALUES_IOCTL, &data) == 0) {
        return data.values[0] ? 1 : 0;
    }
    return -1;
}

void GpioLine::release() {
    if (line_fd_ >= 0) {
        ::close(line_fd_);
        line_fd_ = -1;
    }
    pin_ = -1;
}

int open_rpi_gpiochip() {
    for (int idx : {0, 4}) {
        std::string p = "/dev/gpiochip" + std::to_string(idx);
        int fd = ::open(p.c_str(), O_RDONLY | O_CLOEXEC);
        if (fd >= 0) return fd;
    }
    return -1;
}

Sx127xDriver::Sx127xDriver(int spi_fd, uint32_t spi_hz, int chip_fd,
                           std::unique_ptr<GpioLine> cs_line,
                           std::unique_ptr<GpioLine> rst_line,
                           std::unique_ptr<GpioLine> dio0_line,
                           double freq, int hw_cs)
    : spi_fd_(spi_fd), spi_hz_(spi_hz), chip_fd_(chip_fd),
      cs_line_(std::move(cs_line)), rst_line_(std::move(rst_line)), dio0_line_(std::move(dio0_line)),
      freq_mhz_(freq) {
    std::string cs_lbl = (cs_line_ && cs_line_->is_open()) ? ("GPIO" + std::to_string(cs_line_->pin())) : ("CE" + std::to_string(hw_cs));
    std::string rst_lbl = (rst_line_ && rst_line_->is_open()) ? ("GPIO" + std::to_string(rst_line_->pin())) : "none";
    char fbuf[32];
    std::snprintf(fbuf, sizeof(fbuf), "%.1f", freq_mhz_);
    name_ = std::string("SX1278@") + fbuf + "(" + cs_lbl + "/RST=" + rst_lbl + ")";
    init_radio();
}

Sx127xDriver::~Sx127xDriver() { close(); }

void Sx127xDriver::close() {
    if (spi_fd_ >= 0) { ::close(spi_fd_); spi_fd_ = -1; }
    if (cs_line_) cs_line_->release();
    if (rst_line_) rst_line_->release();
    if (dio0_line_) dio0_line_->release();
    if (chip_fd_ >= 0) { ::close(chip_fd_); chip_fd_ = -1; }
}

std::vector<uint8_t> Sx127xDriver::xfer(const std::vector<uint8_t>& tx) {
    std::vector<uint8_t> rx(tx.size(), 0);
    if (spi_fd_ < 0 || tx.empty()) return rx;
    if (cs_line_ && cs_line_->is_open()) cs_line_->write(0);
    spi_ioc_transfer tr{};
    tr.tx_buf = reinterpret_cast<uintptr_t>(tx.data());
    tr.rx_buf = reinterpret_cast<uintptr_t>(rx.data());
    tr.len = static_cast<uint32_t>(tx.size());
    tr.speed_hz = spi_hz_;
    tr.bits_per_word = 8;
    ::ioctl(spi_fd_, SPI_IOC_MESSAGE(1), &tr);
    if (cs_line_ && cs_line_->is_open()) cs_line_->write(1);
    return rx;
}

uint8_t Sx127xDriver::rreg(uint8_t reg) {
    return xfer({static_cast<uint8_t>(reg & 0x7F), 0x00})[1];
}

void Sx127xDriver::wreg(uint8_t reg, uint8_t val) {
    xfer({static_cast<uint8_t>(reg | 0x80), val});
}

void Sx127xDriver::init_radio() {
    if (rst_line_ && rst_line_->is_open()) {
        rst_line_->write(0);
        ::usleep(10000);
        rst_line_->write(1);
        ::usleep(15000);
    }
    wreg(0x01, 0x80);
    ::usleep(10000);
    uint64_t frf = static_cast<uint64_t>(std::llround((freq_mhz_ * 1000000.0) / (32000000.0 / (1ULL << 19))));
    wreg(0x06, static_cast<uint8_t>((frf >> 16) & 0xFF));
    wreg(0x07, static_cast<uint8_t>((frf >> 8) & 0xFF));
    wreg(0x08, static_cast<uint8_t>(frf & 0xFF));
    wreg(0x09, 0x8F);
    wreg(0x1D, 0x72);
    wreg(0x1E, 0x74);
    wreg(0x39, 0x12);
    wreg(0x0E, 0x00);
    wreg(0x0F, 0x00);
    wreg(0x12, 0xFF);
    wreg(0x01, 0x85);
}

std::optional<RxPacket> Sx127xDriver::poll_rx() {
    uint8_t irq = rreg(0x12);
    if (!(irq & 0x40)) return std::nullopt;
    bool crc_err = (irq & 0x20) != 0;
    wreg(0x12, 0xFF);
    if (crc_err) return std::nullopt;
    uint8_t n = rreg(0x13);
    uint8_t addr = rreg(0x10);
    wreg(0x0D, addr);
    RxPacket pkt;
    size_t count = std::min<size_t>(64, n);
    pkt.raw.reserve(count);
    for (size_t i = 0; i < count; ++i) pkt.raw.push_back(rreg(0x00));
    int8_t snr_raw = static_cast<int8_t>(rreg(0x19));
    pkt.snr_db = static_cast<double>(snr_raw) / 4.0;
    pkt.rssi_dbm = (freq_mhz_ < 700.0 ? -164 : -157) + static_cast<int>(rreg(0x1A));
    return pkt;
}

void Sx127xDriver::send_tx(const uint8_t* data, size_t len) {
    wreg(0x01, 0x81);
    wreg(0x0D, 0x00);
    wreg(0x0E, 0x00);
    for (size_t i = 0; i < len; ++i) wreg(0x00, data[i]);
    wreg(0x22, static_cast<uint8_t>(len));
    wreg(0x12, 0xFF);
    wreg(0x01, 0x83);
    double t0 = monotonic_sec();
    while ((monotonic_sec() - t0) < 0.2) {
        if (rreg(0x12) & 0x08) break;
        ::usleep(2000);
    }
    wreg(0x12, 0xFF);
    wreg(0x01, 0x85);
}

bool Sx127xDriver::ensure_rx_healthy() {
    uint8_t ver = rreg(0x42);
    if (ver != 0x12 && ver != 0x11 && ver != 0x13 && ver != 0x22) {
        ++spi_miss_streak_;
        if (spi_miss_streak_ < 2) return true;
        std::printf("[ISDC-CAM] LoRa SPI watchdog failed on %s: reg42=0x%02x\n", name_.c_str(), ver);
        std::fflush(stdout);
        return false;
    }
    spi_miss_streak_ = 0;
    if ((rreg(0x01) & 0x87) != 0x85) init_radio();
    return true;
}

std::unique_ptr<IRadioDriver> probe_rpi5_lora() {
    auto env_map = load_companion_env();
    std::string dis = trim_copy(get_env_setting(env_map, "LORA_DISABLE_SPI"));
    for (char& c : dis) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (dis == "1" || dis == "true" || dis == "yes") return nullptr;

    double freq_mhz = 433.2;
    try {
        std::string fs_s = get_env_setting(env_map, "LORA_FREQ_MHZ", "433.2");
        if (!fs_s.empty()) freq_mhz = std::stod(fs_s);
    } catch (...) {}

    uint32_t spi_hz = 500000;
    try {
        int hz = std::stoi(get_env_setting(env_map, "LORA_SPI_HZ", "500000"));
        spi_hz = static_cast<uint32_t>(std::max(100000, std::min(4000000, hz)));
    } catch (...) {}

    int cfg_bus = -1, cfg_dev_cs = -1, cfg_man_cs = -1, cfg_rst = -1, cfg_dio0 = -1;
    bool has_bus = env_opt_int(env_map, "LORA_SPI_BUS", cfg_bus);
    bool has_dev_cs = env_opt_int(env_map, "LORA_SPI_CS", cfg_dev_cs);
    bool has_man_cs = env_opt_int(env_map, "LORA_CS_GPIO", cfg_man_cs);
    bool has_rst = env_opt_int(env_map, "LORA_RST_GPIO", cfg_rst);
    bool has_dio0 = env_opt_int(env_map, "LORA_DIO0_GPIO", cfg_dio0);

    int chip_fd = open_rpi_gpiochip();

    struct Cand { int bus, dev_cs, man_cs, rst; };
    std::vector<Cand> cands;
    if (has_man_cs || has_rst || has_bus || has_dev_cs) {
        cands.push_back({has_bus ? cfg_bus : 0, has_dev_cs ? cfg_dev_cs : 0, has_man_cs ? cfg_man_cs : -1, has_rst ? cfg_rst : -1});
    }
    for (int rst : {24, 25, 22, 17, 27, -1}) cands.push_back({0, 0, -1, rst});
    for (int mcs : {5, 7}) {
        for (int rst : {24, 25, 22, -1}) {
            if (rst != mcs) cands.push_back({0, 0, mcs, rst});
        }
    }

    std::vector<std::string> diag_samples;
    std::vector<std::tuple<int, int, int, int>> seen;
    for (const auto& c : cands) {
        auto key = std::make_tuple(c.bus, c.dev_cs, c.man_cs, c.rst);
        if (std::find(seen.begin(), seen.end(), key) != seen.end()) continue;
        seen.push_back(key);

        std::string spidev = "/dev/spidev" + std::to_string(c.bus) + "." + std::to_string(c.dev_cs);
        std::error_code ec;
        if (!fs::exists(spidev, ec)) continue;
        if (c.man_cs >= 0 && chip_fd < 0) continue;

        int sfd = ::open(spidev.c_str(), O_RDWR | O_CLOEXEC);
        if (sfd < 0) continue;
        uint8_t mode = SPI_MODE_0;
        uint8_t bits = 8;
        ::ioctl(sfd, SPI_IOC_WR_MODE, &mode);
        ::ioctl(sfd, SPI_IOC_WR_BITS_PER_WORD, &bits);
        ::ioctl(sfd, SPI_IOC_WR_MAX_SPEED_HZ, &spi_hz);

        auto cs_line = std::make_unique<GpioLine>();
        auto rst_line = std::make_unique<GpioLine>();
        if (chip_fd >= 0) {
            if (c.man_cs >= 0) cs_line->request_output(chip_fd, c.man_cs, 1);
            if (c.rst >= 0 && rst_line->request_output(chip_fd, c.rst, 1)) {
                rst_line->write(0);
                ::usleep(10000);
                rst_line->write(1);
                ::usleep(35000);
            }
        }

        uint8_t vers[2] = {0, 0};
        for (int k = 0; k < 2; ++k) {
            uint8_t tx[2] = {0x42, 0x00}, rx[2] = {0, 0};
            if (cs_line->is_open()) cs_line->write(0);
            spi_ioc_transfer tr{};
            tr.tx_buf = reinterpret_cast<uintptr_t>(tx);
            tr.rx_buf = reinterpret_cast<uintptr_t>(rx);
            tr.len = 2;
            tr.speed_hz = spi_hz;
            tr.bits_per_word = 8;
            ::ioctl(sfd, SPI_IOC_MESSAGE(1), &tr);
            if (cs_line->is_open()) cs_line->write(1);
            vers[k] = rx[1];
        }

        if ((c.man_cs < 0 && c.dev_cs == 0 && (c.rst == 24 || c.rst == 25 || c.rst == 22 || c.rst < 0)) ||
            (c.man_cs == 5 && (c.rst == 24 || c.rst == 25))) {
            char buf[64];
            std::string lbl = c.man_cs >= 0 ? ("GPIO" + std::to_string(c.man_cs)) : "CE0";
            std::snprintf(buf, sizeof(buf), "%s/RST=%s:0x%02x/0x%02x",
                          lbl.c_str(), c.rst >= 0 ? std::to_string(c.rst).c_str() : "None", vers[0], vers[1]);
            diag_samples.emplace_back(buf);
        }

        auto is_sx = [](uint8_t v) { return v == 0x12 || v == 0x11 || v == 0x13 || v == 0x22; };
        if (is_sx(vers[0]) && vers[0] == vers[1]) {
            auto dio0_line = std::make_unique<GpioLine>();
            if (has_dio0 && chip_fd >= 0 && cfg_dio0 != c.man_cs && cfg_dio0 != c.rst) {
                dio0_line->request_input(chip_fd, cfg_dio0, 2);
            }
            return std::make_unique<Sx127xDriver>(
                sfd, spi_hz, chip_fd, std::move(cs_line), std::move(rst_line), std::move(dio0_line),
                freq_mhz, c.dev_cs);
        }

        ::close(sfd);
    }

    double now_m = monotonic_sec();
    if (!diag_samples.empty() && (now_m - g_last_probe_diag_at) >= 20.0) {
        g_last_probe_diag_at = now_m;
        std::string joined;
        for (size_t i = 0; i < diag_samples.size(); ++i) {
            if (i > 0) joined += ", ";
            joined += diag_samples[i];
        }
        std::printf("[ISDC-CAM] LoRa SPI0 probe found no SX1278 (%s)\n", joined.c_str());
        std::fflush(stdout);
    }
    if (chip_fd >= 0) ::close(chip_fd);
    return nullptr;
}

DirectGpioKill::DirectGpioKill() {
    auto env_map = load_companion_env();
    int pin = -1;
    if (env_opt_int(env_map, "KILL_IN_GPIO", pin)) in_pin_ = pin;
    if (env_opt_int(env_map, "KILL_OUT_GPIO", pin)) out_pin_ = pin;
    std::string ial = get_env_setting(env_map, "KILL_IN_ACTIVE_LOW", "1");
    in_active_low_ = (ial != "0" && ial != "false" && ial != "no");
    std::string oah = get_env_setting(env_map, "KILL_OUT_ACTIVE_HIGH", "1");
    out_active_high_ = (oah != "0" && oah != "false" && oah != "no");
    if (!in_pin_.has_value() && !out_pin_.has_value()) return;
    chip_fd_ = open_rpi_gpiochip();
    if (chip_fd_ < 0) {
        in_pin_.reset();
        out_pin_.reset();
        return;
    }
    if (in_pin_.has_value() && !in_line_.request_input(chip_fd_, *in_pin_, in_active_low_ ? 1 : 2)) {
        in_pin_.reset();
    }
    if (out_pin_.has_value() && !out_line_.request_output(chip_fd_, *out_pin_, out_active_high_ ? 0 : 1)) {
        out_pin_.reset();
    }
}

DirectGpioKill::~DirectGpioKill() { close(); }

bool DirectGpioKill::poll_triggered() {
    if (!in_line_.is_open()) return false;
    int lvl = in_line_.read();
    if (lvl < 0) return false;
    bool active = in_active_low_ ? (lvl == 0) : (lvl == 1);
    if (active) ++assert_count_;
    else assert_count_ = 0;
    return assert_count_ >= 3;
}

void DirectGpioKill::set_relay_killed(bool killed) {
    if (!out_line_.is_open()) return;
    int lvl = killed ? (out_active_high_ ? 1 : 0) : (out_active_high_ ? 0 : 1);
    out_line_.write(lvl);
}

void DirectGpioKill::close() {
    in_line_.release();
    out_line_.release();
    if (chip_fd_ >= 0) { ::close(chip_fd_); chip_fd_ = -1; }
}

UsbEspKillRxReader::UsbEspKillRxReader(std::function<std::vector<std::string>()> exclude_fn)
    : exclude_ports_fn_(std::move(exclude_fn)) {}

UsbEspKillRxReader::~UsbEspKillRxReader() { close(); }

std::optional<UsbRxMessage> UsbEspKillRxReader::parse_rx_json(const std::string& line) {
    std::string s = trim_copy(line);
    if (s.empty() || s[0] != '{') return std::nullopt;
    auto role = json_extract_str(s, "role");
    if (!role.has_value() || *role != "ISDC_LORA_RX") return std::nullopt;

    UsbRxMessage msg;
    msg.raw_line = s;
    std::string st = normalize_wire_kill_state(json_extract_str(s, "kill_switch_state").value_or("UNKNOWN"));
    msg.state = st;
    msg.rssi = static_cast<int>(std::llround(json_extract_num(s, "lora_rssi").value_or(-127.0)));
    msg.snr = json_extract_num(s, "lora_snr").value_or(-20.0);
    msg.freq_mhz = json_extract_num(s, "freq_mhz").value_or(433.2);
    msg.rf_chip = json_extract_str(s, "rf_chip").value_or("SX1278");
    msg.reg42 = json_extract_str(s, "reg42").value_or("");
    return msg;
}

void UsbEspKillRxReader::close() {
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
    port_label_.clear();
    claimed_port.clear();
    rf_label = "none";
    rx_buf_.clear();
}

void UsbEspKillRxReader::ensure_open(double now_s) {
    if (fd_ >= 0) {
        if (claimed_port.empty() && (now_s - probe_started_at_) >= 3.0) {
            if (!port_label_.empty()) rejected_until_[port_label_] = now_s + 6.0;
            close();
        } else if (!claimed_port.empty() && last_msg_at_ > 0.0 && (now_s - last_msg_at_) > 3.5) {
            close();
        }
        return;
    }

    if (probe_idx_ >= probe_queue_.size()) {
        if ((now_s - last_scan_) < 1.5) return;
        last_scan_ = now_s;
        std::vector<std::string> excluded;
        if (exclude_ports_fn_) {
            for (const auto& p : exclude_ports_fn_()) {
                if (!p.empty()) excluded.push_back(realpath_safe(p));
            }
        }
        probe_queue_.clear();
        std::error_code ec;
        if (fs::exists("/dev", ec)) {
            std::vector<std::string> cands;
            for (const auto& e : fs::directory_iterator("/dev", ec)) {
                std::string n = e.path().filename().string();
                if (n.rfind("ttyUSB", 0) == 0 || n.rfind("ttyACM", 0) == 0) cands.push_back(e.path().string());
            }
            std::sort(cands.begin(), cands.end());
            for (const auto& p : cands) {
                if (std::find(excluded.begin(), excluded.end(), realpath_safe(p)) != excluded.end()) continue;
                auto it = rejected_until_.find(p);
                if (it != rejected_until_.end() && it->second > now_s) continue;
                probe_queue_.push_back(p);
            }
        }
        probe_idx_ = 0;
    }

    while (probe_idx_ < probe_queue_.size()) {
        std::string dev = probe_queue_[probe_idx_++];
        int pfd = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (pfd < 0) continue;
        termios attrs{};
        if (tcgetattr(pfd, &attrs) != 0) { ::close(pfd); continue; }
        attrs.c_iflag = 0;
        attrs.c_oflag = 0;
        attrs.c_lflag = 0;
        attrs.c_cflag = (attrs.c_cflag & ~static_cast<tcflag_t>(CBAUD | CRTSCTS | HUPCL)) | CS8 | CREAD | CLOCAL;
        cfsetispeed(&attrs, B115200);
        cfsetospeed(&attrs, B115200);
        if (tcsetattr(pfd, TCSANOW, &attrs) != 0) { ::close(pfd); continue; }
        unsigned int bits = TIOCM_DTR | TIOCM_RTS;
        ::ioctl(pfd, TIOCMBIC, &bits);
        tcflush(pfd, TCIFLUSH);
        fd_ = pfd;
        port_label_ = dev;
        claimed_port.clear();
        probe_started_at_ = now_s;
        rx_buf_.clear();
        return;
    }
}

std::vector<UsbRxMessage> UsbEspKillRxReader::poll_updates(std::optional<double> now_s) {
    double ts = now_s.value_or(monotonic_sec());
    ensure_open(ts);
    if (fd_ < 0) return {};

    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(fd_, &rfds);
    timeval tv{0, 0};
    if (::select(fd_ + 1, &rfds, nullptr, nullptr, &tv) <= 0 || !FD_ISSET(fd_, &rfds)) return {};

    uint8_t chunk[2048];
    ssize_t n = ::read(fd_, chunk, sizeof(chunk));
    if (n <= 0) {
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) close();
        return {};
    }
    rx_buf_.insert(rx_buf_.end(), chunk, chunk + n);
    if (rx_buf_.size() > 4096) rx_buf_.erase(rx_buf_.begin(), rx_buf_.end() - 1024);

    if (claimed_port.empty()) {
        bool has_mav = std::find(chunk, chunk + n, 0xFD) != (chunk + n) || std::find(chunk, chunk + n, 0xFE) != (chunk + n);
        bool has_brace = std::find(rx_buf_.begin(), rx_buf_.end(), '{') != rx_buf_.end();
        if (has_mav && !has_brace) {
            if (!port_label_.empty()) rejected_until_[port_label_] = ts + 15.0;
            close();
            return {};
        }
    }

    std::vector<UsbRxMessage> updates;
    while (true) {
        auto it = std::find(rx_buf_.begin(), rx_buf_.end(), '\n');
        if (it == rx_buf_.end()) break;
        std::string line(rx_buf_.begin(), it);
        rx_buf_.erase(rx_buf_.begin(), it + 1);
        auto parsed = parse_rx_json(line);
        if (parsed.has_value()) {
            if (claimed_port.empty() && !port_label_.empty()) {
                claimed_port = port_label_;
                std::printf("[ISDC-CAM] Drone ESP32 LoRa RX locked on %s (%s@%.1fMHz)\n",
                            claimed_port.c_str(), parsed->rf_chip.c_str(), parsed->freq_mhz);
                std::fflush(stdout);
            }
            char fbuf[32];
            std::snprintf(fbuf, sizeof(fbuf), "%.1f", parsed->freq_mhz);
            rf_label = parsed->rf_chip + "@" + fbuf + "(USB:" + fs::path(port_label_).filename().string() + ")";
            freq_mhz = parsed->freq_mhz;
            last_msg_at_ = ts;
            parsed->port = port_label_;
            updates.push_back(std::move(*parsed));
        }
    }
    return updates;
}

RpiI2cBmeFallback::RpiI2cBmeFallback(int b) : bus(b) {}

bool RpiI2cBmeFallback::probe() {
    std::string path = "/dev/i2c-" + std::to_string(bus);
    std::error_code ec;
    if (!fs::exists(path, ec)) return false;

    auto i2c_read = [](int fd, uint8_t reg, uint8_t* out, size_t n) -> bool {
        if (::write(fd, &reg, 1) != 1) return false;
        return ::read(fd, out, n) == static_cast<ssize_t>(n);
    };
    auto i2c_write = [](int fd, uint8_t reg, uint8_t val) -> bool {
        uint8_t buf[2] = {reg, val};
        return ::write(fd, buf, 2) == 2;
    };

    for (int a : {0x76, 0x77}) {
        int fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
        if (fd < 0) continue;
        if (::ioctl(fd, I2C_SLAVE, a) != 0) { ::close(fd); continue; }
        uint8_t cid = 0;
        if (!i2c_read(fd, 0xD0, &cid, 1) || (cid != 0x60 && cid != 0x58)) {
            ::close(fd);
            continue;
        }
        uint8_t b1[24]{};
        if (!i2c_read(fd, 0x88, b1, sizeof(b1))) { ::close(fd); continue; }
        std::memcpy(&cal_.T1, b1 + 0, 2);
        std::memcpy(&cal_.T2, b1 + 2, 2);
        std::memcpy(&cal_.T3, b1 + 4, 2);
        std::memcpy(&cal_.P1, b1 + 6, 2);
        std::memcpy(&cal_.P2, b1 + 8, 2);
        std::memcpy(&cal_.P3, b1 + 10, 2);
        std::memcpy(&cal_.P4, b1 + 12, 2);
        std::memcpy(&cal_.P5, b1 + 14, 2);
        std::memcpy(&cal_.P6, b1 + 16, 2);
        std::memcpy(&cal_.P7, b1 + 18, 2);
        std::memcpy(&cal_.P8, b1 + 20, 2);
        std::memcpy(&cal_.P9, b1 + 22, 2);
        if (cid == 0x60) {
            uint8_t h1 = 0, e[7]{};
            if (i2c_read(fd, 0xA1, &h1, 1) && i2c_read(fd, 0xE1, e, 7)) {
                cal_.H1 = h1;
                std::memcpy(&cal_.H2, e + 0, 2);
                cal_.H3 = e[2];
                int h4 = (static_cast<int>(e[3]) << 4) | (e[4] & 0x0F);
                int h5 = (static_cast<int>(e[5]) << 4) | (e[4] >> 4);
                cal_.H4 = static_cast<int16_t>(h4 >= 2048 ? h4 - 4096 : h4);
                cal_.H5 = static_cast<int16_t>(h5 >= 2048 ? h5 - 4096 : h5);
                cal_.H6 = static_cast<int8_t>(e[6]);
                i2c_write(fd, 0xF2, 0x01);
            }
        }
        i2c_write(fd, 0xF5, 0xA0);
        i2c_write(fd, 0xF4, 0x27);
        ::close(fd);
        addr = a;
        chip_id = cid;
        announced = false;
        std::printf("[ISDC-I2C] RPi I2C1 detected 0x%02X on %s@0x%02X\n", cid, path.c_str(), a);
        std::fflush(stdout);
        return true;
    }

    int fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    if (fd >= 0) {
        if (::ioctl(fd, I2C_SLAVE, 0x38) == 0) {
            uint8_t cmd71 = 0x71;
            uint8_t st = 0;
            if (::write(fd, &cmd71, 1) == 1 && ::read(fd, &st, 1) == 1) {
                if ((st & 0x18) != 0x18) {
                    uint8_t init_cmd[3] = {0xBE, 0x08, 0x00};
                    ssize_t w = ::write(fd, init_cmd, 3);
                    (void)w;
                    ::usleep(10000);
                }
                ::close(fd);
                addr = 0x38;
                chip_id = 0x38;
                announced = false;
                std::printf("[ISDC-I2C] RPi I2C1 detected AHT20 on %s@0x38\n", path.c_str());
                std::fflush(stdout);
                return true;
            }
        }
        ::close(fd);
    }
    return false;
}

std::optional<I2cAtmoSample> RpiI2cBmeFallback::poll(double now_s) {
    if (!addr.has_value()) {
        if ((now_s - last_probe_at_) < 5.0) return std::nullopt;
        last_probe_at_ = now_s;
        if (!probe()) return std::nullopt;
    }
    if ((now_s - last_read_at) < 0.48) return std::nullopt;
    last_read_at = now_s;

    std::string path = "/dev/i2c-" + std::to_string(bus);
    int fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0 || ::ioctl(fd, I2C_SLAVE, *addr) != 0) {
        if (fd >= 0) ::close(fd);
        addr.reset();
        chip_id = 0;
        announced = false;
        return std::nullopt;
    }

    if (chip_id == 0x38) {
        uint8_t trig[3] = {0xAC, 0x33, 0x00};
        if (::write(fd, trig, 3) != 3) { ::close(fd); addr.reset(); chip_id = 0; return std::nullopt; }
        ::usleep(80000);
        uint8_t raw[7]{};
        ssize_t n = ::read(fd, raw, 7);
        ::close(fd);
        if (n < 6 || (raw[0] & 0x80)) return std::nullopt;
        uint32_t raw_h = (static_cast<uint32_t>(raw[1]) << 12) | (static_cast<uint32_t>(raw[2]) << 4) | (raw[3] >> 4);
        uint32_t raw_t = ((static_cast<uint32_t>(raw[3]) & 0x0F) << 16) | (static_cast<uint32_t>(raw[4]) << 8) | raw[5];
        I2cAtmoSample s;
        s.chip_id = 0x38;
        s.hum_pct = std::max(0.0, std::min(99.9, (raw_h / 1048576.0) * 100.0));
        s.temp_c = (raw_t / 1048576.0) * 200.0 - 50.0;
        latest = s;
        return s;
    }

    uint8_t reg = 0xF7;
    uint8_t raw[8]{};
    size_t want = (chip_id == 0x60) ? 8 : 6;
    bool ok = (::write(fd, &reg, 1) == 1) && (::read(fd, raw, want) == static_cast<ssize_t>(want));
    ::close(fd);
    if (!ok) {
        addr.reset();
        chip_id = 0;
        announced = false;
        return std::nullopt;
    }

    int32_t adc_p = (static_cast<int32_t>(raw[0]) << 12) | (static_cast<int32_t>(raw[1]) << 4) | (raw[2] >> 4);
    int32_t adc_t = (static_cast<int32_t>(raw[3]) << 12) | (static_cast<int32_t>(raw[4]) << 4) | (raw[5] >> 4);
    double v1 = (adc_t / 16384.0 - cal_.T1 / 1024.0) * cal_.T2;
    double dt = adc_t / 131072.0 - cal_.T1 / 8192.0;
    double t_fine = v1 + (dt * dt) * cal_.T3;
    double temp_c = t_fine / 5120.0;
    double pv1 = (t_fine / 2.0) - 64000.0;
    double pv2 = pv1 * pv1 * cal_.P6 / 32768.0 + pv1 * cal_.P5 * 2.0;
    pv2 = (pv2 / 4.0) + (cal_.P4 * 65536.0);
    pv1 = (1.0 + (cal_.P3 * pv1 * pv1 / 524288.0 + cal_.P2 * pv1) / 524288.0 / 32768.0) * cal_.P1;
    std::optional<double> press_hpa;
    if (pv1 != 0.0) {
        double p = ((1048576.0 - adc_p) - (pv2 / 4096.0)) * 6250.0 / pv1;
        p = p + (cal_.P9 * (p / 32768.0) * (p / 65536.0) + p * cal_.P8 / 32768.0 + cal_.P7) / 16.0;
        press_hpa = p / 100.0;
    }
    std::optional<double> hum_pct;
    if (chip_id == 0x60) {
        int32_t adc_h = (static_cast<int32_t>(raw[6]) << 8) | raw[7];
        double h = t_fine - 76800.0;
        h = (adc_h - (cal_.H4 * 64.0 + cal_.H5 / 16384.0 * h)) *
            (cal_.H2 / 65536.0 * (1.0 + cal_.H6 / 67108864.0 * h * (1.0 + cal_.H3 / 67108864.0 * h)));
        hum_pct = std::max(0.0, std::min(99.9, h * (1.0 - cal_.H1 * h / 524288.0)));
    }
    I2cAtmoSample s{chip_id, temp_c, press_hpa, hum_pct};
    latest = s;
    return s;
}

RpiKillMonitor::RpiKillMonitor(const std::string& exclude_uart_port,
                               const std::string& evidence_dir,
                               int rc_log_channel,
                               std::shared_ptr<RpiActivityLogger> act_logger)
    : activity_logger(act_logger ? std::move(act_logger) : std::make_shared<RpiActivityLogger>(evidence_dir)),
      fc_uart(exclude_uart_port),
      usb_rx([this]() -> std::vector<std::string> { return {fc_uart.port_label}; }),
      bme_logger(evidence_dir, rc_log_channel, 2.0),
      t0_(monotonic_sec()) {
    auto env_map = load_companion_env();
    std::string dis = trim_copy(get_env_setting(env_map, "LORA_DISABLE_SPI"));
    for (char& c : dis) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    spi_disabled_ = (dis == "1" || dis == "true" || dis == "yes");

    if (!spi_disabled_) radio = probe_rpi5_lora();
    last_radio_probe_at_ = monotonic_sec();
    last_radio_check_at_ = last_radio_probe_at_;
    fc_uart.activity_logger = activity_logger.get();

    udp_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (udp_fd >= 0) {
        int yes = 1;
        ::setsockopt(udp_fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(14555);
        addr.sin_addr.s_addr = INADDR_ANY;
        if (::bind(udp_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            // Best-effort bind; tests may bind an ephemeral port explicitly
        }
    }

    if (radio) {
        freq_mhz = radio->freq_mhz();
        activity_logger->set_feature_connected("lora_spi0", true, radio->name());
        LogOptions opt;
        opt.lora_rf_chip = radio->name();
        opt.lora_freq_mhz = radio->freq_mhz();
        opt.details_json = "{\"radio_name\":\"" + json_escape(radio->name()) + "\",\"freq_mhz\":" + std::to_string(radio->freq_mhz()) + "}";
        activity_logger->log("LORA", "INTERNAL", "LORA_SPI0", "LORA_SPI_LOCKED",
                             "SPI0 LoRa initialized: " + radio->name(), opt);
    }
    if (gpio_kill.has_in_pin() || gpio_kill.has_out_pin()) {
        activity_logger->set_feature_connected("gpio_kill", true,
            "in=" + std::to_string(gpio_kill.in_pin()) + ",out=" + std::to_string(gpio_kill.out_pin()));
    }
}

RpiKillMonitor::~RpiKillMonitor() { stop(); }

void RpiKillMonitor::set_radio_for_test(std::unique_ptr<IRadioDriver> r) {
    std::lock_guard<std::mutex> lk(mtx_);
    radio = std::move(r);
    if (radio) {
        freq_mhz = radio->freq_mhz();
        activity_logger->set_feature_connected("lora_spi0", true, radio->name());
        LogOptions opt;
        opt.lora_rf_chip = radio->name();
        opt.lora_freq_mhz = radio->freq_mhz();
        activity_logger->log("LORA", "INTERNAL", "LORA_SPI0", "LORA_SPI_LOCKED",
                             "SPI0 LoRa initialized: " + radio->name(), opt);
    }
}

void RpiKillMonitor::set_usb_poll_hook_for_test(std::function<std::vector<UsbRxMessage>(double)> hook) {
    std::lock_guard<std::mutex> lk(mtx_);
    usb_poll_hook_ = std::move(hook);
}

bool RpiKillMonitor::bind_udp_for_test(uint16_t port, uint16_t& bound_port) {
    if (udp_fd >= 0) ::close(udp_fd);
    udp_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (udp_fd < 0) return false;
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(udp_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) return false;
    socklen_t slen = sizeof(addr);
    if (::getsockname(udp_fd, reinterpret_cast<sockaddr*>(&addr), &slen) != 0) return false;
    bound_port = ntohs(addr.sin_port);
    return true;
}

void RpiKillMonitor::broadcast_mav(uint32_t msg_id, const uint8_t* payload, size_t plen,
                                   int gcs_sock_fd, const std::vector<std::string>& gcs_targets, int mav_port) {
    uint8_t sid = fc_uart.fc_sys_id ? fc_uart.fc_sys_id : 1;
    auto pkt = pack_mav2(msg_id, payload, plen, mav_seq_, sid, 191);
    mav_seq_ = static_cast<uint8_t>((mav_seq_ + 1) & 0xFF);
    fc_uart.write_bytes(pkt);
    if (gcs_sock_fd >= 0) {
        for (const auto& host : gcs_targets) {
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_port = htons(static_cast<uint16_t>(mav_port));
            if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) == 1) {
                ::sendto(gcs_sock_fd, pkt.data(), pkt.size(), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
            }
        }
    }
}

void RpiKillMonitor::emit_statustext(uint8_t severity, const std::string& text,
                                     int gcs_sock_fd, const std::vector<std::string>& gcs_targets, int mav_port) {
    uint8_t pay[51]{};
    pay[0] = severity;
    std::memcpy(pay + 1, text.data(), std::min<size_t>(50, text.size()));
    broadcast_mav(253, pay, sizeof(pay), gcs_sock_fd, gcs_targets, mav_port);
    if (activity_logger) {
        LogOptions opt;
        opt.kill_state = spotter_display_state(state);
        opt.kill_stage = fc_uart.kill_stage;
        opt.command = "STATUSTEXT:" + text;
        opt.details_json = "{\"severity\":" + std::to_string(severity) + ",\"text\":\"" + json_escape(text) +
                           "\",\"uart_connected\":" + ((fc_uart.fd >= 0) ? "true" : "false") + "}";
        activity_logger->log("COMMAND", "TX", "MAV_STATUSTEXT", "MAV_STATUSTEXT_TX",
                             "STATUSTEXT(sev=" + std::to_string(severity) + "): " + text, opt);
    }
}

void RpiKillMonitor::push_kill_telemetry(double now_s, int gcs_sock_fd,
                                         const std::vector<std::string>& gcs_targets, int mav_port) {
    if ((now_s - last_comp_hb_at_) >= 1.0) {
        last_comp_hb_at_ = now_s;
        uint8_t hb[9] = {0, 0, 0, 0, 18, 8, 0, 4, 3};
        broadcast_mav(0, hb, sizeof(hb), gcs_sock_fd, gcs_targets, mav_port);
    }
    bool link_active = (radio != nullptr) || !usb_rx.claimed_port.empty() || last_rx_at > 0.0;
    if (!link_active) return;

    bool state_changed = (state != last_pushed_state_);
    if (!state_changed && (now_s - last_telem_push_at_) < 0.5) return;
    last_telem_push_at_ = now_s;
    last_pushed_state_ = state;

    uint32_t t_ms = static_cast<uint32_t>((now_s - t0_) * 1000.0);
    float k_val = (state == "TRIGGERED") ? 1.0f : ((state == "ARMED_OK") ? 0.5f : 0.0f);
    const std::pair<const char*, float> items[4] = {
        {"lora_rssi", static_cast<float>(rssi_dbm)},
        {"lora_snr", static_cast<float>(snr_db)},
        {"lora_freq", static_cast<float>(freq_mhz)},
        {"lora_kill", k_val},
    };
    for (const auto& it : items) {
        uint8_t pay[18]{};
        std::memcpy(pay, &t_ms, 4);
        std::memcpy(pay + 4, &it.second, 4);
        std::memcpy(pay + 8, it.first, std::min<size_t>(10, std::strlen(it.first)));
        broadcast_mav(251, pay, sizeof(pay), gcs_sock_fd, gcs_targets, mav_port);
    }
    if (state_changed) {
        if (state == "TRIGGERED") {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "ISDC KILL SWITCH KILLING_INITIATED (%.1fMHz)", freq_mhz);
            emit_statustext(1, buf, gcs_sock_fd, gcs_targets, mav_port);
        } else if (state == "ARMED_OK") {
            emit_statustext(6, "ISDC KILL SWITCH NORMAL (toggle OFF)", gcs_sock_fd, gcs_targets, mav_port);
        } else {
            emit_statustext(4, "ISDC KILL SWITCH UNKNOWN (link lost)", gcs_sock_fd, gcs_targets, mav_port);
        }
    }
}

void RpiKillMonitor::start_background_loop(int gcs_sock_fd,
                                           std::function<std::vector<std::string>()> get_targets_fn,
                                           int mav_port, double hz) {
    if (bg_thread_.joinable()) return;
    auto period = std::chrono::duration<double>(1.0 / std::max(10.0, hz));
    bg_stop_.store(false);
    bg_thread_ = std::thread([this, gcs_sock_fd, get_targets_fn = std::move(get_targets_fn), mav_port, period]() {
        while (!bg_stop_.load()) {
            try {
                auto targets = get_targets_fn ? get_targets_fn() : std::vector<std::string>{};
                poll(gcs_sock_fd, targets, mav_port);
            } catch (...) {}
            std::this_thread::sleep_for(period);
        }
    });
}

void RpiKillMonitor::stop() {
    bg_stop_.store(true);
    if (bg_thread_.joinable()) bg_thread_.join();
    if (probe_thread_.joinable()) probe_thread_.join();
    gpio_kill.close();
    usb_rx.close();
    bme_logger.close();
    fc_uart.close();
    if (radio) { radio->close(); radio.reset(); }
    if (udp_fd >= 0) { ::close(udp_fd); udp_fd = -1; }
    if (activity_logger) activity_logger->close();
}

bool RpiKillMonitor::is_fresh(uint32_t epoch, uint32_t nonce, std::optional<double> now_s) {
    if (epoch > last_epoch) { resync_candidate_.reset(); return true; }
    if (epoch == last_epoch && nonce > last_nonce) { resync_candidate_.reset(); return true; }
    double ts = now_s.value_or(monotonic_sec());
    bool link_lost = (last_rx_at <= 0.0) || ((ts - last_rx_at) > 2.5) || (state == "UNKNOWN");
    if (link_lost && epoch > 0) {
        if (resync_candidate_.has_value() && resync_candidate_->first == epoch && nonce > resync_candidate_->second) {
            resync_candidate_.reset();
            return true;
        }
        resync_candidate_ = std::make_pair(epoch, nonce);
    }
    return false;
}

std::pair<bool, std::string> RpiKillMonitor::poll(int gcs_sock_fd,
                                                  const std::vector<std::string>& gcs_targets,
                                                  int mav_port,
                                                  const std::optional<AtmoReading>& extra_atmo_in) {
    std::lock_guard<std::mutex> lk(mtx_);
    double now = monotonic_sec();
    bool killed_edge = false;
    std::string alert;
    auto extra_atmo = extra_atmo_in;

    bool usb_active = !usb_rx.claimed_port.empty();
    if (!spi_disabled_ && !usb_active && !radio && !radio_probing_.load() && (now - last_radio_probe_at_) >= 4.0) {
        last_radio_probe_at_ = now;
        radio_probing_.store(true);
        if (probe_thread_.joinable()) probe_thread_.join();
        probe_thread_ = std::thread([this]() {
            try {
                auto r = probe_rpi5_lora();
                if (r) {
                    std::lock_guard<std::mutex> lk2(mtx_);
                    if (!radio && usb_rx.claimed_port.empty()) {
                        freq_mhz = r->freq_mhz();
                        last_radio_check_at_ = monotonic_sec();
                        std::printf("[ISDC-CAM] LoRa RF locked live: %s\n", r->name().c_str());
                        std::fflush(stdout);
                        if (activity_logger) {
                            activity_logger->set_feature_connected("lora_spi0", true, r->name());
                            LogOptions opt;
                            opt.lora_rf_chip = r->name();
                            opt.lora_freq_mhz = r->freq_mhz();
                            activity_logger->log("LORA", "INTERNAL", "LORA_SPI0", "LORA_SPI_LOCKED",
                                                 "SPI0 LoRa locked live: " + r->name(), opt);
                        }
                        radio = std::move(r);
                    }
                }
            } catch (...) {}
            radio_probing_.store(false);
        });
    } else if (radio && (now - last_radio_check_at_) >= 3.0 && (last_rx_at <= 0.0 || (now - last_rx_at) > 2.5)) {
        last_radio_check_at_ = now;
        if (!radio->ensure_rx_healthy()) {
            std::string lost_name = radio->name();
            std::puts("[ISDC-CAM] LoRa SPI watchdog lost chip; scheduling re-probe");
            std::fflush(stdout);
            radio->close();
            radio.reset();
            if (activity_logger) {
                activity_logger->set_feature_connected("lora_spi0", false);
                LogOptions opt;
                opt.lora_rf_chip = lost_name;
                activity_logger->log("LORA", "INTERNAL", "LORA_SPI0", "LORA_SPI_LOST",
                                     "SPI0 LoRa watchdog lost " + lost_name, opt);
            }
        }
    }

    // 0. Optional direct physical GPIO kill switch
    bool direct_gpio_killed = gpio_kill.poll_triggered();
    if (direct_gpio_killed) {
        std::string prev = state;
        state = "TRIGGERED";
        last_rx_at = now;
        if (prev != "TRIGGERED") {
            killed_edge = true;
            alert = "RPi5 GPIO" + std::to_string(gpio_kill.in_pin()) + " KILL -> 2s HOVER+LAND+DISARM";
            if (activity_logger && activity_logger->is_feature_connected("gpio_kill")) {
                LogOptions opt;
                opt.kill_state = spotter_display_state(state);
                opt.kill_stage = fc_uart.kill_stage;
                opt.details_json = "{\"spotter_kill_opted\":true,\"in_pin\":" + std::to_string(gpio_kill.in_pin()) + "}";
                activity_logger->log("GPIO", "RX", "GPIO_KILL", "GPIO_KILL_TRIGGERED",
                                     "Physical GPIO" + std::to_string(gpio_kill.in_pin()) + " kill triggered", opt);
            }
        }
    }

    // 1. SPI0 LoRa RX
    if (radio) {
        auto pkt = radio->poll_rx();
        if (pkt.has_value()) {
            rssi_dbm = pkt->rssi_dbm;
            snr_db = pkt->snr_db;
            auto decoded = decode_kill_frame(pkt->raw.data(), pkt->raw.size());
            bool fresh = decoded.has_value() && is_fresh(decoded->epoch, decoded->nonce, now);
            std::string raw_hex = bytes_to_hex(pkt->raw.data(), pkt->raw.size());

            const bool should_log_spi = [&]() {
                if (!activity_logger) return false;
                if (last_logged_spi_at_ <= 0.0) return true;
                if (!decoded.has_value() || !fresh) return true;
                std::string cname = kill_cmd_name(decoded->cmd);
                if (cname != last_logged_spi_cmd_ || state != last_logged_spi_state_) return true;
                if (std::abs(pkt->rssi_dbm - last_logged_spi_rssi_) >= 15) return true;
                return (now - last_logged_spi_at_) >= 1.0;
            }();

            if (should_log_spi) {
                std::string exp_wire = state;
                if (decoded.has_value() && fresh) {
                    if (decoded->cmd == 0x02) exp_wire = "TRIGGERED";
                    else if (decoded->cmd == 0x03 || exp_wire != "TRIGGERED") exp_wire = "ARMED_OK";
                }
                const std::string disp = spotter_display_state(exp_wire);
                LogOptions opt;
                opt.lora_rf_chip = radio->name();
                opt.lora_freq_mhz = radio->freq_mhz();
                opt.lora_rssi_dbm = pkt->rssi_dbm;
                opt.lora_snr_db = pkt->snr_db;
                opt.kill_state = disp;
                opt.now_s = now;
                if (decoded.has_value()) {
                    std::string cname = kill_cmd_name(decoded->cmd);
                    opt.command = cname;
                    char det[512];
                    std::snprintf(det, sizeof(det),
                                  "{\"valid\":true,\"fresh\":%s,\"spotter_kill_opted\":%s,\"spotter_toggle_state\":\"%s\",\"epoch\":%u,\"nonce\":%u,\"cmd\":%u,\"cmd_name\":\"%s\",\"raw_hex\":\"%s\",\"len\":%zu,\"suppressed_repeats\":%d}",
                                  fresh ? "true" : "false", spotter_kill_opted_json(disp), disp.c_str(), decoded->epoch, decoded->nonce,
                                  decoded->cmd, cname.c_str(), raw_hex.c_str(), pkt->raw.size(), suppressed_spi_same_);
                    opt.details_json = det;
                    activity_logger->log("LORA", "RX", "LORA_SPI0", "LORA_RX_FRAME",
                                         "SPI0 LoRa RX " + spotter_toggle_phrase(disp) + " (cmd=" + cname +
                                         " RSSI=" + std::to_string(pkt->rssi_dbm) + "dBm)", opt);
                    last_logged_spi_cmd_ = cname;
                } else {
                    opt.details_json = "{\"valid\":false,\"raw_hex\":\"" + raw_hex + "\",\"len\":" + std::to_string(pkt->raw.size()) + "}";
                    activity_logger->log("LORA", "RX", "LORA_SPI0", "LORA_RX_RAW",
                                         "SPI0 LoRa RX non-KillFrame packet (" + std::to_string(pkt->raw.size()) + "B)", opt);
                    last_logged_spi_cmd_ = "RAW";
                }
                last_logged_spi_state_ = state;
                last_logged_spi_rssi_ = pkt->rssi_dbm;
                last_logged_spi_at_ = now;
                suppressed_spi_same_ = 0;
            } else if (activity_logger) {
                ++suppressed_spi_same_;
            }

            if (decoded.has_value() && fresh) {
                last_epoch = decoded->epoch;
                last_nonce = decoded->nonce;
                last_rx_at = now;
                std::string prev = state;
                if (decoded->cmd == 0x02) state = "TRIGGERED";
                else if (decoded->cmd == 0x03) { state = "ARMED_OK"; fc_uart.reset_kill_fsm(); }
                else if (prev != "TRIGGERED") state = "ARMED_OK";

                int relay_on = (state == "TRIGGERED") ? 0 : 1;
                auto ack = encode_kill_ack(decoded->epoch, decoded->nonce, decoded->cmd, pkt->rssi_dbm, pkt->snr_db, relay_on);
                radio->send_tx(ack.data(), ack.size());

                if (activity_logger && should_log_spi) {
                    const std::string disp = spotter_display_state(state);
                    std::string cname = kill_cmd_name(decoded->cmd);
                    LogOptions opt;
                    opt.lora_rf_chip = radio->name();
                    opt.lora_freq_mhz = radio->freq_mhz();
                    opt.lora_rssi_dbm = pkt->rssi_dbm;
                    opt.lora_snr_db = pkt->snr_db;
                    opt.kill_state = disp;
                    opt.kill_stage = fc_uart.kill_stage;
                    opt.command = "ACK_" + cname;
                    opt.now_s = now;
                    char det[512];
                    std::snprintf(det, sizeof(det),
                                  "{\"epoch\":%u,\"nonce\":%u,\"cmd\":%u,\"cmd_name\":\"%s\",\"ack_flag\":170,\"relay_on\":%d,\"raw_hex\":\"%s\"}",
                                  decoded->epoch, decoded->nonce, decoded->cmd, cname.c_str(), relay_on,
                                  bytes_to_hex(ack.data(), ack.size()).c_str());
                    opt.details_json = det;
                    activity_logger->log("LORA", "TX", "LORA_SPI0", "LORA_TX_ACK",
                                         "SPI0 LoRa TX ACK for " + cname + " (relay_on=" + std::to_string(relay_on) + ")", opt);
                }

                if (state == "TRIGGERED" && prev != "TRIGGERED") {
                    killed_edge = true;
                    alert = "RPi5 LoRa KILL -> 2s HOVER+LAND+DISARM (RSSI " + std::to_string(pkt->rssi_dbm) + "dBm)";
                }
            }
        }
    }

    // 1b. Drone ESP32 LoRa RX via USB serial
    std::string prev_claimed = usb_rx.claimed_port;
    auto usb_msgs = usb_poll_hook_ ? usb_poll_hook_(now) : usb_rx.poll_updates(now);
    std::string now_claimed = usb_rx.claimed_port;
    if (activity_logger) {
        if (prev_claimed.empty() && !now_claimed.empty()) {
            activity_logger->set_feature_connected("lora_usb", true, usb_rx.rf_label);
            LogOptions opt;
            opt.lora_rf_chip = usb_rx.rf_label;
            opt.lora_freq_mhz = usb_rx.freq_mhz;
            opt.now_s = now;
            opt.details_json = "{\"port\":\"" + json_escape(now_claimed) + "\",\"rf_label\":\"" + json_escape(usb_rx.rf_label) + "\"}";
            activity_logger->log("LORA", "INTERNAL", "LORA_USB_ESP32", "LORA_USB_LOCKED",
                                 "USB ESP32 LoRa RX locked on " + now_claimed, opt);
        } else if (!prev_claimed.empty() && now_claimed.empty()) {
            activity_logger->set_feature_connected("lora_usb", false);
            LogOptions opt;
            opt.now_s = now;
            opt.details_json = "{\"port\":\"" + json_escape(prev_claimed) + "\"}";
            activity_logger->log("LORA", "INTERNAL", "LORA_USB_ESP32", "LORA_USB_LOST",
                                 "USB ESP32 LoRa RX disconnected (" + prev_claimed + ")", opt);
        }
    }

    for (const auto& umsg : usb_msgs) {
        if (!usb_rx.claimed_port.empty()) fc_uart.exclude_port = usb_rx.claimed_port;
        freq_mhz = umsg.freq_mhz;
        rssi_dbm = umsg.rssi;
        snr_db = umsg.snr;
        std::string prev = state;
        if (umsg.state == "TRIGGERED") {
            last_rx_at = now;
            state = "TRIGGERED";
            if (prev != "TRIGGERED") {
                killed_edge = true;
                alert = "Drone ESP32 LoRa KILL -> 2s HOVER+LAND+DISARM (RSSI " + std::to_string(rssi_dbm) + "dBm)";
            }
        } else if (umsg.state == "ARMED_OK") {
            last_rx_at = now;
            if (prev == "TRIGGERED") fc_uart.reset_kill_fsm();
            state = "ARMED_OK";
        } else {
            if (prev != "UNKNOWN") {
                state = "UNKNOWN";
                resync_candidate_.reset();
                fc_uart.reset_kill_fsm();
                if (activity_logger) {
                    const std::string disp_prev = spotter_display_state(prev);
                    LogOptions lopt;
                    lopt.lora_rf_chip = umsg.rf_chip;
                    lopt.lora_freq_mhz = freq_mhz;
                    lopt.kill_state = "UNKNOWN";
                    lopt.kill_stage = fc_uart.kill_stage;
                    lopt.now_s = now;
                    lopt.details_json = "{\"spotter_kill_opted\":null,\"previous_state\":\"" + json_escape(disp_prev) + "\",\"via\":\"LORA_USB_ESP32\"}";
                    activity_logger->log("LORA", "INTERNAL", "LORA_LINK", "LORA_LINK_LOST",
                                         "Spotter link lost (ESP32 timeout); cleared " + disp_prev + " -> UNKNOWN", lopt);
                }
            }
        }
        if (activity_logger) {
            const std::string disp = spotter_display_state(umsg.state);
            const bool is_idle_unknown = (umsg.state != "TRIGGERED" && umsg.state != "ARMED_OK");
            const double min_period = is_idle_unknown ? 15.0 : 1.0;
            const bool state_changed = (last_logged_usb_at_ <= 0.0) ||
                                       (disp != last_logged_usb_state_) ||
                                       (umsg.rf_chip != last_logged_usb_chip_) ||
                                       (std::abs(freq_mhz - last_logged_usb_freq_) > 0.05) ||
                                       (!is_idle_unknown && std::abs(rssi_dbm - last_logged_usb_rssi_) >= 15);
            if (state_changed || (now - last_logged_usb_at_) >= min_period) {
                LogOptions opt;
                opt.lora_rf_chip = umsg.rf_chip;
                opt.lora_freq_mhz = freq_mhz;
                opt.lora_rssi_dbm = rssi_dbm;
                opt.lora_snr_db = snr_db;
                opt.kill_state = disp;
                opt.kill_stage = fc_uart.kill_stage;
                opt.command = disp;
                opt.now_s = now;
                opt.details_json = "{\"spotter_toggle_state\":\"" + json_escape(disp) +
                                   "\",\"spotter_kill_opted\":" + spotter_kill_opted_json(disp) +
                                   ",\"port\":\"" + json_escape(umsg.port.empty() ? usb_rx.claimed_port : umsg.port) +
                                   "\",\"reg42\":\"" + json_escape(umsg.reg42) +
                                   "\",\"suppressed_repeats\":" + std::to_string(suppressed_usb_same_) +
                                   ",\"raw_line\":\"" + json_escape(umsg.raw_line) + "\"}";
                activity_logger->log("LORA", "RX", "LORA_USB_ESP32", "LORA_USB_RX",
                                     "USB LoRa RX " + umsg.rf_chip + " " + spotter_toggle_phrase(disp) + " RSSI=" + std::to_string(rssi_dbm) + "dBm", opt);
                last_logged_usb_state_ = disp;
                last_logged_usb_chip_ = umsg.rf_chip;
                last_logged_usb_freq_ = freq_mhz;
                last_logged_usb_rssi_ = rssi_dbm;
                last_logged_usb_at_ = now;
                suppressed_usb_same_ = 0;
            } else {
                ++suppressed_usb_same_;
            }
        }
    }

    // 2. Hotspot UDP :14555 read-only status & diagnostic queries
    if (udp_fd >= 0) {
        while (true) {
            char buf[1024];
            sockaddr_in peer{};
            socklen_t plen = sizeof(peer);
            ssize_t n = ::recvfrom(udp_fd, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&peer), &plen);
            if (n <= 0) break;
            if (buf[0] == '{') {
                std::string rf_lbl = radio ? radio->name() : (!usb_rx.claimed_port.empty() ? usb_rx.rf_label : "NO_LORA_SPI");
                const std::string disp = spotter_display_state(state);
                std::ostringstream ack;
                ack << "{\"ack\":true,\"transport\":\"LORA_RF_ONLY\",\"rf_chip\":\"" << json_escape(rf_lbl)
                    << "\",\"kill_switch_state\":\"" << json_escape(state)
                    << "\",\"spotter_toggle_state\":\"" << json_escape(disp)
                    << "\",\"spotter_kill_opted\":" << spotter_kill_opted_json(disp)
                    << ",\"fc_uart\":\"" << json_escape(fc_uart.port_label.empty() ? "none" : fc_uart.port_label)
                    << "\",\"kill_stage\":\"" << json_escape(fc_uart.kill_stage) << "\"}";
                std::string ack_s = ack.str();
                ::sendto(udp_fd, ack_s.data(), ack_s.size(), 0, reinterpret_cast<sockaddr*>(&peer), plen);
                if (activity_logger) {
                    char ipbuf[INET_ADDRSTRLEN]{};
                    inet_ntop(AF_INET, &peer.sin_addr, ipbuf, sizeof(ipbuf));
                    std::string peer_str = std::string(ipbuf) + ":" + std::to_string(ntohs(peer.sin_port));
                    std::string req_txt = trim_copy(std::string(buf, static_cast<size_t>(n)));

                    LogOptions rx_opt;
                    rx_opt.lora_rf_chip = rf_lbl;
                    rx_opt.kill_state = disp;
                    rx_opt.kill_stage = fc_uart.kill_stage;
                    rx_opt.now_s = now;
                    rx_opt.details_json = "{\"peer\":\"" + json_escape(peer_str) + "\",\"request\":\"" + json_escape(req_txt) + "\"}";
                    activity_logger->log("LORA", "RX", "UDP_14555", "UDP_14555_QUERY_RX",
                                         "UDP :14555 query from " + peer_str, rx_opt);

                    LogOptions tx_opt;
                    tx_opt.lora_rf_chip = rf_lbl;
                    tx_opt.kill_state = disp;
                    tx_opt.kill_stage = fc_uart.kill_stage;
                    tx_opt.command = "UDP_STATUS_ACK";
                    tx_opt.now_s = now;
                    tx_opt.details_json = "{\"peer\":\"" + json_escape(peer_str) + "\",\"response\":" + ack_s + "}";
                    activity_logger->log("LORA", "TX", "UDP_14555", "UDP_14555_ACK_TX",
                                         "UDP :14555 ACK sent to " + peer_str + " (" + disp + ")", tx_opt);
                }
            }
        }
    }

    // Link-loss reset (>2.5s silence)
    if (!direct_gpio_killed && last_rx_at > 0.0 && (now - last_rx_at) > 2.5) {
        if (state != "UNKNOWN") {
            std::string prev_st = state;
            std::string disp_prev = spotter_display_state(prev_st);
            std::printf("[ISDC-KILL-FSM] Spotter link lost (>2.5s) -> clearing %s to UNKNOWN\n", disp_prev.c_str());
            std::fflush(stdout);
            state = "UNKNOWN";
            resync_candidate_.reset();
            fc_uart.reset_kill_fsm();
            if (activity_logger) {
                LogOptions opt;
                opt.kill_state = "UNKNOWN";
                opt.kill_stage = fc_uart.kill_stage;
                opt.now_s = now;
                opt.details_json = "{\"spotter_kill_opted\":null,\"previous_state\":\"" + json_escape(disp_prev) + "\"}";
                activity_logger->log("LORA", "INTERNAL", "LORA_LINK", "LORA_LINK_LOST",
                                     "Spotter link lost (>2.5s); cleared " + disp_prev + " -> UNKNOWN", opt);
            }
        }
    }

    bool relay_killed = (state == "TRIGGERED");
    gpio_kill.set_relay_killed(relay_killed);
    if (activity_logger && gpio_kill.has_out_pin() &&
        (!last_relay_logged_.has_value() || *last_relay_logged_ != relay_killed)) {
        last_relay_logged_ = relay_killed;
        LogOptions opt;
        opt.kill_state = spotter_display_state(state);
        opt.command = relay_killed ? "RELAY_CUT" : "RELAY_ARM";
        opt.now_s = now;
        opt.details_json = "{\"out_pin\":" + std::to_string(gpio_kill.out_pin()) + ",\"killed\":" + (relay_killed ? "true" : "false") + "}";
        activity_logger->log("GPIO", "TX", "GPIO_KILL", "GPIO_RELAY_SET",
                             "GPIO" + std::to_string(gpio_kill.out_pin()) + " relay set killed=" + (relay_killed ? "true" : "false"), opt);
    }

    if (killed_edge || state == "TRIGGERED") fc_uart.trigger_safe_land_kill();

    fc_uart.poll_forward_to_gcs(gcs_sock_fd, gcs_targets, mav_port);
    push_kill_telemetry(now, gcs_sock_fd, gcs_targets, mav_port);

    auto prev_i2c_addr = i2c_bme.addr;
    auto i2c_sample = i2c_bme.poll(now);
    std::optional<int> i2c_chip_ovr;
    if (activity_logger && prev_i2c_addr.has_value() && !i2c_bme.addr.has_value()) {
        activity_logger->set_feature_connected("i2c_atmo", false);
        char msg[128];
        std::snprintf(msg, sizeof(msg), "I2C atmospheric sensor disconnected (0x%02X)", *prev_i2c_addr);
        LogOptions opt;
        opt.now_s = now;
        activity_logger->log("SENSOR", "INTERNAL", "I2C_ATMO", "I2C_SENSOR_LOST", msg, opt);
    }
    if (i2c_sample.has_value()) {
        i2c_chip_ovr = i2c_sample->chip_id;
        fc_uart.bme_chip_id = i2c_sample->chip_id;
        fc_uart.bme_temp_c = i2c_sample->temp_c;
        if (i2c_sample->press_hpa.has_value() && *i2c_sample->press_hpa >= 200.0 && *i2c_sample->press_hpa <= 1200.0) {
            fc_uart.bme_press_hpa = i2c_sample->press_hpa;
            fc_uart.baro2_press_temp = std::make_pair(*i2c_sample->press_hpa, i2c_sample->temp_c);
        }
        if (i2c_sample->hum_pct.has_value()) fc_uart.bme_hum_pct = i2c_sample->hum_pct;
        if (!i2c_bme.announced) {
            i2c_bme.announced = true;
            if (activity_logger) {
                const char* cname = (i2c_sample->chip_id == 0x60) ? "BME280"
                                  : ((i2c_sample->chip_id == 0x58) ? "BMP280" : "AHT20");
                char detail[64], msg[128], det[128];
                std::snprintf(detail, sizeof(detail), "%s@0x%02X", cname, i2c_bme.addr.value_or(0));
                std::snprintf(msg, sizeof(msg), "Detected %s (0x%02X) on I2C bus %d@0x%02X",
                              cname, i2c_sample->chip_id, i2c_bme.bus, i2c_bme.addr.value_or(0));
                std::snprintf(det, sizeof(det), "{\"chip_id\":\"0x%02X\",\"addr\":\"0x%02X\",\"bus\":%d}",
                              i2c_sample->chip_id, i2c_bme.addr.value_or(0), i2c_bme.bus);
                activity_logger->set_feature_connected("i2c_atmo", true, detail);
                LogOptions opt;
                opt.now_s = now;
                opt.details_json = det;
                activity_logger->log("SENSOR", "INTERNAL", "I2C_ATMO", "I2C_SENSOR_DETECTED", msg, opt);
            }
            if (i2c_sample->chip_id == 0x60) {
                char msg[64];
                std::snprintf(msg, sizeof(msg), "RPi I2C: BME280 (0x60) P+T+RH @0x%02X", i2c_bme.addr.value_or(0));
                emit_statustext(6, msg, gcs_sock_fd, gcs_targets, mav_port);
            } else if (i2c_sample->chip_id == 0x58) {
                emit_statustext(4, "RPi I2C: BMP280 (0x58) P+T only - NO RH hardware", gcs_sock_fd, gcs_targets, mav_port);
            } else if (i2c_sample->chip_id == 0x38) {
                emit_statustext(6, "RPi I2C: AHT20 (0x38) T+RH active", gcs_sock_fd, gcs_targets, mav_port);
            }
        }
        if (activity_logger) {
            char det[192], sum[128];
            std::snprintf(det, sizeof(det), "{\"chip_id\":\"0x%02X\",\"temp_c\":%.2f}", i2c_sample->chip_id, i2c_sample->temp_c);
            std::snprintf(sum, sizeof(sum), "I2C sample T=%.2fC", i2c_sample->temp_c);
            LogOptions opt;
            opt.now_s = now;
            opt.details_json = det;
            activity_logger->log_throttled("i2c_sample", 5.0, "SENSOR", "RX", "I2C_ATMO", "I2C_SAMPLE", sum, "i2c_atmo", opt);
        }
        if (!extra_atmo.has_value()) {
            extra_atmo = AtmoReading{i2c_sample->temp_c, i2c_sample->press_hpa, i2c_sample->hum_pct};
        }
        uint32_t t_ms = static_cast<uint32_t>((now - t0_) * 1000.0);
        int16_t t_cdeg = static_cast<int16_t>(std::max(-32768LL, std::min(32767LL, std::llround(i2c_sample->temp_c * 100.0))));
        if (i2c_sample->press_hpa.has_value() && *i2c_sample->press_hpa >= 200.0 && *i2c_sample->press_hpa <= 1200.0) {
            float p_f = static_cast<float>(*i2c_sample->press_hpa);
            uint8_t sp2[14]{};
            std::memcpy(sp2, &t_ms, 4);
            std::memcpy(sp2 + 4, &p_f, 4);
            std::memcpy(sp2 + 12, &t_cdeg, 2);
            broadcast_mav(137, sp2, sizeof(sp2), gcs_sock_fd, gcs_targets, mav_port);
        }
        if (i2c_sample->hum_pct.has_value()) {
            uint16_t h_cper = static_cast<uint16_t>(std::max(0LL, std::min(10000LL, std::llround(*i2c_sample->hum_pct * 100.0))));
            uint8_t hyg[5]{};
            std::memcpy(hyg, &t_cdeg, 2);
            std::memcpy(hyg + 2, &h_cper, 2);
            broadcast_mav(12920, hyg, sizeof(hyg), gcs_sock_fd, gcs_targets, mav_port);
        }
    } else if (i2c_bme.latest.has_value() && (now - i2c_bme.last_read_at) < 5.0) {
        i2c_chip_ovr = i2c_bme.latest->chip_id;
        if (!extra_atmo.has_value()) {
            extra_atmo = AtmoReading{i2c_bme.latest->temp_c, i2c_bme.latest->press_hpa, i2c_bme.latest->hum_pct};
        }
    }

    std::string log_evt = bme_logger.update(
        fc_uart,
        extra_atmo,
        spotter_display_state(state),
        (last_rx_at > 0.0) ? std::optional<int>(rssi_dbm) : std::nullopt,
        now,
        i2c_chip_ovr);
    if (!log_evt.empty()) {
        if (activity_logger) {
            LogOptions opt;
            opt.now_s = now;
            opt.details_json = "{\"event\":\"" + json_escape(log_evt) + "\",\"csv_path\":\"" +
                               json_escape(bme_logger.csv_path) + "\",\"session_id\":" + std::to_string(bme_logger.session_id) + "}";
            activity_logger->log("SENSOR", "INTERNAL", "BME_CSV_LOGGER", "BME_CSV_SESSION",
                                 "Atmospheric CSV logger event: " + log_evt, opt);
        }
        if (alert.empty()) alert = log_evt;
    }

    return {state == "TRIGGERED", alert};
}

std::array<double, 4> RpiKillMonitor::status_floats() const {
    std::lock_guard<std::mutex> lk(mtx_);
    double k_val = (state == "TRIGGERED") ? 1.0 : ((state == "ARMED_OK") ? 0.5 : 0.0);
    return {static_cast<double>(rssi_dbm), snr_db, freq_mhz, k_val};
}

int diag_rpi5_lora_cli(bool wiring) {
    auto r = probe_rpi5_lora();
    if (r) {
        std::printf("[LORA-DIAG] PASS: locked %s (reg42=0x%02x, op01=0x%02x)\n",
                    r->name().c_str(), r->read_reg(0x42), r->read_reg(0x01));
        r->close();
        return 0;
    }
    (void)wiring;
    std::puts("[LORA-DIAG] FAIL: no SX1278 answered 0x12/0x22 on SPI0 (check 3.3V/GND/MOSI/MISO/SCLK/CE0/RST24)");
    return 1;
}

}  // namespace isdc
