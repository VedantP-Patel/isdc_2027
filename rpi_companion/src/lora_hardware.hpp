#pragma once

#include "activity_logger.hpp"
#include "mavlink_uart.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace isdc {

class GpioLine {
public:
    GpioLine() = default;
    ~GpioLine();
    GpioLine(const GpioLine&) = delete;
    GpioLine& operator=(const GpioLine&) = delete;

    bool request_output(int chip_fd, int pin, int initial_val);
    bool request_input(int chip_fd, int pin, int pull_mode = 0);  // 0=none, 1=pull_up, 2=pull_down
    bool write(int val);
    int read() const;
    void release();
    bool is_open() const { return line_fd_ >= 0; }
    int pin() const { return pin_; }

private:
    int line_fd_ = -1;
    int pin_ = -1;
    bool v2_ = true;
};

int open_rpi_gpiochip();

struct RxPacket {
    std::vector<uint8_t> raw;
    int rssi_dbm = -127;
    double snr_db = -20.0;
};

class IRadioDriver {
public:
    virtual ~IRadioDriver() = default;
    virtual std::string name() const = 0;
    virtual double freq_mhz() const = 0;
    virtual std::optional<RxPacket> poll_rx() = 0;
    virtual void send_tx(const uint8_t* data, size_t len) = 0;
    virtual bool ensure_rx_healthy() = 0;
    virtual uint8_t read_reg(uint8_t reg) = 0;
    virtual void close() = 0;
};

class Sx127xDriver : public IRadioDriver {
public:
    Sx127xDriver(int spi_fd, uint32_t spi_hz, int chip_fd,
                 std::unique_ptr<GpioLine> cs_line,
                 std::unique_ptr<GpioLine> rst_line,
                 std::unique_ptr<GpioLine> dio0_line,
                 double freq_mhz, int hw_cs);
    ~Sx127xDriver() override;

    std::string name() const override { return name_; }
    double freq_mhz() const override { return freq_mhz_; }
    std::optional<RxPacket> poll_rx() override;
    void send_tx(const uint8_t* data, size_t len) override;
    bool ensure_rx_healthy() override;
    uint8_t read_reg(uint8_t reg) override { return rreg(reg); }
    void close() override;

private:
    void init_radio();
    std::vector<uint8_t> xfer(const std::vector<uint8_t>& tx);
    uint8_t rreg(uint8_t reg);
    void wreg(uint8_t reg, uint8_t val);

    int spi_fd_ = -1;
    uint32_t spi_hz_ = 500000;
    int chip_fd_ = -1;
    std::unique_ptr<GpioLine> cs_line_;
    std::unique_ptr<GpioLine> rst_line_;
    std::unique_ptr<GpioLine> dio0_line_;
    double freq_mhz_ = 433.2;
    int spi_miss_streak_ = 0;
    std::string name_;
};

std::unique_ptr<IRadioDriver> probe_rpi5_lora();

class DirectGpioKill {
public:
    DirectGpioKill();
    ~DirectGpioKill();

    bool poll_triggered();
    void set_relay_killed(bool killed);
    void close();

    bool has_in_pin() const { return in_pin_.has_value(); }
    bool has_out_pin() const { return out_pin_.has_value(); }
    int in_pin() const { return in_pin_.value_or(-1); }
    int out_pin() const { return out_pin_.value_or(-1); }

private:
    std::optional<int> in_pin_;
    std::optional<int> out_pin_;
    bool in_active_low_ = true;
    bool out_active_high_ = true;
    int chip_fd_ = -1;
    GpioLine in_line_;
    GpioLine out_line_;
    int assert_count_ = 0;
};

struct UsbRxMessage {
    std::string state = "UNKNOWN";
    int rssi = -127;
    double snr = -20.0;
    double freq_mhz = 433.2;
    std::string rf_chip = "SX1278";
    std::string reg42;
    std::string raw_line;
    std::string port;
};

class UsbEspKillRxReader {
public:
    explicit UsbEspKillRxReader(std::function<std::vector<std::string>()> exclude_ports_fn = nullptr);
    ~UsbEspKillRxReader();

    static std::optional<UsbRxMessage> parse_rx_json(const std::string& line);
    std::vector<UsbRxMessage> poll_updates(std::optional<double> now_s = std::nullopt);
    void close();

    std::string claimed_port;
    std::string rf_label = "none";
    double freq_mhz = 433.2;

private:
    void ensure_open(double now_s);

    std::function<std::vector<std::string>()> exclude_ports_fn_;
    int fd_ = -1;
    std::string port_label_;
    std::vector<uint8_t> rx_buf_;
    double probe_started_at_ = 0.0;
    double last_scan_ = 0.0;
    double last_msg_at_ = 0.0;
    std::vector<std::string> probe_queue_;
    size_t probe_idx_ = 0;
    std::map<std::string, double> rejected_until_;
};

struct I2cAtmoSample {
    int chip_id = 0;
    double temp_c = 0.0;
    std::optional<double> press_hpa;
    std::optional<double> hum_pct;
};

class RpiI2cBmeFallback {
public:
    explicit RpiI2cBmeFallback(int bus = 1);
    std::optional<I2cAtmoSample> poll(double now_s);

    int bus = 1;
    std::optional<int> addr;
    int chip_id = 0;
    std::optional<I2cAtmoSample> latest;
    double last_read_at = 0.0;
    bool announced = false;

private:
    bool probe();

    struct CalData {
        uint16_t T1 = 0;
        int16_t T2 = 0, T3 = 0;
        uint16_t P1 = 0;
        int16_t P2 = 0, P3 = 0, P4 = 0, P5 = 0, P6 = 0, P7 = 0, P8 = 0, P9 = 0;
        uint8_t H1 = 0, H3 = 0;
        int16_t H2 = 0, H4 = 0, H5 = 0;
        int8_t H6 = 0;
    } cal_{};
    double last_probe_at_ = 0.0;
};

class RpiKillMonitor {
public:
    explicit RpiKillMonitor(const std::string& exclude_uart_port = "",
                            const std::string& evidence_dir = "",
                            int rc_log_channel = 5,
                            std::shared_ptr<RpiActivityLogger> activity_logger = nullptr);
    ~RpiKillMonitor();

    void emit_statustext(uint8_t severity, const std::string& text,
                         int gcs_sock_fd, const std::vector<std::string>& gcs_targets, int mav_port);
    void start_background_loop(int gcs_sock_fd, std::function<std::vector<std::string>()> get_targets_fn,
                               int mav_port, double hz = 50.0);
    void stop();
    bool is_fresh(uint32_t epoch, uint32_t nonce, std::optional<double> now_s = std::nullopt);
    std::pair<bool, std::string> poll(int gcs_sock_fd, const std::vector<std::string>& gcs_targets,
                                      int mav_port, const std::optional<AtmoReading>& extra_atmo = std::nullopt);
    std::array<double, 4> status_floats() const;

    // Test / injection hooks
    void set_radio_for_test(std::unique_ptr<IRadioDriver> radio);
    void set_usb_poll_hook_for_test(std::function<std::vector<UsbRxMessage>(double)> hook);
    bool bind_udp_for_test(uint16_t port, uint16_t& bound_port);

    std::shared_ptr<RpiActivityLogger> activity_logger;
    std::unique_ptr<IRadioDriver> radio;
    DirectGpioKill gpio_kill;
    RpiPixhawkUartBridge fc_uart;
    UsbEspKillRxReader usb_rx;
    RpiBmeRcCsvLogger bme_logger;
    RpiI2cBmeFallback i2c_bme;
    int udp_fd = -1;
    uint32_t last_epoch = 0;
    uint32_t last_nonce = 0;
    std::string state = "UNKNOWN";
    int rssi_dbm = -120;
    double snr_db = -20.0;
    double freq_mhz = 2412.0;
    double last_rx_at = 0.0;

private:
    void broadcast_mav(uint32_t msg_id, const uint8_t* payload, size_t plen,
                       int gcs_sock_fd, const std::vector<std::string>& gcs_targets, int mav_port);
    void push_kill_telemetry(double now_s, int gcs_sock_fd,
                             const std::vector<std::string>& gcs_targets, int mav_port);

    mutable std::mutex mtx_;
    double t0_;
    bool spi_disabled_ = false;
    double last_radio_probe_at_ = 0.0;
    double last_radio_check_at_ = 0.0;
    std::atomic<bool> radio_probing_{false};
    std::optional<std::pair<uint32_t, uint32_t>> resync_candidate_;
    std::optional<bool> last_relay_logged_;
    uint8_t mav_seq_ = 0;
    double last_comp_hb_at_ = 0.0;
    double last_telem_push_at_ = 0.0;
    std::string last_pushed_state_ = "UNKNOWN";
    std::string last_logged_usb_state_;
    std::string last_logged_usb_chip_;
    double last_logged_usb_freq_ = 0.0;
    int last_logged_usb_rssi_ = -999;
    double last_logged_usb_at_ = 0.0;
    int suppressed_usb_same_ = 0;
    std::string last_logged_spi_cmd_;
    std::string last_logged_spi_state_;
    int last_logged_spi_rssi_ = -999;
    double last_logged_spi_at_ = 0.0;
    int suppressed_spi_same_ = 0;
    std::atomic<bool> bg_stop_{false};
    std::thread bg_thread_;
    std::thread probe_thread_;
    std::function<std::vector<UsbRxMessage>(double)> usb_poll_hook_;
};

int diag_rpi5_lora_cli(bool wiring);

}  // namespace isdc
