#pragma once

#include <array>
#include <cstdint>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace isdc {

class RpiActivityLogger;

uint16_t mav_x25_crc(const uint8_t* data, size_t len);
bool has_valid_mavlink_packet(const uint8_t* buf, size_t len);
std::vector<uint8_t> pack_mav2(uint32_t msg_id, const uint8_t* payload, size_t plen,
                               uint8_t seq, uint8_t sys_id = 1, uint8_t comp_id = 191);
std::vector<uint8_t> build_cmd_long(uint16_t cmd_id, float p1 = 0.0f, float p2 = 0.0f,
                                    uint8_t seq = 0, uint8_t target_sys = 1);
const char* copter_mode_name(uint32_t custom_mode);

class RpiPixhawkUartBridge {
public:
    explicit RpiPixhawkUartBridge(const std::string& exclude_port = "");
    ~RpiPixhawkUartBridge();

    static std::vector<std::string> candidate_uart_ports(const std::string& exclude_port = "");

    void ensure_connected();
    void write_bytes(const uint8_t* data, size_t len);
    void write_bytes(const std::vector<uint8_t>& data) { write_bytes(data.data(), data.size()); }

    void trigger_safe_land_kill();
    void reset_kill_fsm();
    void step_safe_kill();
    void poll_forward_to_gcs(int gcs_sock_fd, const std::vector<std::string>& targets, int mav_port);
    void request_data_streams(double now = -1.0);
    std::vector<std::vector<uint8_t>> inspect_mav_frames();
    void close();

    std::string exclude_port;
    int fd = -1;
    std::string port_label;
    int baud = 0;
    std::vector<uint8_t> rx_buf;
    double last_scan = 0.0;
    double last_rx_at = 0.0;
    uint8_t tx_seq = 0;
    uint8_t fc_sys_id = 1;
    bool fc_armed = false;
    uint32_t fc_custom_mode = 0;
    uint8_t landed_state = 0;
    double rel_alt_m = 0.0;
    int gps_sats = 0;
    int gps_fix_type = 0;
    std::optional<double> time_offset_s;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    std::array<uint16_t, 18> rc_channels{};
    std::optional<std::pair<double, double>> baro1_press_temp;
    std::optional<std::pair<double, double>> baro2_press_temp;
    std::optional<double> bme_temp_c;
    std::optional<double> bme_press_hpa;
    std::optional<double> bme_hum_pct;
    std::optional<int> bme_chip_id;
    std::string kill_stage = "IDLE";
    double kill_started_at = 0.0;
    double land_started_at = 0.0;
    double hover_mode_id = 2.0;
    double last_stage_tx = 0.0;

    RpiActivityLogger* activity_logger = nullptr;
    std::function<void(const std::vector<uint8_t>&)> tx_hook;

private:
    void close_probe();
    void send_kill_cmd(uint16_t cmd_id, float p1, float p2, const char* cmd_label);

    struct ProbeItem {
        std::string dev;
        int baud;
        unsigned long b_const;
    };

    int probe_fd_ = -1;
    std::string probe_dev_;
    int probe_baud_ = 0;
    double probe_started_at_ = 0.0;
    std::vector<uint8_t> probe_buf_;
    std::vector<ProbeItem> probe_queue_;
    size_t probe_idx_ = 0;
    std::map<std::string, double> non_fc_until_;
    std::optional<bool> prev_armed_;
    std::optional<uint32_t> prev_custom_mode_;
    bool rc_channels_seen_ = false;
    bool gps_seen_ = false;
    double last_stream_req_at_ = 0.0;
    int prev_ch5_band_ = -1;
    int prev_gps_fix_type_ = -1;
};

struct AtmoReading {
    std::optional<double> temp_c;
    std::optional<double> press_hpa;
    std::optional<double> hum_pct;
};

class RpiBmeRcCsvLogger {
public:
    explicit RpiBmeRcCsvLogger(const std::string& out_dir = "", int rc_channel = 5, double hz = 2.0);
    ~RpiBmeRcCsvLogger();

    std::string update(const RpiPixhawkUartBridge& bridge,
                       const std::optional<AtmoReading>& extra_atmo = std::nullopt,
                       const std::string& kill_state = "UNKNOWN",
                       std::optional<int> lora_rssi_dbm = std::nullopt,
                       std::optional<double> now_s = std::nullopt,
                       std::optional<int> bme_chip_override = std::nullopt);
    void close();

    bool logging_active = false;
    int session_id = 0;
    std::string csv_path;
    std::string summary_path;

private:
    bool want_logging(int pwm, double now_s);
    void ensure_open(double cur_now, const RpiPixhawkUartBridge& bridge);
    void write_summary();

    std::string out_dir_;
    int rc_channel_;
    double period_s_;
    double last_row_at_ = 0.0;
    std::optional<double> hold_since_;
    std::optional<double> pause_since_;
    std::optional<double> file_t0_;
    std::optional<double> session_t0_;
    std::ofstream fp_;
    uint64_t rows_written_ = 0;
    std::string start_ist_str_;
    std::string end_ist_str_;
    double max_agl_m_ = 0.0;
    std::vector<double> temps_;
    std::vector<double> press_;
    std::vector<double> hums_;
    int kill_hits_ = 0;
};

}  // namespace isdc
