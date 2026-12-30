#pragma once

#include <cstdint>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace isdc {

std::string kill_cmd_name(uint8_t cmd);

struct MavPacketSummary {
    bool valid = false;
    int mav_ver = 0;
    int sys_id = 0;
    int comp_id = 0;
    uint32_t msg_id = 0;
    std::string msg_name;
    size_t len = 0;
    bool has_cmd = false;
    uint16_t cmd_id = 0;
    std::string cmd_name;
    double param1 = 0.0;
    double param2 = 0.0;
    uint8_t target_sys = 0;
    uint8_t target_comp = 0;
    uint8_t severity = 0;
    std::string statustext;

    std::string to_json() const;
};

MavPacketSummary summarize_mavlink_packet(const uint8_t* raw, size_t len);

struct LogOptions {
    std::string details_json;  // Pre-encoded JSON object string "{...}" or empty
    std::string lora_rf_chip;
    std::optional<double> lora_freq_mhz;
    std::optional<int> lora_rssi_dbm;
    std::optional<double> lora_snr_db;
    std::string kill_state;
    std::string kill_stage;
    std::string command;
    std::optional<double> now_s;
};

class RpiActivityLogger {
public:
    explicit RpiActivityLogger(const std::string& out_dir = "",
                               double html_refresh_s = 3.0,
                               size_t max_html_events = 4000,
                               uint64_t min_free_mb = 128,
                               uint64_t max_file_mb = 50);
    ~RpiActivityLogger();

    void set_time_offset(double offset_s);
    bool set_feature_connected(const std::string& feature, bool connected, const std::string& detail = "");
    bool is_feature_connected(const std::string& feature) const;

    void log(const std::string& category,
             const std::string& direction,
             const std::string& source,
             const std::string& event,
             const std::string& summary,
             const LogOptions& opts = LogOptions{});

    bool log_if_connected(const std::string& feature,
                          const std::string& category,
                          const std::string& direction,
                          const std::string& source,
                          const std::string& event,
                          const std::string& summary,
                          const LogOptions& opts = LogOptions{});

    bool log_throttled(const std::string& throttle_key,
                       double interval_s,
                       const std::string& category,
                       const std::string& direction,
                       const std::string& source,
                       const std::string& event,
                       const std::string& summary,
                       const std::string& require_feature = "",
                       const LogOptions& opts = LogOptions{});

    void flush_html();
    void close();

    std::string logs_dir() const { return logs_dir_; }
    std::string jsonl_path() const;
    std::string csv_path() const;
    std::string html_path() const;

private:
    struct FeatureInfo {
        bool connected = false;
        std::string detail;
        std::string updated_ist;
    };

    bool has_disk_space_unlocked(double now_s);
    bool ensure_open_unlocked(double now_s);
    void flush_html_unlocked(double now_s);
    void close_handles_unlocked();

    std::string logs_dir_;
    double html_refresh_s_;
    size_t max_html_events_;
    uint64_t min_free_bytes_;
    uint64_t max_file_bytes_;

    mutable std::recursive_mutex mtx_;
    double t0_;
    std::string session_tag_;
    int part_idx_ = 0;
    std::string jsonl_path_;
    std::string csv_path_;
    std::string html_path_;
    std::ofstream jsonl_fp_;
    std::ofstream csv_fp_;
    std::deque<std::string> html_events_;  // Each element is a complete JSON object string
    uint64_t total_events_ = 0;
    bool dirty_html_ = false;
    double last_html_write_ = 0.0;
    double last_space_check_ = 0.0;
    bool disk_low_ = false;
    bool closed_ = false;
    double time_offset_s_ = 0.0;
    std::map<std::string, double> throttle_at_;
    std::map<std::string, FeatureInfo> features_;
};

}  // namespace isdc
