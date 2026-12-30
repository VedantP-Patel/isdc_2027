#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace isdc {

inline double monotonic_sec() {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

inline double unix_sec() {
    using clock = std::chrono::system_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

struct IstTimestamp {
    std::string date;     // YYYY-MM-DD
    std::string time_hms; // HH:MM:SS
    std::string time_ms;  // HH:MM:SS.mmm
    std::string iso;      // YYYY-MM-DDTHH:MM:SS.mmm+05:30
    std::string tag;      // YYYY-MM-DD_HH-MM-SS_IST
};

inline IstTimestamp format_ist_now(double offset_s = 0.0) {
    double total_s = unix_sec() + offset_s + 19800.0;  // IST = UTC + 05:30
    if (total_s < 0.0) total_s = 0.0;
    std::time_t secs = static_cast<std::time_t>(total_s);
    int ms = static_cast<int>((total_s - static_cast<double>(secs)) * 1000.0);
    if (ms < 0) ms = 0;
    if (ms > 999) ms = 999;

    std::tm tm_utc{};
    gmtime_r(&secs, &tm_utc);

    char d_buf[40], t_buf[40], tag_buf[80];
    std::snprintf(d_buf, sizeof(d_buf), "%04d-%02d-%02d",
                  tm_utc.tm_year + 1900, tm_utc.tm_mon + 1, tm_utc.tm_mday);
    std::snprintf(t_buf, sizeof(t_buf), "%02d:%02d:%02d",
                  tm_utc.tm_hour, tm_utc.tm_min, tm_utc.tm_sec);
    std::snprintf(tag_buf, sizeof(tag_buf), "%04d-%02d-%02d_%02d-%02d-%02d_IST",
                  tm_utc.tm_year + 1900, tm_utc.tm_mon + 1, tm_utc.tm_mday,
                  tm_utc.tm_hour, tm_utc.tm_min, tm_utc.tm_sec);
    char ms_buf[16];
    std::snprintf(ms_buf, sizeof(ms_buf), ".%03d", ms);

    IstTimestamp out;
    out.date = d_buf;
    out.time_hms = t_buf;
    out.time_ms = std::string(t_buf) + ms_buf;
    out.iso = out.date + "T" + out.time_ms + "+05:30";
    out.tag = tag_buf;
    return out;
}

inline std::string trim_copy(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    size_t b = s.size();
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
    return s.substr(a, b - a);
}

inline std::string json_escape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (unsigned char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
        }
    }
    return out;
}

inline std::string csv_escape(const std::string& s) {
    bool need_q = false;
    for (char c : s) {
        if (c == ',' || c == '"' || c == '\n' || c == '\r') {
            need_q = true;
            break;
        }
    }
    if (!need_q) return s;
    std::string out = "\"";
    for (char c : s) {
        if (c == '"') out += "\"\"";
        else out.push_back(c);
    }
    out += '"';
    return out;
}

inline std::string bytes_to_hex(const uint8_t* data, size_t len) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(len * 2);
    for (size_t i = 0; i < len; ++i) {
        out.push_back(kHex[(data[i] >> 4) & 0xF]);
        out.push_back(kHex[data[i] & 0xF]);
    }
    return out;
}

inline std::map<std::string, std::string> load_companion_env() {
    std::map<std::string, std::string> vals;
    const char* env_p = std::getenv("ISDC_COMPANION_ENV");
    std::string path = (env_p && *env_p) ? env_p : "/etc/isdc/companion.env";
    std::ifstream ifs(path);
    std::string line;
    while (std::getline(ifs, line)) {
        std::string t = trim_copy(line);
        if (t.empty() || t[0] == '#') continue;
        size_t eq = t.find('=');
        if (eq == std::string::npos) continue;
        std::string k = trim_copy(t.substr(0, eq));
        std::string v = trim_copy(t.substr(eq + 1));
        if (v.size() >= 2 && ((v.front() == '"' && v.back() == '"') || (v.front() == '\'' && v.back() == '\''))) {
            v = v.substr(1, v.size() - 2);
        }
        vals[k] = v;
    }
    return vals;
}

inline std::string get_env_setting(const std::map<std::string, std::string>& env_map,
                                   const char* key, const std::string& def_val = "") {
    if (const char* ev = std::getenv(key)) return std::string(ev);
    auto it = env_map.find(key);
    return it != env_map.end() ? it->second : def_val;
}

inline bool env_opt_int(const std::map<std::string, std::string>& env_map, const char* key, int& out_val) {
    std::string raw = trim_copy(get_env_setting(env_map, key));
    if (raw.empty()) return false;
    std::string low = raw;
    for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (low == "none" || low == "auto" || low == "-1") return false;
    try {
        size_t idx = 0;
        int v = std::stoi(raw, &idx, 10);
        if (idx != raw.size()) return false;
        out_val = v;
        return true;
    } catch (...) {
        return false;
    }
}

inline std::string default_evidence_dir() {
    if (const char* repo = std::getenv("ISDC_REPO_DIR")) {
        if (*repo) return std::string(repo) + "/evidence_out";
    }
    return "evidence_out";
}

}  // namespace isdc
