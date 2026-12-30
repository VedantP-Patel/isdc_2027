#include "activity_logger.hpp"
#include "common.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <sstream>

namespace fs = std::filesystem;

namespace isdc {

namespace {

const char* mav_msg_name(uint32_t msg_id) {
    switch (msg_id) {
        case 0: return "HEARTBEAT";
        case 11: return "SET_MODE";
        case 20: return "PARAM_REQUEST_READ";
        case 21: return "PARAM_REQUEST_LIST";
        case 22: return "PARAM_VALUE";
        case 23: return "PARAM_SET";
        case 66: return "REQUEST_DATA_STREAM";
        case 69: return "MANUAL_CONTROL";
        case 75: return "COMMAND_INT";
        case 76: return "COMMAND_LONG";
        case 77: return "COMMAND_ACK";
        case 84: return "SET_POSITION_TARGET_LOCAL_NED";
        case 86: return "SET_POSITION_TARGET_GLOBAL_INT";
        case 176: return "DO_SET_MODE";
        case 251: return "NAMED_VALUE_FLOAT";
        case 253: return "STATUSTEXT";
        default: return "";
    }
}

const char* mav_cmd_name(uint16_t cmd_id) {
    switch (cmd_id) {
        case 20: return "NAV_RETURN_TO_LAUNCH";
        case 21: return "NAV_LAND";
        case 22: return "NAV_TAKEOFF";
        case 176: return "MAV_CMD_DO_SET_MODE";
        case 185: return "MAV_CMD_DO_FLIGHTTERMINATION";
        case 206: return "MAV_CMD_DO_SET_CAM_TRIGG_DIST";
        case 400: return "MAV_CMD_COMPONENT_ARM_DISARM";
        case 511: return "MAV_CMD_SET_MESSAGE_INTERVAL";
        case 519: return "MAV_CMD_REQUEST_MESSAGE";
        case 2000: return "MAV_CMD_IMAGE_START_CAPTURE";
        default: return "";
    }
}

inline uint32_t read_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline uint16_t read_u16_le(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline float read_f32_le(const uint8_t* p) {
    uint32_t v = read_u32_le(p);
    float f = 0.0f;
    std::memcpy(&f, &v, sizeof(f));
    return f;
}

std::string replace_all(std::string s, const std::string& from, const std::string& to) {
    size_t pos = 0;
    while ((pos = s.find(from, pos)) != std::string::npos) {
        s.replace(pos, from.size(), to);
        pos += to.size();
    }
    return s;
}

const char* kHtmlHeader = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ISDC 2027 RPi 5 Activity &amp; LoRa Log Viewer</title>
<style>
  :root {
    --bg: #0b111a; --panel: #131c29; --panel-2: #192436; --border: #26354d;
    --text: #e6edf7; --muted: #8ea3bf; --accent: #38bdf8;
    --rx: #22c55e; --tx: #f59e0b; --int: #818cf8; --danger: #ef4444;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: ui-sans-serif, system-ui, -apple-system, Segoe UI, Roboto, sans-serif; background: var(--bg); color: var(--text); }
  header { padding: 16px 20px; background: var(--panel); border-bottom: 1px solid var(--border); display: flex; flex-wrap: wrap; gap: 12px; align-items: center; justify-content: space-between; }
  h1 { margin: 0; font-size: 18px; font-weight: 600; }
  .meta { color: var(--muted); font-size: 12px; margin-top: 4px; }
  .chips { display: flex; flex-wrap: wrap; gap: 8px; }
  .chip { padding: 4px 10px; border-radius: 999px; font-size: 12px; border: 1px solid var(--border); background: var(--panel-2); color: var(--muted); }
  .chip.on { border-color: rgba(34, 197, 94, 0.5); color: #86efac; background: rgba(34, 197, 94, 0.12); }
  .controls { padding: 12px 20px; background: var(--panel); border-bottom: 1px solid var(--border); display: flex; flex-wrap: wrap; gap: 10px; align-items: center; }
  input[type="search"], select { background: var(--bg); color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 7px 10px; font-size: 13px; }
  input[type="search"] { min-width: 240px; flex: 1; max-width: 420px; }
  .btn { background: var(--panel-2); color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 6px 10px; font-size: 12px; cursor: pointer; }
  .stats { font-size: 12px; color: var(--muted); margin-left: auto; }
  .wrap { padding: 14px 20px 32px; overflow-x: auto; }
  table { width: 100%; border-collapse: collapse; font-size: 12.5px; }
  th, td { text-align: left; padding: 8px 10px; border-bottom: 1px solid var(--border); vertical-align: top; }
  th { color: var(--muted); font-weight: 600; background: var(--panel); position: sticky; top: 0; }
  tr:hover td { background: rgba(255, 255, 255, 0.025); }
  .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; font-size: 12px; }
  .badge { display: inline-block; padding: 2px 7px; border-radius: 4px; font-size: 11px; font-weight: 600; }
  .dir-RX { background: rgba(34, 197, 94, 0.16); color: #86efac; }
  .dir-TX { background: rgba(245, 158, 11, 0.18); color: #fcd34d; }
  .dir-INTERNAL { background: rgba(129, 140, 248, 0.18); color: #c7d2fe; }
  .cat { background: var(--panel-2); color: var(--accent); border: 1px solid var(--border); }
  .kill { background: rgba(239, 68, 68, 0.2); color: #fca5a5; }
  details summary { cursor: pointer; color: var(--muted); }
  pre { margin: 6px 0 0; padding: 8px; border-radius: 6px; background: var(--bg); border: 1px solid var(--border); max-width: 520px; overflow-x: auto; white-space: pre-wrap; word-break: break-word; }
</style>
</head>
<body>
<header>
  <div>
    <h1>ISDC 2027 RPi 5 Activity &amp; LoRa Log (C++)</h1>
    <div class="meta" id="metaLine">Loading...</div>
  </div>
  <div class="chips" id="featureChips"></div>
</header>
<div class="controls">
  <input id="searchBox" type="search" placeholder="Search summary, event, LoRa payload, command...">
  <select id="catFilter"><option value="ALL">All Categories</option></select>
  <select id="dirFilter">
    <option value="ALL">All Directions</option>
    <option value="RX">RX (Incoming)</option>
    <option value="TX">TX (Outgoing)</option>
    <option value="INTERNAL">INTERNAL</option>
  </select>
  <button class="btn" id="reverseBtn" type="button">Newest First</button>
  <span class="stats" id="statsLine"></span>
</div>
<div class="wrap">
  <table>
    <thead>
      <tr>
        <th>Time (IST)</th><th>Elapsed</th><th>Dir</th><th>Category</th><th>Source</th><th>Event</th><th>Summary</th><th>LoRa / Kill</th><th>Details</th>
      </tr>
    </thead>
    <tbody id="tbody"></tbody>
  </table>
</div>
<script id="log-payload" type="application/json">)HTML";

const char* kHtmlFooter = R"HTML(</script>
<script>
(function() {
  const payload = JSON.parse(document.getElementById("log-payload").textContent || "{}");
  const events = payload.events || [];
  const features = payload.connected_features || {};
  const meta = payload.meta || {};
  let newestFirst = true;
  document.getElementById("metaLine").textContent =
    `Session: ${meta.session_tag || "-"} | Total logged: ${meta.total_events || events.length} | Showing: ${events.length} | Updated: ${meta.updated_ist || "-"}`;
  const chipsEl = document.getElementById("featureChips");
  Object.keys(features).sort().forEach((k) => {
    const f = features[k] || {};
    const span = document.createElement("span");
    span.className = "chip" + (f.connected ? " on" : "");
    span.textContent = f.connected ? `${k}: ON${f.detail ? " (" + f.detail + ")" : ""}` : `${k}: OFF`;
    chipsEl.appendChild(span);
  });
  const catSel = document.getElementById("catFilter");
  Array.from(new Set(events.map((e) => e.category).filter(Boolean))).sort().forEach((c) => {
    const opt = document.createElement("option");
    opt.value = c; opt.textContent = c; catSel.appendChild(opt);
  });
  const searchBox = document.getElementById("searchBox");
  const dirSel = document.getElementById("dirFilter");
  const reverseBtn = document.getElementById("reverseBtn");
  const tbody = document.getElementById("tbody");
  const statsLine = document.getElementById("statsLine");
  function esc(s) {
    return String(s == null ? "" : s).replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/>/g,"&gt;").replace(/"/g,"&quot;");
  }
  function render() {
    const q = searchBox.value.trim().toLowerCase();
    const cat = catSel.value;
    const dir = dirSel.value;
    let rows = events.filter((e) => {
      if (cat !== "ALL" && e.category !== cat) return false;
      if (dir !== "ALL" && e.direction !== dir) return false;
      if (!q) return true;
      return JSON.stringify(e).toLowerCase().includes(q);
    });
    if (newestFirst) rows = rows.slice().reverse();
    statsLine.textContent = `${rows.length} matching row(s)`;
    tbody.innerHTML = rows.slice(0, 2500).map((e) => {
      const bits = [];
      if (e.lora_rf_chip) bits.push(e.lora_rf_chip);
      if (e.lora_freq_mhz != null && e.lora_freq_mhz !== "") bits.push(`${e.lora_freq_mhz}MHz`);
      if (e.lora_rssi_dbm != null && e.lora_rssi_dbm !== "") bits.push(`RSSI ${e.lora_rssi_dbm}`);
      if (e.lora_snr_db != null && e.lora_snr_db !== "") bits.push(`SNR ${e.lora_snr_db}`);
      if (e.kill_state) bits.push(e.kill_state);
      const ks = String(e.kill_state || "");
      const isKill = ks.includes("TRIGGERED") || ks.includes("KILLING_INITIATED") || String(e.event || "").includes("KILL");
      const details = e.data && Object.keys(e.data).length
        ? `<details><summary>JSON</summary><pre class="mono">${esc(JSON.stringify(e.data, null, 2))}</pre></details>` : "";
      return `<tr><td class="mono">${esc(e.ist_time)}</td><td class="mono">${Number(e.elapsed_s||0).toFixed(2)}s</td>` +
        `<td><span class="badge dir-${esc(e.direction)}">${esc(e.direction)}</span></td>` +
        `<td><span class="badge cat">${esc(e.category)}</span></td><td class="mono">${esc(e.source)}</td>` +
        `<td class="mono">${esc(e.event)}</td><td>${esc(e.summary)}</td>` +
        `<td class="mono">${isKill ? '<span class="badge kill">' + esc(bits.join(" | ")) + '</span>' : esc(bits.join(" | "))}</td><td>${details}</td></tr>`;
    }).join("") || '<tr><td colspan="9" style="color:var(--muted)">No matching events.</td></tr>';
  }
  searchBox.addEventListener("input", render);
  catSel.addEventListener("change", render);
  dirSel.addEventListener("change", render);
  reverseBtn.addEventListener("click", () => {
    newestFirst = !newestFirst;
    reverseBtn.textContent = newestFirst ? "Newest First" : "Oldest First";
    render();
  });
  render();
})();
</script>
</body>
</html>
)HTML";

}  // namespace

std::string kill_cmd_name(uint8_t cmd) {
    switch (cmd) {
        case 0x01: return "HEARTBEAT_ARMED";
        case 0x02: return "KILL_TRIGGER";
        case 0x03: return "ARM_RESET";
        default: {
            char buf[16];
            std::snprintf(buf, sizeof(buf), "CMD_0x%02X", cmd);
            return buf;
        }
    }
}

MavPacketSummary summarize_mavlink_packet(const uint8_t* raw, size_t len) {
    MavPacketSummary out;
    out.len = len;
    if (!raw || len < 8) return out;
    const uint8_t* payload = nullptr;
    size_t plen = 0;

    if (raw[0] == 0xFE) {
        plen = raw[1];
        if (len < plen + 8) return out;
        out.mav_ver = 1;
        out.sys_id = raw[3];
        out.comp_id = raw[4];
        out.msg_id = raw[5];
        payload = raw + 6;
    } else if (raw[0] == 0xFD && len >= 12) {
        plen = raw[1];
        uint8_t incompat = raw[2];
        size_t flen = 12 + plen + ((incompat & 0x01) ? 13 : 0);
        if (len < flen) return out;
        out.mav_ver = 2;
        out.sys_id = raw[5];
        out.comp_id = raw[6];
        out.msg_id = static_cast<uint32_t>(raw[7]) | (static_cast<uint32_t>(raw[8]) << 8) |
                     (static_cast<uint32_t>(raw[9]) << 16);
        payload = raw + 10;
    } else {
        return out;
    }

    out.valid = true;
    const char* mn = mav_msg_name(out.msg_id);
    out.msg_name = (*mn) ? mn : ("MSG_" + std::to_string(out.msg_id));

    if (out.msg_id == 76 && plen >= 30) {
        uint8_t p[33]{};
        std::memcpy(p, payload, std::min<size_t>(plen, 33));
        out.has_cmd = true;
        out.param1 = read_f32_le(p);
        out.param2 = read_f32_le(p + 4);
        out.cmd_id = read_u16_le(p + 28);
        out.target_sys = p[30];
        out.target_comp = p[31];
        const char* cn = mav_cmd_name(out.cmd_id);
        out.cmd_name = (*cn) ? cn : ("MAV_CMD_" + std::to_string(out.cmd_id));
    } else if (out.msg_id == 11 && plen >= 5) {
        out.has_cmd = true;
        out.cmd_name = "SET_MODE";
        out.target_sys = payload[4];
    } else if (out.msg_id == 253 && plen >= 2) {
        out.severity = payload[0];
        size_t max_t = std::min<size_t>(plen - 1, 50);
        size_t end = 0;
        while (end < max_t && payload[1 + end] != 0) ++end;
        out.statustext.assign(reinterpret_cast<const char*>(payload + 1), end);
    }
    return out;
}

std::string MavPacketSummary::to_json() const {
    if (!valid) return "{\"valid\":false,\"len\":" + std::to_string(len) + "}";
    std::ostringstream oss;
    oss << "{\"valid\":true,\"mav_ver\":" << mav_ver
        << ",\"sys_id\":" << sys_id
        << ",\"comp_id\":" << comp_id
        << ",\"msg_id\":" << msg_id
        << ",\"msg_name\":\"" << json_escape(msg_name) << "\""
        << ",\"len\":" << len;
    if (has_cmd) {
        oss << ",\"cmd_id\":" << cmd_id
            << ",\"cmd_name\":\"" << json_escape(cmd_name) << "\""
            << ",\"param1\":" << param1
            << ",\"param2\":" << param2;
    }
    if (!statustext.empty()) {
        oss << ",\"severity\":" << static_cast<int>(severity)
            << ",\"text\":\"" << json_escape(statustext) << "\"";
    }
    oss << "}";
    return oss.str();
}

RpiActivityLogger::RpiActivityLogger(const std::string& out_dir,
                                     double html_refresh_s,
                                     size_t max_html_events,
                                     uint64_t min_free_mb,
                                     uint64_t max_file_mb)
    : logs_dir_((out_dir.empty() ? default_evidence_dir() : out_dir) + "/Logs"),
      html_refresh_s_(std::max(0.5, html_refresh_s)),
      max_html_events_(std::max<size_t>(100, max_html_events)),
      min_free_bytes_(std::max<uint64_t>(16, min_free_mb) * 1024ULL * 1024ULL),
      max_file_bytes_(std::max<uint64_t>(1, max_file_mb) * 1024ULL * 1024ULL),
      t0_(monotonic_sec()) {}

RpiActivityLogger::~RpiActivityLogger() { close(); }

void RpiActivityLogger::set_time_offset(double offset_s) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    time_offset_s_ = offset_s;
}

std::string RpiActivityLogger::jsonl_path() const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    return jsonl_path_;
}

std::string RpiActivityLogger::csv_path() const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    return csv_path_;
}

std::string RpiActivityLogger::html_path() const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    return html_path_;
}

bool RpiActivityLogger::has_disk_space_unlocked(double now_s) {
    if ((now_s - last_space_check_) < 20.0 && last_space_check_ > 0.0) return !disk_low_;
    last_space_check_ = now_s;
    std::error_code ec;
    fs::create_directories(logs_dir_, ec);
    auto sp = fs::space(logs_dir_, ec);
    if (ec) return false;
    disk_low_ = sp.available < min_free_bytes_;
    return !disk_low_;
}

bool RpiActivityLogger::ensure_open_unlocked(double now_s) {
    if (closed_) return false;
    if (!has_disk_space_unlocked(now_s)) return false;
    if (jsonl_fp_.is_open() && !jsonl_path_.empty()) {
        std::error_code ec;
        auto sz = fs::file_size(jsonl_path_, ec);
        if (!ec && sz >= max_file_bytes_) {
            close_handles_unlocked();
        } else {
            return true;
        }
    }
    if (jsonl_fp_.is_open()) return true;

    std::error_code ec;
    fs::create_directories(logs_dir_, ec);
    auto ist = format_ist_now(time_offset_s_);
    ++part_idx_;
    session_tag_ = (part_idx_ == 1) ? ist.tag : (ist.tag + "_p" + std::to_string(part_idx_));
    jsonl_path_ = logs_dir_ + "/Rpi_Activity_" + session_tag_ + ".jsonl";
    csv_path_ = logs_dir_ + "/Rpi_Activity_" + session_tag_ + ".csv";
    html_path_ = logs_dir_ + "/Rpi_Activity_" + session_tag_ + ".html";

    jsonl_fp_.open(jsonl_path_, std::ios::app);
    bool need_hdr = !fs::exists(csv_path_, ec) || fs::file_size(csv_path_, ec) == 0;
    csv_fp_.open(csv_path_, std::ios::app);
    if (!jsonl_fp_.is_open() || !csv_fp_.is_open()) return false;
    if (need_hdr) {
        csv_fp_ << "ist_date,ist_time,elapsed_s,category,direction,source,event,summary,"
                   "lora_rf_chip,lora_freq_mhz,lora_rssi_dbm,lora_snr_db,kill_state,"
                   "kill_stage,command,details_json\n";
        csv_fp_.flush();
    }
    return true;
}

bool RpiActivityLogger::set_feature_connected(const std::string& feature, bool connected, const std::string& detail) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    auto it = features_.find(feature);
    bool prev_conn = (it != features_.end() && it->second.connected);
    auto ist = format_ist_now(time_offset_s_);
    features_[feature] = FeatureInfo{connected, connected ? detail : "", ist.time_hms};
    if (it == features_.end()) return connected;
    return prev_conn != connected;
}

bool RpiActivityLogger::is_feature_connected(const std::string& feature) const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    auto it = features_.find(feature);
    return it != features_.end() && it->second.connected;
}

void RpiActivityLogger::log(const std::string& category,
                            const std::string& direction,
                            const std::string& source,
                            const std::string& event,
                            const std::string& summary,
                            const LogOptions& opts) {
    double cur_now = opts.now_s.value_or(monotonic_sec());
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (!ensure_open_unlocked(cur_now)) return;

    auto ist = format_ist_now(time_offset_s_);
    double elapsed_s = std::max(0.0, cur_now - t0_);
    std::string cat_u = category;
    for (char& c : cat_u) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    std::string dir_u = direction;
    for (char& c : dir_u) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));

    std::string data_json = opts.details_json.empty() ? "{}" : opts.details_json;

    char elap_buf[32];
    std::snprintf(elap_buf, sizeof(elap_buf), "%.3f", elapsed_s);

    std::ostringstream js;
    js << "{\"timestamp_iso\":\"" << ist.iso
       << "\",\"ist_date\":\"" << ist.date
       << "\",\"ist_time\":\"" << ist.time_ms
       << "\",\"elapsed_s\":" << elap_buf
       << ",\"category\":\"" << json_escape(cat_u)
       << "\",\"direction\":\"" << json_escape(dir_u)
       << "\",\"source\":\"" << json_escape(source)
       << "\",\"event\":\"" << json_escape(event)
       << "\",\"summary\":\"" << json_escape(summary)
       << "\",\"lora_rf_chip\":\"" << json_escape(opts.lora_rf_chip) << "\"";

    if (opts.lora_freq_mhz.has_value()) {
        char fbuf[32];
        std::snprintf(fbuf, sizeof(fbuf), "%.3f", *opts.lora_freq_mhz);
        js << ",\"lora_freq_mhz\":" << fbuf;
    } else {
        js << ",\"lora_freq_mhz\":null";
    }
    if (opts.lora_rssi_dbm.has_value()) {
        js << ",\"lora_rssi_dbm\":" << *opts.lora_rssi_dbm;
    } else {
        js << ",\"lora_rssi_dbm\":null";
    }
    if (opts.lora_snr_db.has_value()) {
        char sbuf[32];
        std::snprintf(sbuf, sizeof(sbuf), "%.2f", *opts.lora_snr_db);
        js << ",\"lora_snr_db\":" << sbuf;
    } else {
        js << ",\"lora_snr_db\":null";
    }
    js << ",\"kill_state\":\"" << json_escape(opts.kill_state)
       << "\",\"kill_stage\":\"" << json_escape(opts.kill_stage)
       << "\",\"command\":\"" << json_escape(opts.command)
       << "\",\"data\":" << data_json << "}";

    std::string record = js.str();
    jsonl_fp_ << record << "\n";
    jsonl_fp_.flush();

    std::string freq_s, rssi_s, snr_s;
    if (opts.lora_freq_mhz.has_value()) {
        char b[32];
        std::snprintf(b, sizeof(b), "%.3f", *opts.lora_freq_mhz);
        freq_s = b;
    }
    if (opts.lora_rssi_dbm.has_value()) rssi_s = std::to_string(*opts.lora_rssi_dbm);
    if (opts.lora_snr_db.has_value()) {
        char b[32];
        std::snprintf(b, sizeof(b), "%.2f", *opts.lora_snr_db);
        snr_s = b;
    }

    csv_fp_ << csv_escape(ist.date) << ','
            << csv_escape(ist.time_ms) << ','
            << elap_buf << ','
            << csv_escape(cat_u) << ','
            << csv_escape(dir_u) << ','
            << csv_escape(source) << ','
            << csv_escape(event) << ','
            << csv_escape(summary) << ','
            << csv_escape(opts.lora_rf_chip) << ','
            << freq_s << ','
            << rssi_s << ','
            << snr_s << ','
            << csv_escape(opts.kill_state) << ','
            << csv_escape(opts.kill_stage) << ','
            << csv_escape(opts.command) << ','
            << csv_escape(opts.details_json) << "\n";
    csv_fp_.flush();

    if (html_events_.size() >= max_html_events_) html_events_.pop_front();
    html_events_.push_back(std::move(record));
    ++total_events_;
    dirty_html_ = true;
    if ((cur_now - last_html_write_) >= html_refresh_s_) {
        flush_html_unlocked(cur_now);
    }
}

bool RpiActivityLogger::log_if_connected(const std::string& feature,
                                         const std::string& category,
                                         const std::string& direction,
                                         const std::string& source,
                                         const std::string& event,
                                         const std::string& summary,
                                         const LogOptions& opts) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (!is_feature_connected(feature)) return false;
    log(category, direction, source, event, summary, opts);
    return true;
}

bool RpiActivityLogger::log_throttled(const std::string& throttle_key,
                                      double interval_s,
                                      const std::string& category,
                                      const std::string& direction,
                                      const std::string& source,
                                      const std::string& event,
                                      const std::string& summary,
                                      const std::string& require_feature,
                                      const LogOptions& opts) {
    double cur_now = opts.now_s.value_or(monotonic_sec());
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (!require_feature.empty() && !is_feature_connected(require_feature)) return false;
    auto it = throttle_at_.find(throttle_key);
    if (it != throttle_at_.end() && (cur_now - it->second) < std::max(0.1, interval_s)) return false;
    throttle_at_[throttle_key] = cur_now;
    LogOptions copy = opts;
    copy.now_s = cur_now;
    log(category, direction, source, event, summary, copy);
    return true;
}

void RpiActivityLogger::flush_html_unlocked(double now_s) {
    if (html_path_.empty() || !dirty_html_) return;
    auto ist = format_ist_now(time_offset_s_);

    std::ostringstream payload;
    payload << "{\"meta\":{\"session_tag\":\"" << json_escape(session_tag_)
            << "\",\"total_events\":" << total_events_
            << ",\"updated_ist\":\"" << ist.date << " " << ist.time_hms << " IST\"},\"connected_features\":{";
    bool first_f = true;
    for (const auto& kv : features_) {
        if (!first_f) payload << ',';
        first_f = false;
        payload << "\"" << json_escape(kv.first) << "\":{\"connected\":"
                << (kv.second.connected ? "true" : "false")
                << ",\"detail\":\"" << json_escape(kv.second.detail)
                << "\",\"updated_ist\":\"" << json_escape(kv.second.updated_ist) << "\"}";
    }
    payload << "},\"events\":[";
    for (size_t i = 0; i < html_events_.size(); ++i) {
        if (i > 0) payload << ',';
        payload << html_events_[i];
    }
    payload << "]}";

    std::string safe_json = replace_all(payload.str(), "</", "<\\/");
    std::string tmp_path = html_path_ + ".tmp";
    {
        std::ofstream hf(tmp_path, std::ios::trunc);
        if (!hf.is_open()) return;
        hf << kHtmlHeader << safe_json << kHtmlFooter;
        hf.flush();
        if (!hf.good()) return;
    }
    std::error_code ec;
    fs::rename(tmp_path, html_path_, ec);
    if (ec) {
        fs::remove(tmp_path, ec);
        return;
    }
    dirty_html_ = false;
    last_html_write_ = now_s;
}

void RpiActivityLogger::flush_html() {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    flush_html_unlocked(monotonic_sec());
}

void RpiActivityLogger::close_handles_unlocked() {
    if (jsonl_fp_.is_open()) {
        jsonl_fp_.flush();
        jsonl_fp_.close();
    }
    if (csv_fp_.is_open()) {
        csv_fp_.flush();
        csv_fp_.close();
    }
}

void RpiActivityLogger::close() {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (closed_) return;
    flush_html_unlocked(monotonic_sec());
    close_handles_unlocked();
    closed_ = true;
}

}  // namespace isdc
