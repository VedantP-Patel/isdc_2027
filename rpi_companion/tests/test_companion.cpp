#include "activity_logger.hpp"
#include "aes128_kill.hpp"
#include "camera_backend.hpp"
#include "common.hpp"
#include "lora_hardware.hpp"
#include "mavlink_uart.hpp"

#include <arpa/inet.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <netinet/in.h>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>

#define CHECK(cond)                                                                             \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::fprintf(stderr, "CHECK FAILED (%s:%d): %s\n", __FILE__, __LINE__, #cond);      \
            std::abort();                                                                       \
        }                                                                                       \
    } while (0)

namespace fs = std::filesystem;
using namespace isdc;

namespace {

struct TempDir {
    fs::path path;
    explicit TempDir(const char* prefix) {
        std::string tmpl = std::string("/tmp/") + prefix + "_XXXXXX";
        std::vector<char> buf(tmpl.begin(), tmpl.end());
        buf.push_back('\0');
        char* d = ::mkdtemp(buf.data());
        CHECK(d != nullptr);
        path = d;
    }
    ~TempDir() {
        std::error_code ec;
        fs::remove_all(path, ec);
    }
};

std::string slurp(const fs::path& p) {
    std::ifstream ifs(p, std::ios::binary);
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return ss.str();
}

void test_aes128_kill_roundtrip() {
    std::array<uint8_t, 16> plain{};
    uint32_t ep = 123, nn = 7;
    std::memcpy(plain.data(), &ep, 4);
    std::memcpy(plain.data() + 4, &nn, 4);
    plain[8] = 0x02;
    plain[9] = 0x00;

    auto cipher = aes128_encrypt_block(plain);
    CHECK(aes128_decrypt_block(cipher) == plain);
    auto dec = decode_kill_frame(cipher.data(), cipher.size());
    CHECK(dec.has_value());
    CHECK(dec->epoch == 123 && dec->nonce == 7 && dec->cmd == 0x02 && dec->ack_flag == 0x00);

    auto ack = encode_kill_ack(123, 7, 0x02, -58, 9.25, 0);
    auto ack_p = aes128_decrypt_block(ack);
    CHECK(ack_p[8] == 0x02 && ack_p[9] == 0xAA);
    CHECK(static_cast<int8_t>(ack_p[10]) == -58);
    CHECK(static_cast<int8_t>(ack_p[11]) == 37);
    CHECK(ack_p[12] == 0);
    CHECK(!decode_kill_frame(ack.data(), ack.size()).has_value());
}

void test_mavlink_uart_fsm_and_ch5_csv() {
    RpiPixhawkUartBridge bridge;
    std::vector<std::vector<uint8_t>> tx_log;
    bridge.fd = 999;
    bridge.fc_armed = true;
    bridge.landed_state = 2;
    bridge.rel_alt_m = 4.5;
    bridge.gps_sats = 10;
    bridge.tx_hook = [&](const std::vector<uint8_t>& pkt) { tx_log.push_back(pkt); };

    bridge.trigger_safe_land_kill();
    bridge.step_safe_kill();
    CHECK(bridge.kill_stage == "HOVER_WAIT");
    CHECK(tx_log.size() == 1);
    auto sum1 = summarize_mavlink_packet(tx_log.back().data(), tx_log.back().size());
    CHECK(sum1.valid && sum1.cmd_id == 176 && std::abs(sum1.param2 - 5.0) < 0.01);

    bridge.kill_started_at = monotonic_sec() - 2.1;
    bridge.step_safe_kill();
    CHECK(bridge.kill_stage == "LAND_SENT");
    auto sum2 = summarize_mavlink_packet(tx_log.back().data(), tx_log.back().size());
    CHECK(sum2.cmd_id == 176 && std::abs(sum2.param2 - 9.0) < 0.01);

    bridge.land_started_at = monotonic_sec() - 0.5;
    bridge.landed_state = 1;
    bridge.step_safe_kill();
    CHECK(bridge.kill_stage == "DISARM_SENT");
    bridge.step_safe_kill();
    auto sum3 = summarize_mavlink_packet(tx_log.back().data(), tx_log.back().size());
    CHECK(sum3.cmd_id == 400 && std::abs(sum3.param1) < 0.01);

    // GPS_RAW_INT (#24) & RC_CHANNELS (#65) decoding
    uint8_t gp24[30]{};
    int32_t lat_i = static_cast<int32_t>(std::llround(21.16139 * 1e7));
    int32_t lon_i = static_cast<int32_t>(std::llround(72.78568 * 1e7));
    std::memcpy(gp24 + 8, &lat_i, 4);
    std::memcpy(gp24 + 12, &lon_i, 4);
    gp24[28] = 3;
    gp24[29] = 12;
    auto pkt24 = pack_mav2(24, gp24, sizeof(gp24), 1, 1, 1);
    bridge.rx_buf.insert(bridge.rx_buf.end(), pkt24.begin(), pkt24.end());
    bridge.inspect_mav_frames();
    CHECK(std::abs(bridge.lat_deg - 21.16139) < 1e-4);
    CHECK(std::abs(bridge.lon_deg - 72.78568) < 1e-4);
    CHECK(bridge.gps_sats == 12);

    uint8_t rc65[41]{};
    for (int i = 0; i < 18; ++i) {
        uint16_t v = (i == 4) ? 1820 : 1500;
        std::memcpy(rc65 + 4 + i * 2, &v, 2);
    }
    auto pkt65 = pack_mav2(65, rc65, sizeof(rc65), 2, 1, 1);
    bridge.rx_buf.insert(bridge.rx_buf.end(), pkt65.begin(), pkt65.end());
    bridge.inspect_mav_frames();
    CHECK(bridge.rc_channels[4] == 1820);

    // CH5 CSV logger hysteresis: >1700 start (200ms hold), >=1625 hold, <1625 pause (1.5s)
    TempDir td("isdc_ch5_csv");
    {
        RpiBmeRcCsvLogger logger(td.path.string(), 5, 2.0);
        bridge.bme_temp_c = 26.5;
        bridge.bme_press_hpa = 912.3;
        bridge.bme_hum_pct = 48.0;

        bridge.rc_channels[4] = 1700;
        CHECK(logger.update(bridge, std::nullopt, "ARMED_OK", -88, 1.0).empty());
        CHECK(!logger.logging_active);

        bridge.rc_channels[4] = 1820;
        CHECK(logger.update(bridge, std::nullopt, "ARMED_OK", -88, 2.0).empty());
        CHECK(logger.update(bridge, std::nullopt, "ARMED_OK", -88, 2.25) == "RPI_BME_LOG_ON_S1");
        CHECK(logger.logging_active);

        std::string body = slurp(logger.csv_path);
        CHECK(body.find("26.50,912.30,48.0") != std::string::npos);

        bridge.rc_channels[4] = 1650;
        logger.update(bridge, std::nullopt, "ARMED_OK", -88, 2.8);
        CHECK(logger.logging_active);

        bridge.rc_channels[4] = 1624;
        CHECK(logger.update(bridge, std::nullopt, "ARMED_OK", -88, 3.0).empty());
        CHECK(logger.logging_active);
        CHECK(logger.update(bridge, std::nullopt, "ARMED_OK", -88, 4.55) == "RPI_BME_LOG_OFF_S1");
        CHECK(!logger.logging_active);
        CHECK(fs::exists(logger.summary_path));
    }

    uint8_t hb_pay[9] = {0, 0, 0, 0, 2, 3, 0, 4, 3};
    auto hb_pkt = pack_mav2(0, hb_pay, sizeof(hb_pay), 1, 1, 1);
    CHECK(has_valid_mavlink_packet(hb_pkt.data(), hb_pkt.size()));
    const uint8_t garbage[] = {0xe6, 0x60, 0x80, 0x00, 0x00, 0x98, 0x78, 0x00};
    CHECK(!has_valid_mavlink_packet(garbage, sizeof(garbage)));

    bridge.fd = -1;
}

void test_usb_esp_json_and_activity_logger() {
    CHECK(!UsbEspKillRxReader::parse_rx_json("{\"kill_switch_state\":\"ARMED_OK\"}").has_value());
    auto parsed = UsbEspKillRxReader::parse_rx_json(
        "{\"role\":\"ISDC_LORA_RX\",\"rf_chip\":\"SX1278\",\"freq_mhz\":433.20,"
        "\"lora_rssi\":-54,\"lora_snr\":8.5,\"kill_switch_state\":\"TRIGGERED\"}");
    CHECK(parsed.has_value());
    CHECK(parsed->state == "TRIGGERED" && parsed->rssi == -54);
    CHECK(std::abs(parsed->freq_mhz - 433.2) < 0.01);

    TempDir td("isdc_act_log");
    RpiActivityLogger act(td.path.string(), 0.1);
    CHECK(!act.log_if_connected("camera", "CAMERA", "INTERNAL", "CAMERA", "CAM_OPENED", "skip"));
    CHECK(!act.log_throttled("cam_stats", 1.0, "CAMERA", "TX", "CAMERA", "CAM_STREAM_STATS", "skip", "camera"));
    CHECK(act.jsonl_path().empty());

    act.set_feature_connected("lora_spi0", true, "SX1278@433.2");
    LogOptions opt;
    opt.lora_rf_chip = "SX1278@433.2";
    opt.lora_freq_mhz = 433.2;
    opt.lora_rssi_dbm = -52;
    opt.lora_snr_db = 9.5;
    opt.kill_state = "TRIGGERED";
    opt.command = "KILL_TRIGGER";
    opt.details_json = "{\"raw\":\"</script><test>\"}";
    act.log("LORA", "RX", "LORA_SPI0", "LORA_RX_FRAME", "Received KILL_TRIGGER", opt);
    act.close();

    CHECK(fs::exists(act.jsonl_path()));
    CHECK(fs::exists(act.csv_path()));
    CHECK(fs::exists(act.html_path()));
    std::string jtxt = slurp(act.jsonl_path());
    std::string ctxt = slurp(act.csv_path());
    std::string htxt = slurp(act.html_path());
    CHECK(jtxt.find("\"event\":\"LORA_RX_FRAME\"") != std::string::npos);
    CHECK(ctxt.find("LORA_RX_FRAME") != std::string::npos);
    CHECK(htxt.find("LORA_RX_FRAME") != std::string::npos);
    CHECK(htxt.find("</script><test>") == std::string::npos);
}

class FakeRadio : public IRadioDriver {
public:
    explicit FakeRadio(const std::vector<uint8_t>& pkt) : pkt_(pkt) {}
    std::string name() const override { return "SX1278@433.2(CE0/RST=GPIO24)"; }
    double freq_mhz() const override { return 433.2; }
    std::optional<RxPacket> poll_rx() override {
        if (calls_++ == 0) return RxPacket{pkt_, -48, 8.75};
        return std::nullopt;
    }
    void send_tx(const uint8_t* data, size_t len) override {
        tx_frames.emplace_back(data, data + len);
    }
    bool ensure_rx_healthy() override { return true; }
    uint8_t read_reg(uint8_t) override { return 0x12; }
    void close() override {}
    std::vector<std::vector<uint8_t>> tx_frames;
private:
    std::vector<uint8_t> pkt_;
    int calls_ = 0;
};

void test_kill_monitor_lora_udp_and_link_loss() {
    TempDir td("isdc_mon_test");
    ::setenv("LORA_DISABLE_SPI", "1", 1);
    auto act = std::make_shared<RpiActivityLogger>(td.path.string(), 60.0);

    std::array<uint8_t, 16> plain{};
    uint32_t ep = 9, nn = 1;
    std::memcpy(plain.data(), &ep, 4);
    std::memcpy(plain.data() + 4, &nn, 4);
    plain[8] = 0x02;
    auto cipher = aes128_encrypt_block(plain);

    RpiKillMonitor mon("", td.path.string(), 5, act);
    auto fake = std::make_unique<FakeRadio>(std::vector<uint8_t>(cipher.begin(), cipher.end()));
    auto* fake_ptr = fake.get();
    mon.set_radio_for_test(std::move(fake));
    mon.fc_uart.fd = 999;
    mon.fc_uart.port_label = "/dev/ttyAMA0";
    mon.fc_uart.tx_hook = [](const std::vector<uint8_t>&) {};

    int gs = ::socket(AF_INET, SOCK_DGRAM, 0);
    auto [killed, alert] = mon.poll(gs, {}, 14550);
    CHECK(killed && !alert.empty());
    CHECK(fake_ptr->tx_frames.size() == 1);
    mon.fc_uart.kill_started_at -= 2.5;
    mon.fc_uart.step_safe_kill();

    // Link loss >2.5s clears TRIGGERED -> UNKNOWN and resets FSM
    mon.last_rx_at = monotonic_sec() - 3.0;
    auto [killed2, _] = mon.poll(gs, {}, 14550);
    CHECK(!killed2);
    CHECK(mon.state == "UNKNOWN");
    CHECK(mon.fc_uart.kill_stage == "IDLE");

    // UDP :14555 query cannot spoof KILL, responds LORA_RF_ONLY and logs RX/TX
    uint16_t uport = 0;
    CHECK(mon.bind_udp_for_test(0, uport));
    int sender = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(uport);
    inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);
    const char* q = "{\"kill_switch_state\":\"KILL_TRIGGERED\"}";
    ::sendto(sender, q, std::strlen(q), 0, reinterpret_cast<sockaddr*>(&dst), sizeof(dst));
    ::usleep(10000);
    mon.poll(gs, {}, 14550);
    CHECK(mon.state == "UNKNOWN");
    char rbuf[1024]{};
    ssize_t rn = ::recv(sender, rbuf, sizeof(rbuf) - 1, MSG_DONTWAIT);
    CHECK(rn > 0 && std::string(rbuf, static_cast<size_t>(rn)).find("LORA_RF_ONLY") != std::string::npos);

    ::close(sender);
    ::close(gs);
    mon.fc_uart.fd = -1;
    mon.stop();

    std::string jtxt = slurp(act->jsonl_path());
    CHECK(jtxt.find("LORA_RX_FRAME") != std::string::npos);
    CHECK(jtxt.find("LORA_TX_ACK") != std::string::npos);
    CHECK(jtxt.find("CMD_KILL_FSM_TX") != std::string::npos);
    CHECK(jtxt.find("UDP_14555_QUERY_RX") != std::string::npos);
    CHECK(jtxt.find("UDP_14555_ACK_TX") != std::string::npos);
    CHECK(jtxt.find("LORA_LINK_LOST") != std::string::npos);
    CHECK(jtxt.find("\"category\":\"CAMERA\"") == std::string::npos);
    ::unsetenv("LORA_DISABLE_SPI");
}

void test_camera_helpers_chunking_and_avi() {
    CHECK(sysfs_v4l2_ok("video0", "USB Camera: USB camera", "0"));
    CHECK(!sysfs_v4l2_ok("video1", "USB Camera: USB camera", "1"));
    CHECK(!sysfs_v4l2_ok("video19", "rpi-hevc-dec", "0"));
    CHECK(!sysfs_v4l2_ok("video20", "pispbe-input", "0"));

    const char* sample =
        "ioctl: VIDIOC_ENUM_FMT\n"
        "  [0]: 'MJPG' (Motion-JPEG, compressed)\n"
        "    Size: Discrete 1280x720\n"
        "      Interval: Discrete 0.033s (30.000 fps)\n"
        "      Interval: Discrete 0.067s (15.000 fps)\n"
        "    Size: Discrete 640x480\n"
        "      Interval: Discrete 0.033s (30.000 fps)\n";
    auto [has_mjpg, modes] = parse_v4l2_formats_ext(sample);
    CHECK(has_mjpg && modes.size() == 2);
    CHECK(modes[0].width == 640 && modes[1].width == 1280);
    auto [w, h, fps] = select_best_mode(modes, 1280, 720, 15.0);
    CHECK(w == 1280 && h == 720 && std::abs(fps - 15.0) < 0.1);

    std::vector<CameraDescriptor> cams = {{"uvc", "/dev/video0", "HZ Cam", true, modes}};
    auto sel = resolve_camera_selection("auto", cams, 0);
    CHECK(sel.has_value() && sel->device == "/dev/video0");
    CHECK(!resolve_camera_selection("auto", cams, 1).has_value());

    PeerRegistry reg(12.0);
    CHECK(!reg.touch("169.254.44.137", 100.0));
    reg.touch("10.32.108.18", 100.0);
    reg.touch("10.204.84.18", 80.0);
    auto act_peers = reg.active(105.0);
    CHECK(act_peers.size() == 1 && act_peers[0] == "10.32.108.18");

    std::vector<uint8_t> big(3000, 'A');
    auto chunks = build_isdc_chunks(big.data(), big.size(), 42, 1280);
    CHECK(chunks.size() == 3);
    for (const auto& c : chunks) CHECK(c.size() >= 12 && std::memcmp(c.data(), "ISDC", 4) == 0);

    auto bcasts = local_ipv4_bcasts();
    for (const auto& ip : bcasts) {
        CHECK(ip != "0.0.0.0" && ip != "127.255.255.255");
    }

    TempDir td("isdc_avi_test");
    ::setenv("PATH", "", 1);
    RpiAutoVideoRecorder rec(td.path.string(), 600.0, 1, 15.0);
    const uint8_t fake_jpg[] = {0xFF, 0xD8, 0xFF, 0xE0, 'T', 'E', 'S', 'T', 0xFF, 0xD9};
    rec.write_frame(fake_jpg, sizeof(fake_jpg), 640, 480, 15.0, 10.0);
    std::string avi_p = rec.current_path;
    rec.close();
    CHECK(!avi_p.empty() && fs::exists(avi_p));
    std::string raw_avi = slurp(avi_p);
    CHECK(raw_avi.rfind("RIFF", 0) == 0);
    CHECK(raw_avi.find("MJPG") != std::string::npos);
    CHECK(raw_avi.find("idx1") != std::string::npos);
}

void test_mavlink_stream_req_and_rc_diagnostics() {
    TempDir td("isdc_stream_req");
    auto act = std::make_shared<RpiActivityLogger>(td.path.string(), 60.0);
    RpiPixhawkUartBridge bridge;
    bridge.activity_logger = act.get();
    bridge.fc_sys_id = 1;
    std::vector<std::vector<uint8_t>> tx_log;
    bridge.tx_hook = [&](const std::vector<uint8_t>& pkt) { tx_log.push_back(pkt); };

    bridge.poll_forward_to_gcs(-1, {}, 14550);
    CHECK(tx_log.size() == 4);
    for (const auto& pkt : tx_log) {
        auto sum = summarize_mavlink_packet(pkt.data(), pkt.size());
        CHECK(sum.valid && sum.msg_id == 66);
    }

    bridge.fd = 999;
    bridge.rel_alt_m = 123.45;
    uint8_t hb_pay[9] = {0, 0, 0, 0, 2, 3, 128, 4, 3};
    auto hb_pkt = pack_mav2(0, hb_pay, sizeof(hb_pay), 1, 1, 1);
    bridge.rx_buf.insert(bridge.rx_buf.end(), hb_pkt.begin(), hb_pkt.end());

    // Verify GPS_RAW_INT (#24) + GLOBAL_POSITION_INT (#33) + Flight_Log CSV lat/lon
    uint8_t gp24[30]{};
    int32_t lat_i = static_cast<int32_t>(std::llround(21.16139 * 1e7));
    int32_t lon_i = static_cast<int32_t>(std::llround(72.78568 * 1e7));
    std::memcpy(gp24 + 8, &lat_i, 4);
    std::memcpy(gp24 + 12, &lon_i, 4);
    gp24[28] = 3;
    gp24[29] = 11;
    auto p24 = pack_mav2(24, gp24, sizeof(gp24), 2, 1, 1);
    bridge.rx_buf.insert(bridge.rx_buf.end(), p24.begin(), p24.end());

    uint8_t gp33[28]{};
    int32_t lat_33 = static_cast<int32_t>(std::llround(21.16200 * 1e7));
    int32_t lon_33 = static_cast<int32_t>(std::llround(72.78600 * 1e7));
    std::memcpy(gp33 + 4, &lat_33, 4);
    std::memcpy(gp33 + 8, &lon_33, 4);
    auto p33 = pack_mav2(33, gp33, sizeof(gp33), 3, 1, 1);
    bridge.rx_buf.insert(bridge.rx_buf.end(), p33.begin(), p33.end());

    auto push_rc = [&](uint16_t ch5) {
        uint8_t rc65[41]{};
        for (int i = 0; i < 18; ++i) {
            uint16_t v = (i == 4) ? ch5 : 1500;
            std::memcpy(rc65 + 4 + i * 2, &v, 2);
        }
        auto p65 = pack_mav2(65, rc65, sizeof(rc65), 4, 1, 1);
        bridge.rx_buf.insert(bridge.rx_buf.end(), p65.begin(), p65.end());
        bridge.inspect_mav_frames();
    };
    push_rc(1500);
    push_rc(1820);
    CHECK(std::abs(bridge.lat_deg - 21.16200) < 1e-4);
    CHECK(std::abs(bridge.lon_deg - 72.78600) < 1e-4);
    bridge.fd = -1;

    RpiBmeRcCsvLogger gps_csv(td.path.string(), 5, 2.0);
    gps_csv.update(bridge, std::nullopt, "NORMAL", -98, 10.0);
    gps_csv.update(bridge, std::nullopt, "NORMAL", -98, 10.3);
    gps_csv.update(bridge, std::nullopt, "KILLING_INITIATED", -58, 11.0);
    gps_csv.close();
    std::string csv_body = slurp(gps_csv.csv_path);
    CHECK(csv_body.find("21.1620000,72.7860000,NORMAL") != std::string::npos);
    CHECK(csv_body.find("21.1620000,72.7860000,KILLING_INITIATED") != std::string::npos);
    std::string sum_body = slurp(gps_csv.summary_path);
    CHECK(sum_body.find("Kill Events   : 1") != std::string::npos);

    act->close();

    std::string jtxt = slurp(act->jsonl_path());
    CHECK(jtxt.find("FC_STREAM_REQ_TX") != std::string::npos);
    CHECK(jtxt.find("FC_GPS_DETECTED") != std::string::npos);
    CHECK(jtxt.find("FC_GPS_FIX") != std::string::npos);
    CHECK(jtxt.find("alt=123.45m") != std::string::npos);
    CHECK(jtxt.find("FC_RC_DETECTED") != std::string::npos);
    CHECK(jtxt.find("LOG_OFF(<1625)") != std::string::npos);
    CHECK(jtxt.find("LOG_ON(>1700)") != std::string::npos);
}

void test_usb_lora_unknown_flood_throttling() {
    TempDir td("isdc_usb_throttle");
    ::setenv("LORA_DISABLE_SPI", "1", 1);
    auto act = std::make_shared<RpiActivityLogger>(td.path.string(), 60.0);
    RpiKillMonitor mon("", td.path.string(), 5, act);

    int step = 0;
    mon.set_usb_poll_hook_for_test([&](double) -> std::vector<UsbRxMessage> {
        ++step;
        UsbRxMessage m;
        m.rf_chip = "SX1278";
        m.freq_mhz = 433.20;
        m.port = "/dev/ttyUSB0";
        m.reg42 = "0x12";
        if (step == 1) {
            std::vector<UsbRxMessage> batch(5, m);
            for (auto& x : batch) { x.state = "UNKNOWN"; x.rssi = -127; x.snr = -20.0; }
            return batch;
        }
        if (step == 2) {
            // Includes 6 dBm RSSI jitter (-104 -> -98) which must remain throttled
            std::vector<UsbRxMessage> batch(3, m);
            batch[0].state = "ARMED_OK"; batch[0].rssi = -104; batch[0].snr = 9.5;
            batch[1].state = "ARMED_OK"; batch[1].rssi = -98; batch[1].snr = 9.2;
            batch[2].state = "ARMED_OK"; batch[2].rssi = -104; batch[2].snr = 9.5;
            return batch;
        }
        if (step == 3) {
            m.state = "TRIGGERED"; m.rssi = -58; m.snr = 9.5;
            return {m};
        }
        m.state = "UNKNOWN"; m.rssi = -127; m.snr = -20.0;
        return {m};
    });

    for (int i = 0; i < 4; ++i) mon.poll(-1, {}, 14550);
    mon.stop();

    std::string jtxt = slurp(act->jsonl_path());
    size_t rx_count = 0;
    size_t pos = 0;
    while ((pos = jtxt.find("\"event\":\"LORA_USB_RX\"", pos)) != std::string::npos) {
        ++rx_count;
        pos += 10;
    }
    CHECK(rx_count == 4);
    CHECK(jtxt.find("\"kill_state\":\"NORMAL\"") != std::string::npos);
    CHECK(jtxt.find("\"kill_state\":\"KILLING_INITIATED\"") != std::string::npos);
    CHECK(jtxt.find("\"spotter_kill_opted\":false") != std::string::npos);
    CHECK(jtxt.find("\"spotter_kill_opted\":true") != std::string::npos);
    CHECK(jtxt.find("ARMED_OK") == std::string::npos);
    CHECK(jtxt.find("\"suppressed_repeats\":4") != std::string::npos);
    CHECK(jtxt.find("\"suppressed_repeats\":2") != std::string::npos);
    CHECK(jtxt.find("\"event\":\"LORA_LINK_LOST\"") != std::string::npos);
    ::unsetenv("LORA_DISABLE_SPI");
}

}  // namespace

int main() {
    test_aes128_kill_roundtrip();
    test_mavlink_uart_fsm_and_ch5_csv();
    test_usb_esp_json_and_activity_logger();
    test_kill_monitor_lora_udp_and_link_loss();
    test_camera_helpers_chunking_and_avi();
    test_mavlink_stream_req_and_rc_diagnostics();
    test_usb_lora_unknown_flood_throttling();
    std::puts("[PASS] All C++ rpi_companion tests passed.");
    return 0;
}
