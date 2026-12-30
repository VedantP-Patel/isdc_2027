#pragma once

#include <string>
#include <vector>

namespace isdc_tools {

struct RpiCache {
    std::string host_ip;
    std::string user;
};

struct RpiCandidate {
    std::string ip;
    bool rdp = false;
    bool ssh = false;
    bool is_pi = false;
    std::string mac;
};

struct ScanResult {
    std::vector<std::string> ifaces;
    std::vector<RpiCandidate> candidates;
};

std::string default_cache_path();
RpiCache read_rpi_cache(const std::string& path = "");
bool write_rpi_cache(const std::string& ip, const std::string& user, const std::string& path = "");
bool test_tcp_port(const std::string& host, int port, int timeout_ms = 180);
ScanResult scan_rpi_candidates();
std::string find_in_path(const std::string& bin);
int run_exec(const std::vector<std::string>& argv, const std::string& stdin_data = "", bool quiet = false);

}  // namespace isdc_tools
