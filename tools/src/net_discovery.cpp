#include "net_discovery.hpp"

#include <arpa/inet.h>
#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <ifaddrs.h>
#include <map>
#include <mutex>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <regex>
#include <set>
#include <sstream>
#include <sys/socket.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

namespace fs = std::filesystem;

namespace isdc_tools {

namespace {

const char* kPiOuis[] = {"B8-27-EB", "DC-A6-32", "E4-5F-01", "2C-CF-67", "D8-3A-DD", "88-A2-9E"};

bool is_virtual_iface(const std::string& name) {
    static const std::regex re(
        R"(^(lo|docker\d*|veth.*|br-.*|virbr.*|vmnet.*|vboxnet.*|lxc.*|lxd.*|podman.*|zt.*|tailscale\d*|wg\d*|tun\d*|tap\d*)$)");
    return std::regex_match(name, re);
}

double steady_ms() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string json_get_str(const std::string& body, const std::string& key) {
    size_t k = body.find("\"" + key + "\"");
    if (k == std::string::npos) return "";
    size_t c = body.find(':', k);
    if (c == std::string::npos) return "";
    size_t q1 = body.find('"', c + 1);
    if (q1 == std::string::npos) return "";
    size_t q2 = body.find('"', q1 + 1);
    if (q2 == std::string::npos) return "";
    return body.substr(q1 + 1, q2 - q1 - 1);
}

struct NeighborInfo {
    std::map<std::string, std::string> pi_macs;
    std::vector<std::string> link_locals;
};

NeighborInfo get_pi_neighbors() {
    NeighborInfo info;
    std::set<std::string> seen_ll;

    auto record = [&](const std::string& ip, const std::string& mac, const std::string& state) {
        if (ip.empty() || mac.empty() || mac == "00:00:00:00:00:00" || mac == "<incomplete>") return;
        std::string st_u = state;
        for (char& c : st_u) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        if (st_u == "FAILED" || st_u == "INCOMPLETE") return;
        std::string norm = mac;
        for (char& c : norm) {
            if (c == ':') c = '-';
            else c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        }
        for (const char* oui : kPiOuis) {
            if (norm.rfind(oui, 0) == 0) {
                info.pi_macs[ip] = norm;
                break;
            }
        }
        if (ip.rfind("169.254.", 0) == 0 && seen_ll.insert(ip).second) {
            info.link_locals.push_back(ip);
        }
    };

    std::string ip_bin = find_in_path("ip");
    if (!ip_bin.empty()) {
        std::string cmd = ip_bin + " -4 neigh show 2>/dev/null";
        if (FILE* pp = ::popen(cmd.c_str(), "r")) {
            char buf[512];
            while (std::fgets(buf, sizeof(buf), pp)) {
                std::istringstream iss(buf);
                std::vector<std::string> parts;
                std::string tok;
                while (iss >> tok) parts.push_back(tok);
                if (parts.empty()) continue;
                std::string ip = parts[0], st = parts.back(), mac;
                for (size_t i = 0; i + 1 < parts.size(); ++i) {
                    if (parts[i] == "lladdr") { mac = parts[i + 1]; break; }
                }
                record(ip, mac, st);
            }
            ::pclose(pp);
        }
    }

    std::ifstream arp("/proc/net/arp");
    if (arp.is_open()) {
        std::string line;
        std::getline(arp, line);
        while (std::getline(arp, line)) {
            std::istringstream iss(line);
            std::string ip, hw, flags, mac;
            if (iss >> ip >> hw >> flags >> mac) {
                if (flags != "0x0") record(ip, mac, "REACHABLE");
            }
        }
    }
    return info;
}

struct SubnetsInfo {
    std::vector<std::string> subnets;
    std::vector<std::string> iface_desc;
    std::set<std::string> local_ips;
};

SubnetsInfo get_active_subnets() {
    SubnetsInfo out;
    std::set<std::string> seen_sub;
    ifaddrs* ifap = nullptr;
    if (::getifaddrs(&ifap) != 0 || !ifap) return out;

    for (ifaddrs* ifa = ifap; ifa != nullptr; ifa = ifa->ifa_next) {
        if (!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET) continue;
        if (!(ifa->ifa_flags & IFF_UP)) continue;
        std::string ifname = ifa->ifa_name ? ifa->ifa_name : "";
        auto* sin = reinterpret_cast<sockaddr_in*>(ifa->ifa_addr);
        char ip_buf[INET_ADDRSTRLEN]{};
        if (!inet_ntop(AF_INET, &sin->sin_addr, ip_buf, sizeof(ip_buf))) continue;
        std::string ip_str(ip_buf);
        out.local_ips.insert(ip_str);
        if (ip_str.rfind("127.", 0) == 0 || is_virtual_iface(ifname)) continue;

        int prefix_len = 24;
        if (ifa->ifa_netmask && ifa->ifa_netmask->sa_family == AF_INET) {
            uint32_t mask = ntohl(reinterpret_cast<sockaddr_in*>(ifa->ifa_netmask)->sin_addr.s_addr);
            prefix_len = __builtin_popcount(mask);
        }
        out.iface_desc.push_back(ifname + ": " + ip_str + "/" + std::to_string(prefix_len));
        if (ip_str.rfind("169.254.", 0) == 0) continue;
        size_t last_dot = ip_str.rfind('.');
        if (last_dot != std::string::npos) {
            std::string prefix = ip_str.substr(0, last_dot);
            if (seen_sub.insert(prefix).second) out.subnets.push_back(prefix);
        }
    }
    ::freeifaddrs(ifap);
    return out;
}

std::vector<std::string> resolve_mdns(const std::vector<std::string>& names) {
    std::vector<std::string> found;
    std::mutex mtx;
    std::string avahi = find_in_path("avahi-resolve");
    std::vector<std::thread> threads;

    for (const auto& name : names) {
        threads.emplace_back([&, name]() {
            std::string ip_val;
            if (!avahi.empty()) {
                std::string cmd = avahi + " -4 -n " + name + " 2>/dev/null";
                if (FILE* pp = ::popen(cmd.c_str(), "r")) {
                    char buf[256]{};
                    if (std::fgets(buf, sizeof(buf), pp)) {
                        std::istringstream iss(buf);
                        std::string a, b;
                        if (iss >> a >> b) ip_val = b;
                    }
                    ::pclose(pp);
                }
            }
            if (ip_val.empty()) {
                addrinfo hints{};
                hints.ai_family = AF_INET;
                hints.ai_socktype = SOCK_STREAM;
                addrinfo* res = nullptr;
                if (::getaddrinfo(name.c_str(), nullptr, &hints, &res) == 0 && res) {
                    char buf[INET_ADDRSTRLEN]{};
                    auto* sin = reinterpret_cast<sockaddr_in*>(res->ai_addr);
                    if (inet_ntop(AF_INET, &sin->sin_addr, buf, sizeof(buf))) ip_val = buf;
                    ::freeaddrinfo(res);
                }
            }
            if (!ip_val.empty()) {
                std::lock_guard<std::mutex> lk(mtx);
                if (std::find(found.begin(), found.end(), ip_val) == found.end()) found.push_back(ip_val);
            }
        });
    }
    for (auto& t : threads) t.join();
    return found;
}

std::map<std::string, std::set<int>> scan_targets(const std::vector<std::string>& targets,
                                                  const std::vector<int>& ports,
                                                  int timeout_ms = 400,
                                                  size_t batch_size = 256) {
    std::map<std::string, std::set<int>> open_ports;
    struct Probe { int fd; std::string ip; int port; };
    std::vector<std::pair<std::string, int>> pairs;
    pairs.reserve(targets.size() * ports.size());
    for (const auto& ip : targets) {
        for (int p : ports) pairs.emplace_back(ip, p);
    }

    for (size_t start = 0; start < pairs.size(); start += batch_size) {
        size_t end = std::min(pairs.size(), start + batch_size);
        std::vector<Probe> pending;
        for (size_t i = start; i < end; ++i) {
            const auto& [ip, port] = pairs[i];
            int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
            if (fd < 0) continue;
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_port = htons(static_cast<uint16_t>(port));
            if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
                ::close(fd);
                continue;
            }
            int rc = ::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
            if (rc == 0) {
                open_ports[ip].insert(port);
                ::close(fd);
            } else if (errno == EINPROGRESS || errno == EWOULDBLOCK || errno == EALREADY) {
                pending.push_back({fd, ip, port});
            } else {
                ::close(fd);
            }
        }

        double deadline = steady_ms() + timeout_ms;
        while (!pending.empty()) {
            double rem = deadline - steady_ms();
            if (rem <= 0.0) break;
            std::vector<pollfd> pfds;
            pfds.reserve(pending.size());
            for (const auto& pr : pending) pfds.push_back({pr.fd, POLLOUT, 0});
            int prc = ::poll(pfds.data(), static_cast<nfds_t>(pfds.size()), static_cast<int>(rem));
            if (prc <= 0) break;
            std::vector<Probe> next_pending;
            for (size_t i = 0; i < pending.size(); ++i) {
                if (pfds[i].revents != 0) {
                    int so_err = 0;
                    socklen_t slen = sizeof(so_err);
                    if (::getsockopt(pending[i].fd, SOL_SOCKET, SO_ERROR, &so_err, &slen) == 0 && so_err == 0) {
                        open_ports[pending[i].ip].insert(pending[i].port);
                    }
                    ::close(pending[i].fd);
                } else {
                    next_pending.push_back(pending[i]);
                }
            }
            pending = std::move(next_pending);
        }
        for (const auto& pr : pending) ::close(pr.fd);
    }
    return open_ports;
}

}  // namespace

std::string default_cache_path() {
    const char* home = std::getenv("HOME");
    return std::string(home ? home : "/tmp") + "/.isdc_rpi5_display.json";
}

RpiCache read_rpi_cache(const std::string& path) {
    std::string p = path.empty() ? default_cache_path() : path;
    std::ifstream ifs(p);
    if (!ifs.is_open()) return {};
    std::ostringstream ss;
    ss << ifs.rdbuf();
    std::string body = ss.str();
    return {json_get_str(body, "host_ip"), json_get_str(body, "user")};
}

bool write_rpi_cache(const std::string& ip, const std::string& user, const std::string& path) {
    std::string p = path.empty() ? default_cache_path() : path;
    std::ofstream ofs(p, std::ios::trunc);
    if (!ofs.is_open()) return false;
    ofs << "{\n  \"host_ip\": \"" << ip << "\",\n  \"user\": \"" << user << "\"\n}\n";
    return ofs.good();
}

bool test_tcp_port(const std::string& host, int port, int timeout_ms) {
    if (host.empty()) return false;
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* res = nullptr;
    std::string port_s = std::to_string(port);
    if (::getaddrinfo(host.c_str(), port_s.c_str(), &hints, &res) != 0 || !res) return false;

    bool ok = false;
    int ms = std::max(50, timeout_ms);
    for (addrinfo* rp = res; rp != nullptr; rp = rp->ai_next) {
        int fd = ::socket(rp->ai_family, rp->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, rp->ai_protocol);
        if (fd < 0) continue;
        int rc = ::connect(fd, rp->ai_addr, rp->ai_addrlen);
        if (rc == 0) {
            ok = true;
        } else if (errno == EINPROGRESS) {
            pollfd pfd{fd, POLLOUT, 0};
            if (::poll(&pfd, 1, ms) > 0 && (pfd.revents & POLLOUT)) {
                int err = 0;
                socklen_t elen = sizeof(err);
                if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &elen) == 0 && err == 0) ok = true;
            }
        }
        ::close(fd);
        if (ok) break;
    }
    ::freeaddrinfo(res);
    return ok;
}

ScanResult scan_rpi_candidates() {
    auto neigh = get_pi_neighbors();
    auto subs = get_active_subnets();

    std::vector<std::string> ips;
    std::set<std::string> seen;
    auto add_ip = [&](const std::string& ip) {
        if (!ip.empty() && subs.local_ips.find(ip) == subs.local_ips.end() && seen.insert(ip).second) {
            ips.push_back(ip);
        }
    };

    add_ip("10.55.0.1");
    add_ip("192.168.7.2");
    for (const auto& kv : neigh.pi_macs) add_ip(kv.first);
    for (const auto& ll : neigh.link_locals) add_ip(ll);
    for (const auto& mip : resolve_mdns({"raspberrypi.local", "rpi5.local"})) add_ip(mip);
    for (const auto& sub : subs.subnets) {
        for (int i = 1; i <= 254; ++i) add_ip(sub + "." + std::to_string(i));
    }

    auto open_map = scan_targets(ips, {3389, 22}, 400);
    auto neigh_after = get_pi_neighbors();
    for (const auto& kv : neigh_after.pi_macs) neigh.pi_macs[kv.first] = kv.second;

    ScanResult res;
    res.ifaces = std::move(subs.iface_desc);
    for (const auto& [ip, pset] : open_map) {
        auto mit = neigh.pi_macs.find(ip);
        std::string mac = (mit != neigh.pi_macs.end()) ? mit->second : "";
        res.candidates.push_back({ip, pset.count(3389) > 0, pset.count(22) > 0, !mac.empty(), mac});
    }

    auto ip_tuple = [](const std::string& ip) -> std::array<int, 4> {
        std::array<int, 4> arr{999, 999, 999, 999};
        std::sscanf(ip.c_str(), "%d.%d.%d.%d", &arr[0], &arr[1], &arr[2], &arr[3]);
        return arr;
    };
    std::sort(res.candidates.begin(), res.candidates.end(), [&](const RpiCandidate& a, const RpiCandidate& b) {
        if (a.is_pi != b.is_pi) return a.is_pi > b.is_pi;
        if (a.rdp != b.rdp) return a.rdp > b.rdp;
        if (a.ssh != b.ssh) return a.ssh > b.ssh;
        return ip_tuple(a.ip) < ip_tuple(b.ip);
    });
    return res;
}

std::string find_in_path(const std::string& bin) {
    const char* path_env = std::getenv("PATH");
    if (!path_env) return "";
    std::stringstream ss(path_env);
    std::string dir;
    std::error_code ec;
    while (std::getline(ss, dir, ':')) {
        if (dir.empty()) continue;
        fs::path p = fs::path(dir) / bin;
        if (fs::exists(p, ec) && ::access(p.c_str(), X_OK) == 0) return p.string();
    }
    return "";
}

int run_exec(const std::vector<std::string>& argv, const std::string& stdin_data, bool quiet) {
    if (argv.empty()) return 127;
    int pipefd[2]{-1, -1};
    bool use_pipe = !stdin_data.empty();
    if (use_pipe && ::pipe(pipefd) != 0) return 127;

    pid_t pid = ::fork();
    if (pid == 0) {
        if (use_pipe) {
            ::close(pipefd[1]);
            ::dup2(pipefd[0], STDIN_FILENO);
            ::close(pipefd[0]);
        }
        if (quiet) {
            int dn = ::open("/dev/null", O_WRONLY);
            if (dn >= 0) { ::dup2(dn, STDOUT_FILENO); ::dup2(dn, STDERR_FILENO); ::close(dn); }
        }
        std::vector<char*> c_args;
        for (const auto& a : argv) c_args.push_back(const_cast<char*>(a.c_str()));
        c_args.push_back(nullptr);
        ::execvp(argv[0].c_str(), c_args.data());
        _exit(127);
    }
    if (use_pipe) {
        ::close(pipefd[0]);
        if (pid > 0) {
            ssize_t wr = ::write(pipefd[1], stdin_data.data(), stdin_data.size());
            (void)wr;
        }
        ::close(pipefd[1]);
    }
    if (pid < 0) return 127;
    int st = 0;
    ::waitpid(pid, &st, 0);
    return WIFEXITED(st) ? WEXITSTATUS(st) : 128;
}

}  // namespace isdc_tools
