#include "net_discovery.hpp"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

namespace fs = std::filesystem;

namespace isdc_tools {
namespace {

constexpr const char* kRdpLogPath = "/tmp/isdc_rpi5_rdp.log";

std::string prompt_line(const std::string& msg) {
    std::cout << msg << std::flush;
    std::string line;
    std::getline(std::cin, line);
    return line;
}

std::string prompt_password(const std::string& msg) {
    std::cerr << msg << std::flush;
    termios old_t{}, new_t{};
    bool changed = (tcgetattr(STDIN_FILENO, &old_t) == 0);
    if (changed) {
        new_t = old_t;
        new_t.c_lflag &= ~static_cast<tcflag_t>(ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &new_t);
    }
    std::string pass;
    std::getline(std::cin, pass);
    if (changed) tcsetattr(STDIN_FILENO, TCSANOW, &old_t);
    std::cerr << "\n";
    return pass;
}

std::string popen_read(const std::string& cmd) {
    std::string out;
    if (FILE* pp = ::popen(cmd.c_str(), "r")) {
        char buf[512];
        while (std::fgets(buf, sizeof(buf), pp)) out += buf;
        ::pclose(pp);
    }
    return out;
}

std::string get_or_prompt_rdp_password(const std::string& ip, const std::string& usr) {
    std::string secret_tool = find_in_path("secret-tool");
    if (!secret_tool.empty()) {
        std::string saved = popen_read("secret-tool lookup service isdc-rpi5-display host '" + ip + "' user '" + usr + "' 2>/dev/null");
        while (!saved.empty() && (saved.back() == '\n' || saved.back() == '\r')) saved.pop_back();
        if (!saved.empty()) return saved;
    }

    if (::isatty(STDIN_FILENO)) {
        std::string pw = prompt_password("Enter '" + usr + "' password for " + ip + " (hidden; press Enter to use xrdp login screen): ");
        if (!pw.empty() && !secret_tool.empty()) {
            std::string ans = prompt_line("Save '" + usr + "' password in Linux Keyring for 1-click auto-login on " + ip + "? [Y/n] ");
            if (ans.empty() || std::tolower(static_cast<unsigned char>(ans[0])) != 'n') {
                run_exec({secret_tool, "store", "--label=ISDC RPi 5 Desktop (" + usr + "@" + ip + ")",
                          "service", "isdc-rpi5-display", "host", ip, "user", usr}, pw, true);
            }
        }
        return pw;
    }
    return "";
}

bool install_rdp_client_prompt() {
    std::puts("[WARN] No Linux RDP client found (checked: xfreerdp3, sdl-freerdp3, xfreerdp, remmina, krdc, rdesktop, wlfreerdp3, wlfreerdp, gnome-connections).");
    if (!::isatty(STDIN_FILENO)) return false;
    std::string ans = prompt_line("Auto-install FreeRDP client now so RPi 5 Desktop can open? [Y/n] ");
    if (!ans.empty() && std::tolower(static_cast<unsigned char>(ans[0])) == 'n') return false;
    if (!find_in_path("apt-get").empty()) {
        if (run_exec({"sudo", "apt-get", "update"}) == 0 &&
            (run_exec({"sudo", "apt-get", "install", "-y", "freerdp3-x11"}) == 0 ||
             run_exec({"sudo", "apt-get", "install", "-y", "freerdp2-x11"}) == 0)) return true;
    } else if (!find_in_path("dnf").empty()) {
        return run_exec({"sudo", "dnf", "install", "-y", "freerdp"}) == 0;
    } else if (!find_in_path("pacman").empty()) {
        return run_exec({"sudo", "pacman", "-S", "--needed", "--noconfirm", "freerdp"}) == 0;
    } else if (!find_in_path("zypper").empty()) {
        return run_exec({"sudo", "zypper", "install", "-y", "freerdp"}) == 0;
    }
    return false;
}

int open_ssh_session(const std::string& ip, const std::string& usr) {
    return run_exec({"ssh", "-o", "StrictHostKeyChecking=accept-new", usr + "@" + ip});
}

int launch_rdp_window(const std::string& ip, const std::string& usr) {
    const char* disp = std::getenv("DISPLAY");
    const char* wdisp = std::getenv("WAYLAND_DISPLAY");
    if ((!disp || !*disp) && (!wdisp || !*wdisp)) {
        std::puts("[WARN] No graphical display detected ($DISPLAY / $WAYLAND_DISPLAY unset); cannot open RDP GUI window.");
        if (::isatty(STDIN_FILENO)) {
            std::string ans = prompt_line("Open SSH session to " + usr + "@" + ip + " instead? [Y/n] ");
            if (ans.empty() || std::tolower(static_cast<unsigned char>(ans[0])) != 'n') {
                return open_ssh_session(ip, usr);
            }
        }
        return 1;
    }

    std::vector<std::string> cands;
    if (disp && *disp) {
        cands = {"xfreerdp3", "sdl-freerdp3", "xfreerdp", "remmina", "krdc", "rdesktop", "wlfreerdp3", "wlfreerdp", "gnome-connections"};
    } else {
        cands = {"sdl-freerdp3", "wlfreerdp3", "wlfreerdp", "remmina", "krdc", "gnome-connections", "xfreerdp3", "xfreerdp", "rdesktop"};
    }

    std::string client;
    for (const auto& c : cands) {
        if (!find_in_path(c).empty()) { client = c; break; }
    }
    if (client.empty() && install_rdp_client_prompt()) {
        for (const auto& c : cands) {
            if (!find_in_path(c).empty()) { client = c; break; }
        }
    }
    if (client.empty()) {
        std::puts("[ERR] No RDP client available. Install freerdp (e.g. freerdp3-x11 / freerdp) or use --ssh-only.");
        return 1;
    }

    std::string rdp_pass;
    if (client == "xfreerdp3" || client == "sdl-freerdp3" || client == "wlfreerdp3" ||
        client == "xfreerdp" || client == "wlfreerdp" || client == "rdesktop") {
        rdp_pass = get_or_prompt_rdp_password(ip, usr);
    }

    std::printf("[OK] Opening RPi 5 Desktop (%s@%s:3389 via %s)...\n", usr.c_str(), ip.c_str(), client.c_str());
    std::fflush(stdout);

    std::vector<std::string> argv;
    std::string stdin_payload;
    std::string title = "ISDC RPi 5 Desktop (" + usr + "@" + ip + ")";

    if (client == "xfreerdp3" || client == "sdl-freerdp3" || client == "wlfreerdp3") {
        std::vector<std::string> args = {
            "/v:" + ip + ":3389", "/u:" + usr, "/size:1366x768",
            "+dynamic-resolution", "+clipboard", "/cert:ignore", "/t:" + title
        };
        if (!rdp_pass.empty()) {
            argv = {client, "/args-from:stdin"};
            for (const auto& a : args) stdin_payload += a + "\n";
            stdin_payload += "/p:" + rdp_pass + "\n";
        } else {
            argv.push_back(client);
            argv.insert(argv.end(), args.begin(), args.end());
        }
    } else if (client == "xfreerdp" || client == "wlfreerdp") {
        argv = {client, "/v:" + ip + ":3389", "/u:" + usr, "/size:1366x768",
                "/dynamic-resolution", "+clipboard", "/cert-ignore", "/t:" + title};
        if (!rdp_pass.empty()) {
            argv.push_back("/from-stdin");
            stdin_payload = rdp_pass + "\n";
        }
    } else if (client == "rdesktop") {
        if (!rdp_pass.empty()) {
            argv = {"rdesktop", "-u", usr, "-p", "-", "-g", "1366x768", "-r", "clipboard:PRIMARYCLIPBOARD", "-T", title, ip + ":3389"};
            stdin_payload = rdp_pass + "\n";
        } else {
            argv = {"rdesktop", "-u", usr, "-g", "1366x768", "-r", "clipboard:PRIMARYCLIPBOARD", "-T", title, ip + ":3389"};
        }
    } else if (client == "remmina" || client == "krdc") {
        argv = {client, "rdp://" + usr + "@" + ip + ":3389"};
    } else {
        argv = {"gnome-connections", "rdp://" + ip + ":3389"};
    }

    int pipefd[2]{-1, -1};
    if (!stdin_payload.empty() && ::pipe(pipefd) != 0) return 1;

    pid_t pid = ::fork();
    if (pid == 0) {
        ::setsid();
        if (!stdin_payload.empty()) {
            ::close(pipefd[1]);
            ::dup2(pipefd[0], STDIN_FILENO);
            ::close(pipefd[0]);
        } else {
            int dn = ::open("/dev/null", O_RDONLY);
            if (dn >= 0) { ::dup2(dn, STDIN_FILENO); ::close(dn); }
        }
        int logfd = ::open(kRdpLogPath, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (logfd >= 0) {
            ::dup2(logfd, STDOUT_FILENO);
            ::dup2(logfd, STDERR_FILENO);
            ::close(logfd);
        }
        std::vector<char*> c_args;
        for (const auto& a : argv) c_args.push_back(const_cast<char*>(a.c_str()));
        c_args.push_back(nullptr);
        ::execvp(argv[0].c_str(), c_args.data());
        _exit(127);
    }
    if (!stdin_payload.empty()) {
        ::close(pipefd[0]);
        ssize_t wr = ::write(pipefd[1], stdin_payload.data(), stdin_payload.size());
        (void)wr;
        ::close(pipefd[1]);
    }
    if (pid < 0) return 1;

    ::sleep(1);
    int st = 0;
    pid_t w = ::waitpid(pid, &st, WNOHANG);
    if (w == pid) {
        int rc = WIFEXITED(st) ? WEXITSTATUS(st) : 1;
        if (rc != 0) {
            std::printf("[WARN] %s exited with status %d. Output:\n", client.c_str(), rc);
            std::ifstream lf(kRdpLogPath);
            std::string line;
            while (std::getline(lf, line)) std::puts(line.c_str());
            return rc;
        }
    }
    return 0;
}

std::string base64_encode(const std::string& in) {
    static constexpr char tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    int val = 0, valb = -6;
    for (unsigned char c : in) {
        val = (val << 8) + c;
        valb += 8;
        while (valb >= 0) {
            out.push_back(tbl[(val >> valb) & 0x3F]);
            valb -= 6;
        }
    }
    if (valb > -6) out.push_back(tbl[((val << 8) >> (valb + 8)) & 0x3F]);
    while (out.size() % 4) out.push_back('=');
    return out;
}

bool bootstrap_rdp_via_ssh(const std::string& ip, const std::string& usr, const std::string& setup_sh_path) {
    std::printf("\n[INFO] Port 3389 (RDP) is not open yet on %s, but SSH (port 22) IS open!\n", ip.c_str());
    if (::isatty(STDIN_FILENO)) {
        std::string ans = prompt_line("Auto-install & enable RPi 5 desktop RDP over SSH now as " + usr + "@" + ip + "? [Y/n] ");
        if (!ans.empty() && std::tolower(static_cast<unsigned char>(ans[0])) == 'n') return false;
    }
    std::ifstream ifs(setup_sh_path);
    if (!ifs.is_open()) {
        std::fprintf(stderr, "[ERR] Missing setup script: %s\n", setup_sh_path.c_str());
        return false;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    std::string b64 = base64_encode(ss.str());
    std::string remote_cmd = "echo " + b64 + " | base64 -d > /tmp/setup_rpi5_display.sh && bash /tmp/setup_rpi5_display.sh --rpi-setup && rm -f /tmp/setup_rpi5_display.sh";
    std::printf("[SSH] Connecting to %s@%s (enter password if prompted; characters stay hidden)...\n", usr.c_str(), ip.c_str());
    int rc = run_exec({"ssh", "-t", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5",
                       "-o", "StrictHostKeyChecking=accept-new", usr + "@" + ip, remote_cmd});
    std::printf("[SSH] Finished with exit code %d. Checking port 3389...\n", rc);
    ::sleep(1);
    if (test_tcp_port(ip, 3389, 1500)) return true;
    std::printf("[WARN] Port 3389 (RDP) is still closed on %s after SSH exited (%d).\n", ip.c_str(), rc);
    return false;
}

void print_usage() {
    std::puts(
        "Usage: rpi5_display [options] [host_ip]\n\n"
        "Linux Desktop Launcher options (matches RPi5_Desktop.bat / connect_rpi5_display.ps1):\n"
        "  --user, -u <name>      SSH/RDP username on the Raspberry Pi (default: pi)\n"
        "  --host, --host-ip <ip> Connect directly to this IP/hostname\n"
        "  --rescan               Ignore cached IP and scan active networks\n"
        "  --ssh-only             Open an SSH terminal session instead of RDP desktop\n"
        "  --dry-run              Discover and print candidate RPi hosts without connecting\n"
        "  --setup-sh <path>      Path to setup_rpi5_display.sh for SSH RDP bootstrap\n"
        "  -h, --help             Show this help message"
    );
}

}  // namespace
}  // namespace isdc_tools

int main(int argc, char** argv) {
    using namespace isdc_tools;
    std::string user = "pi";
    bool user_explicit = false;
    std::string host_ip;
    bool rescan = false;
    bool ssh_only = false;
    bool dry_run = false;
    std::string setup_sh_path = "tools/rpi_desktop/setup_rpi5_display.sh";

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need_val = [&](std::string& out) {
            if (i + 1 >= argc) { std::fprintf(stderr, "[ERR] Missing value for %s\n", a.c_str()); return false; }
            out = argv[++i];
            return true;
        };
        if (a == "--user" || a == "-u" || a == "-User") {
            if (!need_val(user)) return 2;
            user_explicit = true;
        } else if (a == "--host" || a == "--host-ip" || a == "-HostIp") {
            if (!need_val(host_ip)) return 2;
        } else if (a == "--setup-sh") {
            if (!need_val(setup_sh_path)) return 2;
        } else if (a == "--rescan" || a == "-Rescan") {
            rescan = true;
        } else if (a == "--ssh-only" || a == "-SshOnly") {
            ssh_only = true;
        } else if (a == "--dry-run" || a == "-DryRun") {
            dry_run = true;
        } else if (a == "-h" || a == "--help") {
            print_usage();
            return 0;
        } else if (!a.empty() && a[0] == '-') {
            std::fprintf(stderr, "[ERR] Unknown option: %s\n", a.c_str());
            print_usage();
            return 2;
        } else if (host_ip.empty()) {
            host_ip = a;
        } else {
            std::fprintf(stderr, "[ERR] Unexpected argument: %s\n", a.c_str());
            return 2;
        }
    }

    while (true) {
        std::printf("=== ISDC RPi 5 Desktop Launcher (User: %s) ===\n", user.c_str());
        if (!dry_run && !host_ip.empty()) {
            write_rpi_cache(host_ip, user);
            if (ssh_only) return open_ssh_session(host_ip, user);
            if (test_tcp_port(host_ip, 3389, 500)) return launch_rdp_window(host_ip, user);
            if (test_tcp_port(host_ip, 22, 500)) {
                if (bootstrap_rdp_via_ssh(host_ip, user, setup_sh_path)) return launch_rdp_window(host_ip, user);
                std::puts("[INFO] Opening SSH session instead...");
                return open_ssh_session(host_ip, user);
            }
            std::fprintf(stderr, "[ERR] Could not reach %s on RDP (3389) or SSH (22).\n", host_ip.c_str());
            return 1;
        }

        if (!dry_run && !rescan && host_ip.empty()) {
            auto cached = read_rpi_cache();
            if (!cached.host_ip.empty()) {
                std::string c_usr = (!user_explicit && !cached.user.empty()) ? cached.user : user;
                std::printf("[FAST] Checking last RPi 5 IP (%s)...\n", cached.host_ip.c_str());
                if (test_tcp_port(cached.host_ip, 3389, 180)) {
                    if (ssh_only) return open_ssh_session(cached.host_ip, c_usr);
                    return launch_rdp_window(cached.host_ip, c_usr);
                }
            }
        }

        std::puts("[SCAN] Discovering RPi 5 across active Wi-Fi / Hotspot / Ethernet / USB networks...");
        auto scan = scan_rpi_candidates();
        std::string ifaces_joined;
        for (size_t i = 0; i < scan.ifaces.size(); ++i) {
            if (i > 0) ifaces_joined += " | ";
            ifaces_joined += scan.ifaces[i];
        }
        std::printf("       Active interfaces: %s\n", ifaces_joined.empty() ? "(none detected)" : ifaces_joined.c_str());

        if (dry_run) {
            std::printf("[DRYRUN] Found %zu host(s) with RDP/SSH:\n", scan.candidates.size());
            if (!scan.candidates.empty()) {
                std::printf("%-16s %-6s %-18s %-6s %-6s\n", "Ip", "IsPi", "Mac", "Rdp", "Ssh");
                std::printf("%-16s %-6s %-18s %-6s %-6s\n", "--", "----", "---", "---", "---");
                for (const auto& c : scan.candidates) {
                    std::printf("%-16s %-6s %-18s %-6s %-6s\n",
                                c.ip.c_str(), c.is_pi ? "True" : "False",
                                c.mac.empty() ? "-" : c.mac.c_str(),
                                c.rdp ? "True" : "False", c.ssh ? "True" : "False");
                }
            }
            return 0;
        }

        int chosen = -1;
        if (scan.candidates.size() == 1) {
            chosen = 0;
        } else if (scan.candidates.size() > 1) {
            std::puts("\nMultiple hosts found:");
            for (size_t i = 0; i < scan.candidates.size(); ++i) {
                const auto& c = scan.candidates[i];
                std::string tag = c.is_pi ? ("[RPi MAC " + c.mac + "]") : "[LAN Host]";
                std::string ports;
                if (c.rdp) ports += "RDP:3389";
                if (c.ssh) { if (!ports.empty()) ports += ", "; ports += "SSH:22"; }
                std::printf("  [%zu] %-16s %-26s (%s)\n", i + 1, c.ip.c_str(), tag.c_str(), ports.c_str());
            }
            std::string pick = ::isatty(STDIN_FILENO) ? prompt_line("Select number [1]: ") : "";
            int idx = 0;
            try { if (!pick.empty()) idx = std::stoi(pick) - 1; } catch (...) { idx = 0; }
            if (idx < 0 || static_cast<size_t>(idx) >= scan.candidates.size()) idx = 0;
            chosen = idx;
        }

        if (chosen < 0) {
            std::puts("\n[NONE] No RPi 5 (port 3389 or 22) found on current network yet.");
            std::puts("  Tips: Make sure RPi 5 is booted on the same phone hotspot/Wi-Fi, Ethernet, or USB-C OTG, and SSH is enabled.");
            if (!::isatty(STDIN_FILENO)) return 1;
            std::string manual = prompt_line("Enter RPi IP manually (or press Enter to exit, 'R' to rescan): ");
            size_t a = 0; while (a < manual.size() && std::isspace(static_cast<unsigned char>(manual[a]))) ++a;
            size_t b = manual.size(); while (b > a && std::isspace(static_cast<unsigned char>(manual[b - 1]))) --b;
            manual = manual.substr(a, b - a);
            if (manual == "R" || manual == "r") { rescan = true; continue; }
            if (!manual.empty()) { host_ip = manual; continue; }
            return 1;
        }

        const auto& target = scan.candidates[static_cast<size_t>(chosen)];
        write_rpi_cache(target.ip, user);
        if (ssh_only) return open_ssh_session(target.ip, user);
        if (target.rdp) return launch_rdp_window(target.ip, user);
        if (target.ssh) {
            if (bootstrap_rdp_via_ssh(target.ip, user, setup_sh_path)) return launch_rdp_window(target.ip, user);
            std::puts("[INFO] Opening SSH session instead...");
            return open_ssh_session(target.ip, user);
        }
        return 1;
    }
}
