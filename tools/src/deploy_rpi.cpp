#include "net_discovery.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

namespace fs = std::filesystem;

namespace {

void print_usage() {
    std::puts(
        "Usage: deploy_rpi [options]\n\n"
        "Pushes local C++ repository files (rpi_companion/, pixhawk/, VERSION) directly to the RPi 5.\n"
        "Never fetches from GitHub or any online repo.\n\n"
        "Options:\n"
        "  --repo-root <dir>       Repository root path (auto-detected if omitted)\n"
        "  --host <ip_or_host>     Target Raspberry Pi IP/hostname (auto-discovers if omitted)\n"
        "  --user, -u <name>       SSH username on the Raspberry Pi (default: cached user or pi)\n"
        "  --tarball <path>        Deploy an existing local .tar.gz bundle instead of staging from repo\n"
        "  --fast                  Only sync files and restart isdc-companion.service\n"
        "  --setup                 Force running rpi_companion/setup_companion.sh on the RPi\n"
        "  --usb-gadget            Enable USB-C OTG NCM gadget (runs setup_companion.sh --usb-gadget)\n"
        "  --local                 (Default) Package and push local repository files\n"
        "  --dry-run               Resolve target RPi host and print staged files without uploading\n"
        "  -h, --help              Show this help message"
    );
}

std::string find_repo_root(const std::string& explicit_root, const char* argv0) {
    std::error_code ec;
    if (!explicit_root.empty() && fs::exists(fs::path(explicit_root) / "rpi_companion", ec)) {
        return fs::canonical(explicit_root, ec).string();
    }
    fs::path cur = fs::current_path(ec);
    for (int i = 0; i < 6; ++i) {
        if (fs::exists(cur / "rpi_companion", ec) && fs::exists(cur / "VERSION", ec)) {
            return cur.string();
        }
        if (!cur.has_parent_path() || cur == cur.parent_path()) break;
        cur = cur.parent_path();
    }
    if (argv0 && *argv0) {
        fs::path bin = fs::weakly_canonical(argv0, ec);
        fs::path p = bin.parent_path();
        for (int i = 0; i < 6; ++i) {
            if (fs::exists(p / "rpi_companion", ec) && fs::exists(p / "VERSION", ec)) return p.string();
            if (!p.has_parent_path() || p == p.parent_path()) break;
            p = p.parent_path();
        }
    }
    return fs::current_path(ec).string();
}

}  // namespace

int main(int argc, char** argv) {
    using namespace isdc_tools;
    std::string repo_root_arg;
    std::string rpi_host;
    std::string rpi_user = "pi";
    bool user_explicit = false;
    std::string tarball;
    std::string fast_mode = "auto";
    bool usb_gadget = false;
    bool dry_run = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need_val = [&](std::string& out) {
            if (i + 1 >= argc) { std::fprintf(stderr, "[ERROR] Missing value for %s\n", a.c_str()); return false; }
            out = argv[++i];
            return true;
        };
        if (a == "--local") {
            continue;
        } else if (a == "--fast") {
            fast_mode = "always";
        } else if (a == "--setup") {
            fast_mode = "never";
        } else if (a == "--usb-gadget") {
            usb_gadget = true;
            fast_mode = "never";
        } else if (a == "--dry-run") {
            dry_run = true;
        } else if (a == "--host") {
            if (!need_val(rpi_host)) return 2;
        } else if (a == "--user" || a == "-u") {
            if (!need_val(rpi_user)) return 2;
            user_explicit = true;
        } else if (a == "--tarball") {
            if (!need_val(tarball)) return 2;
        } else if (a == "--repo-root") {
            if (!need_val(repo_root_arg)) return 2;
        } else if (a == "-h" || a == "--help") {
            print_usage();
            return 0;
        } else {
            std::fprintf(stderr, "[ERROR] Unknown option: %s\n", a.c_str());
            print_usage();
            return 2;
        }
    }

    std::string repo_root = find_repo_root(repo_root_arg, argc > 0 ? argv[0] : nullptr);
    auto cached = read_rpi_cache();
    if (!user_explicit && !cached.user.empty()) rpi_user = cached.user;

    if (rpi_host.empty()) {
        const std::vector<std::string> known = {
            cached.host_ip, "raspberrypi.local", "rpi5.local", "10.55.0.1", "10.64.150.97", "10.93.15.97"
        };
        for (const auto& cand : known) {
            if (!cand.empty() && test_tcp_port(cand, 22, 500)) {
                rpi_host = cand;
                break;
            }
        }
    }
    if (rpi_host.empty()) {
        std::puts("[SCAN] Checking active networks for RPi SSH (port 22)...");
        auto scan = scan_rpi_candidates();
        for (const auto& c : scan.candidates) {
            if (c.ssh) { rpi_host = c.ip; break; }
        }
    }
    if (rpi_host.empty()) {
        if (dry_run) {
            rpi_host = !cached.host_ip.empty() ? cached.host_ip : "<not-detected>";
        } else {
            std::fputs("[ERROR] Could not find Raspberry Pi SSH:22. Pass --host <IP> (e.g. --host 10.55.0.1).\n", stderr);
            return 1;
        }
    }

    std::printf("[RPi] Target host: %s@%s\n", rpi_user.c_str(), rpi_host.c_str());

    std::string tmp_dir;
    std::string tmp_pkg;
    auto cleanup = [&]() {
        std::error_code ec;
        if (!tmp_pkg.empty()) fs::remove(tmp_pkg, ec);
        if (!tmp_dir.empty()) fs::remove_all(tmp_dir, ec);
    };

    if (tarball.empty()) {
        std::error_code ec;
        char dir_tmpl[] = "/tmp/isdc_rpi_stage_XXXXXX";
        char* d = ::mkdtemp(dir_tmpl);
        if (!d) { std::perror("mkdtemp"); return 1; }
        tmp_dir = d;

        fs::path src(repo_root);
        fs::path dst(tmp_dir);
        fs::create_directories(dst / "rpi_companion", ec);
        fs::create_directories(dst / "pixhawk" / "scripts", ec);
        fs::create_directories(dst / "tools" / "rpi_desktop", ec);

        if (fs::exists(src / "VERSION", ec)) fs::copy_file(src / "VERSION", dst / "VERSION", fs::copy_options::overwrite_existing, ec);
        if (fs::exists(src / "rpi_companion" / "CMakeLists.txt", ec)) {
            fs::copy_file(src / "rpi_companion" / "CMakeLists.txt", dst / "rpi_companion" / "CMakeLists.txt", fs::copy_options::overwrite_existing, ec);
        }
        for (const char* sub : {"src", "tests"}) {
            if (fs::is_directory(src / "rpi_companion" / sub, ec)) {
                fs::copy(src / "rpi_companion" / sub, dst / "rpi_companion" / sub,
                         fs::copy_options::recursive | fs::copy_options::overwrite_existing, ec);
            }
        }
        for (const char* f : {"isdc_companion_entry.sh", "install_autostart.sh", "setup_companion.sh"}) {
            if (!fs::exists(src / "rpi_companion" / f, ec)) {
                std::fprintf(stderr, "[ERROR] Missing local file: rpi_companion/%s\n", f);
                cleanup();
                return 1;
            }
            fs::copy_file(src / "rpi_companion" / f, dst / "rpi_companion" / f, fs::copy_options::overwrite_existing, ec);
        }
        if (fs::exists(src / "pixhawk" / "ardupilot_6c_mini.param", ec)) {
            fs::copy_file(src / "pixhawk" / "ardupilot_6c_mini.param", dst / "pixhawk" / "ardupilot_6c_mini.param", fs::copy_options::overwrite_existing, ec);
        }
        if (fs::exists(src / "pixhawk" / "scripts" / "rpi_atmo_bridge.lua", ec)) {
            fs::copy_file(src / "pixhawk" / "scripts" / "rpi_atmo_bridge.lua", dst / "pixhawk" / "scripts" / "rpi_atmo_bridge.lua", fs::copy_options::overwrite_existing, ec);
        }
        if (fs::exists(src / "tools" / "rpi_desktop" / "setup_rpi5_display.sh", ec)) {
            fs::copy_file(src / "tools" / "rpi_desktop" / "setup_rpi5_display.sh", dst / "tools" / "rpi_desktop" / "setup_rpi5_display.sh", fs::copy_options::overwrite_existing, ec);
        }

        char pkg_tmpl[] = "/tmp/isdc_rpi_local_XXXXXX.tar.gz";
        int fd = ::mkstemps(pkg_tmpl, 7);
        if (fd < 0) { std::perror("mkstemps"); cleanup(); return 1; }
        ::close(fd);
        tmp_pkg = pkg_tmpl;

        if (run_exec({"tar", "-C", tmp_dir, "--exclude=__pycache__", "--exclude=*.pyc", "--exclude=build", "-czf", tmp_pkg, "."}) != 0) {
            std::fputs("[ERROR] Failed creating local staging tarball.\n", stderr);
            cleanup();
            return 1;
        }
        tarball = tmp_pkg;
        std::puts("[PKG] Staged local C++ companion bundle cleanly.");
    }

    if (dry_run) {
        std::printf("[DRYRUN] Local-only sync | Fast: %s | UsbGadget: %d\n", fast_mode.c_str(), usb_gadget ? 1 : 0);
        if (!tarball.empty() && fs::exists(tarball)) {
            std::puts("[DRYRUN] Archive contents:");
            run_exec({"tar", "-tzf", tarball});
        }
        cleanup();
        return 0;
    }

    if (!fs::exists(tarball)) {
        std::fprintf(stderr, "[ERROR] Local tarball not found: %s\n", tarball.c_str());
        cleanup();
        return 1;
    }

    const std::string remote_pkg = "/tmp/isdc_rpi_companion_deploy.tar.gz";
    std::printf("[SCP] Uploading %s -> %s@%s:%s...\n", tarball.c_str(), rpi_user.c_str(), rpi_host.c_str(), remote_pkg.c_str());
    if (run_exec({"scp", "-o", "ConnectTimeout=8", "-o", "StrictHostKeyChecking=accept-new",
                  tarball, rpi_user + "@" + rpi_host + ":" + remote_pkg}) != 0) {
        cleanup();
        return 1;
    }

    std::string extra_args = usb_gadget ? " --usb-gadget" : "";
    std::ostringstream rcmd;
    rcmd << "set -e\n"
         << "mkdir -p ~/isdc_2027 /tmp/isdc_stage\n"
         << "rm -rf /tmp/isdc_stage/*\n"
         << "tar -xzf " << remote_pkg << " -C /tmp/isdc_stage\n"
         << "SRC=$(find /tmp/isdc_stage -mindepth 1 -maxdepth 1 -type d | head -n 1)\n"
         << "if [ -f /tmp/isdc_stage/VERSION ] || [ -d /tmp/isdc_stage/rpi_companion ]; then SRC=/tmp/isdc_stage; fi\n"
         << "[ -n \"$SRC\" ] || SRC=/tmp/isdc_stage\n"
         << "tar -C \"$SRC\" --exclude='evidence_out' --exclude='.venv' --exclude='ros2_ws' --exclude='docs' "
            "--exclude='gcs' --exclude='firmware' --exclude='wheels' --exclude='CHANGELOG.md' --exclude='README.md' "
            "--exclude='Makefile' --exclude='requirements.txt' --exclude='__pycache__' --exclude='*.pyc' -cf - . | tar -C ~/isdc_2027 -xf -\n"
         << "rm -rf /tmp/isdc_stage " << remote_pkg << "\n"
         << "cd ~/isdc_2027\n"
         << "chmod +x *.sh rpi_companion/*.sh tools/rpi_desktop/*.sh 2>/dev/null || true\n"
         << "mkdir -p evidence_out/Telemetry evidence_out/Photos evidence_out/Videos evidence_out/Logs\n"
         << "FAST_MODE='" << fast_mode << "'\n"
         << "if [ \"$FAST_MODE\" = \"always\" ] || { [ \"$FAST_MODE\" = \"auto\" ] && [ -f /etc/systemd/system/isdc-companion.service ]; }; then\n"
         << "  if [ -f rpi_companion/CMakeLists.txt ] && command -v cmake >/dev/null 2>&1; then\n"
         << "    echo '[RPi] Rebuilding C++ isdc_companion binary...'\n"
         << "    cmake -S rpi_companion -B rpi_companion/build -DCMAKE_BUILD_TYPE=Release && cmake --build rpi_companion/build -j\"$(nproc)\"\n"
         << "  fi\n"
         << "  echo '[RPi] Synced local files; restarting isdc-companion.service...'\n"
         << "  sudo systemctl restart isdc-companion.service\n"
         << "  sleep 1\n"
         << "  sudo systemctl --no-pager --lines=10 status isdc-companion.service || true\n"
         << "elif [ -f rpi_companion/setup_companion.sh ]; then\n"
         << "  ./rpi_companion/setup_companion.sh" << extra_args << "\n"
         << "else\n"
         << "  ./setup_companion.sh" << extra_args << "\n"
         << "fi\n";

    std::printf("[SSH] Applying local update on %s@%s...\n", rpi_user.c_str(), rpi_host.c_str());
    int rc = run_exec({"ssh", "-t", "-o", "ConnectTimeout=10", "-o", "StrictHostKeyChecking=accept-new",
                       rpi_user + "@" + rpi_host, rcmd.str()});
    cleanup();
    if (rc == 0) {
        std::printf("[OK] Deployed local C++ Raspberry Pi Companion cleanly to %s@%s.\n", rpi_user.c_str(), rpi_host.c_str());
    }
    return rc;
}
