#include "net_discovery.hpp"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

namespace fs = std::filesystem;

namespace {

void print_usage() {
    std::puts(
        "Usage: pull_rpi_logs [options]\n\n"
        "Copies all log files from the Raspberry Pi (evidence_out/Logs, evidence_out/Telemetry,\n"
        "and isdc-companion systemd journal) into ./rpi_logs/ in the repository root.\n\n"
        "Options:\n"
        "  --repo-root <dir>       Repository root path (auto-detected if omitted)\n"
        "  --out <dir>             Local destination directory (default: <repo_root>/rpi_logs)\n"
        "  --host <ip_or_host>     Target Raspberry Pi IP/hostname (auto-discovers if omitted)\n"
        "  --user, -u <name>       SSH username on the Raspberry Pi (default: cached user or pi)\n"
        "  --all                   Also copy Photos/ and Videos/ from ~/isdc_2027/evidence_out\n"
        "  --dry-run               Resolve host and destination without connecting\n"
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
        if (fs::exists(cur / "rpi_companion", ec) && fs::exists(cur / "VERSION", ec)) return cur.string();
        if (!cur.has_parent_path() || cur == cur.parent_path()) break;
        cur = cur.parent_path();
    }
    if (argv0 && *argv0) {
        fs::path p = fs::weakly_canonical(argv0, ec).parent_path();
        for (int i = 0; i < 6; ++i) {
            if (fs::exists(p / "rpi_companion", ec) && fs::exists(p / "VERSION", ec)) return p.string();
            if (!p.has_parent_path() || p == p.parent_path()) break;
            p = p.parent_path();
        }
    }
    return fs::current_path(ec).string();
}

void ensure_gitignored(const fs::path& repo_root, const std::string& folder_name) {
    std::error_code ec;
    fs::path gi = repo_root / ".gitignore";
    std::string content;
    if (fs::exists(gi, ec)) {
        std::ifstream ifs(gi);
        std::ostringstream ss;
        ss << ifs.rdbuf();
        content = ss.str();
    }
    std::string entry = folder_name + "/";
    std::istringstream lines(content);
    std::string line;
    while (std::getline(lines, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
        if (line == entry || line == folder_name) return;
    }
    std::ofstream ofs(gi, std::ios::app);
    if (ofs.is_open()) {
        if (!content.empty() && content.back() != '\n') ofs << "\n";
        ofs << entry << "\n";
    }
}

}  // namespace

int main(int argc, char** argv) {
    using namespace isdc_tools;
    std::string repo_root_arg;
    std::string out_dir_arg;
    std::string rpi_host;
    std::string rpi_user = "pi";
    bool user_explicit = false;
    bool include_all = false;
    bool dry_run = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need_val = [&](std::string& out) {
            if (i + 1 >= argc) { std::fprintf(stderr, "[ERROR] Missing value for %s\n", a.c_str()); return false; }
            out = argv[++i];
            return true;
        };
        if (a == "--all") include_all = true;
        else if (a == "--dry-run") dry_run = true;
        else if (a == "--host") { if (!need_val(rpi_host)) return 2; }
        else if (a == "--user" || a == "-u") { if (!need_val(rpi_user)) return 2; user_explicit = true; }
        else if (a == "--out") { if (!need_val(out_dir_arg)) return 2; }
        else if (a == "--repo-root") { if (!need_val(repo_root_arg)) return 2; }
        else if (a == "-h" || a == "--help") { print_usage(); return 0; }
        else { std::fprintf(stderr, "[ERROR] Unknown option: %s\n", a.c_str()); print_usage(); return 2; }
    }

    fs::path repo_root = find_repo_root(repo_root_arg, argc > 0 ? argv[0] : nullptr);
    fs::path out_dir = out_dir_arg.empty() ? (repo_root / "rpi_logs") : fs::path(out_dir_arg);
    if (out_dir_arg.empty()) ensure_gitignored(repo_root, "rpi_logs");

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
            std::fputs("[ERROR] Could not find Raspberry Pi SSH:22. Pass --host <IP> (e.g. --host 10.64.150.97).\n", stderr);
            return 1;
        }
    }

    std::printf("[RPi] Source: %s@%s | Local destination: %s\n",
                rpi_user.c_str(), rpi_host.c_str(), out_dir.c_str());

    if (dry_run) {
        std::printf("[DRYRUN] Include media (--all): %s\n", include_all ? "yes" : "no");
        return 0;
    }

    std::error_code ec;
    fs::create_directories(out_dir, ec);

    char pkg_tmpl[] = "/tmp/isdc_pull_logs_XXXXXX.tar.gz";
    int fd = ::mkstemps(pkg_tmpl, 7);
    if (fd < 0) { std::perror("mkstemps"); return 1; }
    ::close(fd);
    std::string local_tar = pkg_tmpl;

    auto cleanup = [&]() {
        std::error_code cec;
        fs::remove(local_tar, cec);
    };

    const std::string remote_tar = "/tmp/isdc_rpi_logs_export.tar.gz";
    const std::string ctrl_path = "/tmp/isdc_logs_ssh_%r_%h_%p";

    std::ostringstream rcmd;
    rcmd << "set -e\n"
         << "STAGE=$(mktemp -d /tmp/isdc_log_export_XXXXXX)\n"
         << "trap 'rm -rf \"$STAGE\"' EXIT\n"
         << "EV=~/isdc_2027/evidence_out\n"
         << "[ -d \"$EV\" ] || EV=~/evidence_out\n"
         << "if [ -d \"$EV/Logs\" ]; then cp -a \"$EV/Logs\" \"$STAGE/\"; fi\n"
         << "if [ -d \"$EV/Telemetry\" ]; then cp -a \"$EV/Telemetry\" \"$STAGE/\"; fi\n";
    if (include_all) {
        rcmd << "if [ -d \"$EV/Photos\" ]; then cp -a \"$EV/Photos\" \"$STAGE/\"; fi\n"
             << "if [ -d \"$EV/Videos\" ]; then cp -a \"$EV/Videos\" \"$STAGE/\"; fi\n";
    }
    rcmd << "if command -v journalctl >/dev/null 2>&1; then\n"
         << "  journalctl -u isdc-companion.service -n 1000 --no-pager > \"$STAGE/isdc-companion-service.log\" 2>/dev/null || true\n"
         << "fi\n"
         << "tar -C \"$STAGE\" -czf " << remote_tar << " .\n";

    std::puts("[SSH] Packing logs on Raspberry Pi...");
    int rc = run_exec({
        "ssh", "-t", "-o", "ConnectTimeout=10", "-o", "StrictHostKeyChecking=accept-new",
        "-o", "ControlMaster=auto", "-o", "ControlPath=" + ctrl_path, "-o", "ControlPersist=30",
        rpi_user + "@" + rpi_host, rcmd.str()
    });
    if (rc != 0) {
        cleanup();
        return rc;
    }

    std::printf("[SCP] Copying logs -> %s...\n", out_dir.c_str());
    rc = run_exec({
        "scp", "-o", "ConnectTimeout=10", "-o", "StrictHostKeyChecking=accept-new",
        "-o", "ControlMaster=auto", "-o", "ControlPath=" + ctrl_path, "-o", "ControlPersist=30",
        rpi_user + "@" + rpi_host + ":" + remote_tar, local_tar
    });
    if (rc != 0) {
        cleanup();
        return rc;
    }

    // Best-effort cleanup of remote export archive using shared ControlMaster socket
    run_exec({
        "ssh", "-o", "ConnectTimeout=5",
        "-o", "ControlMaster=auto", "-o", "ControlPath=" + ctrl_path, "-o", "ControlPersist=1",
        rpi_user + "@" + rpi_host, "rm -f " + remote_tar
    }, "", true);

    if (run_exec({"tar", "-xzf", local_tar, "-C", out_dir.string()}) != 0) {
        std::fputs("[ERROR] Failed extracting downloaded logs.\n", stderr);
        cleanup();
        return 1;
    }
    cleanup();

    size_t file_count = 0;
    std::string latest_html;
    for (const auto& entry : fs::recursive_directory_iterator(out_dir, ec)) {
        if (entry.is_regular_file(ec)) {
            ++file_count;
            if (entry.path().extension() == ".html") {
                std::string p = entry.path().string();
                if (p > latest_html) latest_html = p;
            }
        }
    }
    std::printf("[OK] Copied logs into %s (%zu file(s) present locally).\n", out_dir.c_str(), file_count);
    if (!latest_html.empty()) {
        std::printf("[TIP] Open interactive log viewer: %s\n", latest_html.c_str());
    }
    return 0;
}
