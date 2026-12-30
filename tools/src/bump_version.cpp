#include "net_discovery.hpp"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

namespace fs = std::filesystem;

namespace {

std::string read_file(const fs::path& p) {
    std::ifstream ifs(p);
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return ss.str();
}

void write_file(const fs::path& p, const std::string& content) {
    std::ofstream ofs(p, std::ios::trunc);
    ofs << content;
}

std::tuple<int, int, int> parse_semver(const std::string& ver) {
    std::regex re(R"(^\s*(\d+)\.(\d+)\.(\d+)\s*$)");
    std::smatch m;
    if (!std::regex_match(ver, m, re)) {
        throw std::runtime_error("Expected X.Y.Z semver, got: " + ver);
    }
    return {std::stoi(m[1].str()), std::stoi(m[2].str()), std::stoi(m[3].str())};
}

int version_code(const std::string& ver) {
    auto [maj, min, pat] = parse_semver(ver);
    return maj * 10000 + min * 100 + pat;
}

fs::path find_repo_root(const char* argv0) {
    std::error_code ec;
    fs::path cur = fs::current_path(ec);
    for (int i = 0; i < 6; ++i) {
        if (fs::exists(cur / "VERSION", ec) && fs::exists(cur / "gcs" / "Cargo.toml", ec)) return cur;
        if (!cur.has_parent_path() || cur == cur.parent_path()) break;
        cur = cur.parent_path();
    }
    if (argv0 && *argv0) {
        fs::path p = fs::weakly_canonical(argv0, ec).parent_path();
        for (int i = 0; i < 6; ++i) {
            if (fs::exists(p / "VERSION", ec) && fs::exists(p / "gcs" / "Cargo.toml", ec)) return p;
            if (!p.has_parent_path() || p == p.parent_path()) break;
            p = p.parent_path();
        }
    }
    return fs::current_path(ec);
}

int check_sync(const fs::path& root) {
    std::string ver = read_file(root / "VERSION");
    while (!ver.empty() && (ver.back() == '\n' || ver.back() == '\r' || ver.back() == ' ')) ver.pop_back();
    parse_semver(ver);
    int mismatches = 0;

    std::string cargo = read_file(root / "gcs" / "Cargo.toml");
    std::regex re_cargo(R"(\[workspace\.package\][\s\S]*?version\s*=\s*\"([^\"]+)\")");
    std::smatch m;
    if (!std::regex_search(cargo, m, re_cargo) || m[1].str() != ver) {
        std::fprintf(stderr, "[MISMATCH] gcs/Cargo.toml: expected %s, got %s\n",
                     ver.c_str(), m.size() > 1 ? m[1].str().c_str() : "none");
        ++mismatches;
    }

    for (const char* pkg : {"ros2_ws/src/drone_interfaces/package.xml",
                            "ros2_ws/src/mars_autonomy/package.xml",
                            "ros2_ws/src/sim_testbed/package.xml"}) {
        fs::path p = root / pkg;
        std::error_code ec;
        if (fs::exists(p, ec)) {
            std::string txt = read_file(p);
            std::regex re_xml(R"(<version>([^<]+)</version>)");
            if (!std::regex_search(txt, m, re_xml) || m[1].str() != ver) {
                std::fprintf(stderr, "[MISMATCH] %s: expected %s\n", pkg, ver.c_str());
                ++mismatches;
            }
        }
    }

    if (mismatches > 0) return 1;
    std::printf("[OK] All manifests synchronized at v%s (Android versionCode=%d)\n", ver.c_str(), version_code(ver));
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    bool check_only = false;
    bool do_commit = false;
    bool do_tag = false;
    std::string target;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--check") check_only = true;
        else if (a == "--commit") do_commit = true;
        else if (a == "--tag") do_tag = true;
        else if (a == "-h" || a == "--help") {
            std::puts("Usage: bump_version [--check] [patch|minor|major|X.Y.Z] [--commit] [--tag]");
            return 0;
        } else if (target.empty()) target = a;
    }

    fs::path root = find_repo_root(argc > 0 ? argv[0] : nullptr);
    if (check_only || target.empty()) return check_sync(root);

    std::string cur = read_file(root / "VERSION");
    while (!cur.empty() && (cur.back() == '\n' || cur.back() == '\r' || cur.back() == ' ')) cur.pop_back();
    auto [maj, min, pat] = parse_semver(cur);
    std::string new_ver;
    if (target == "patch") new_ver = std::to_string(maj) + "." + std::to_string(min) + "." + std::to_string(pat + 1);
    else if (target == "minor") new_ver = std::to_string(maj) + "." + std::to_string(min + 1) + ".0";
    else if (target == "major") new_ver = std::to_string(maj + 1) + ".0.0";
    else { parse_semver(target); new_ver = target; }

    write_file(root / "VERSION", new_ver + "\n");
    std::string cargo = read_file(root / "gcs" / "Cargo.toml");
    std::regex re_cargo(R"((\[workspace\.package\][\s\S]*?version\s*=\s*\")([^\"]+)(\"))");
    cargo = std::regex_replace(cargo, re_cargo, "$1" + new_ver + "$3", std::regex_constants::format_first_only);
    write_file(root / "gcs" / "Cargo.toml", cargo);

    std::printf("[BUMPED] %s -> %s\n", cur.c_str(), new_ver.c_str());
    int rc = check_sync(root);
    if (rc != 0) return rc;

    if (do_commit || do_tag) {
        isdc_tools::run_exec({"git", "-C", root.string(), "add", "VERSION", "gcs/Cargo.toml"});
        isdc_tools::run_exec({"git", "-C", root.string(), "commit", "-m", "Release v" + new_ver});
    }
    if (do_tag) {
        isdc_tools::run_exec({"git", "-C", root.string(), "tag", "-a", "v" + new_ver, "-m", "ISDC 2027 v" + new_ver});
    }
    return 0;
}
