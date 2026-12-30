#include "net_discovery.hpp"

#include <arpa/inet.h>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace fs = std::filesystem;
using namespace isdc_tools;

#define CHECK(cond)                                                                             \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::fprintf(stderr, "CHECK FAILED (%s:%d): %s\n", __FILE__, __LINE__, #cond);      \
            std::abort();                                                                       \
        }                                                                                       \
    } while (0)

int main() {
    // 1. Cache read/write roundtrip
    fs::path tmp_cache = fs::temp_directory_path() / "isdc_test_cache.json";
    CHECK(write_rpi_cache("10.64.150.97", "pi", tmp_cache.string()));
    auto c = read_rpi_cache(tmp_cache.string());
    CHECK(c.host_ip == "10.64.150.97" && c.user == "pi");
    fs::remove(tmp_cache);

    // 2. Non-blocking TCP port probe against ephemeral loopback listener
    int srv = ::socket(AF_INET, SOCK_STREAM, 0);
    CHECK(srv >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = 0;
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    CHECK(::bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    CHECK(::listen(srv, 4) == 0);
    socklen_t slen = sizeof(addr);
    CHECK(::getsockname(srv, reinterpret_cast<sockaddr*>(&addr), &slen) == 0);
    int port = ntohs(addr.sin_port);
    CHECK(test_tcp_port("127.0.0.1", port, 300));
    ::close(srv);
    CHECK(!test_tcp_port("127.0.0.1", port, 150));

    // 3. Network interface scan completes cleanly
    auto scan = scan_rpi_candidates();
    (void)scan;

    std::puts("[PASS] All C++ tools tests passed.");
    return 0;
}
