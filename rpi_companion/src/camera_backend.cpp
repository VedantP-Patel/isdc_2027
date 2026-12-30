#include "camera_backend.hpp"
#include "common.hpp"

#include <arpa/inet.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <ifaddrs.h>
#include <linux/videodev2.h>
#include <net/if.h>
#include <netinet/in.h>
#include <regex>
#include <signal.h>
#include <sstream>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

namespace fs = std::filesystem;

namespace isdc {

namespace {

std::string find_in_path(const char* bin) {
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

std::string run_capture(const std::vector<std::string>& argv) {
    int pipefd[2]{-1, -1};
    if (::pipe(pipefd) != 0) return "";
    pid_t pid = ::fork();
    if (pid == 0) {
        ::close(pipefd[0]);
        ::dup2(pipefd[1], STDOUT_FILENO);
        ::dup2(pipefd[1], STDERR_FILENO);
        ::close(pipefd[1]);
        std::vector<char*> c_args;
        for (const auto& a : argv) c_args.push_back(const_cast<char*>(a.c_str()));
        c_args.push_back(nullptr);
        ::execv(argv[0].c_str(), c_args.data());
        _exit(127);
    }
    ::close(pipefd[1]);
    if (pid < 0) { ::close(pipefd[0]); return ""; }
    std::string out;
    char buf[4096];
    ssize_t n = 0;
    while ((n = ::read(pipefd[0], buf, sizeof(buf))) > 0) out.append(buf, static_cast<size_t>(n));
    ::close(pipefd[0]);
    int st = 0;
    ::waitpid(pid, &st, 0);
    return out;
}

template <typename T>
void write_le(std::vector<uint8_t>& buf, T val) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&val);
    buf.insert(buf.end(), p, p + sizeof(T));
}

template <typename T>
void write_stream_le(std::ostream& os, T val) {
    os.write(reinterpret_cast<const char*>(&val), sizeof(T));
}

}  // namespace

bool sysfs_v4l2_ok(const std::string& dev_name, const std::string& card_label, const std::string& idx_text) {
    std::string low = trim_copy(card_label);
    for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    const char* skip[] = {"pispbe", "rp1-cfe", "bcm2835", "unicam", "rpi-hevc", "hevc-dec", "codec", "isp"};
    for (const char* tok : skip) {
        if (low.find(tok) != std::string::npos) return false;
    }
    std::string idx = trim_copy(idx_text);
    if (!idx.empty() && idx != "0") return false;
    return dev_name.rfind("video", 0) == 0;
}

std::pair<bool, std::vector<CameraMode>> parse_v4l2_formats_ext(const std::string& raw_text) {
    std::string cur_fmt;
    std::optional<std::pair<int, int>> cur_size;
    std::map<std::string, std::map<std::pair<int, int>, double>> per_fmt;

    std::regex re_fmt(R"(\[\d+\]:\s*'([^']+)')");
    std::regex re_sz(R"(Size:\s*Discrete\s*(\d+)x(\d+))");
    std::regex re_fps(R"(\((\d+(?:\.\d+)?)\s*fps\))");

    std::istringstream iss(raw_text);
    std::string line;
    while (std::getline(iss, line)) {
        std::smatch m;
        if (std::regex_search(line, m, re_fmt)) {
            cur_fmt = m[1].str();
            for (char& c : cur_fmt) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
            cur_size.reset();
            per_fmt[cur_fmt];
            continue;
        }
        if (!cur_fmt.empty() && std::regex_search(line, m, re_sz)) {
            cur_size = std::make_pair(std::stoi(m[1].str()), std::stoi(m[2].str()));
            if (per_fmt[cur_fmt].find(*cur_size) == per_fmt[cur_fmt].end()) {
                per_fmt[cur_fmt][*cur_size] = 15.0;
            }
            continue;
        }
        if (!cur_fmt.empty() && cur_size.has_value() && std::regex_search(line, m, re_fps)) {
            double fps = std::stod(m[1].str());
            if (fps > per_fmt[cur_fmt][*cur_size]) per_fmt[cur_fmt][*cur_size] = fps;
        }
    }

    bool has_mjpg = !per_fmt["MJPG"].empty();
    auto chosen = has_mjpg ? per_fmt["MJPG"] : per_fmt["YUYV"];
    if (chosen.empty()) {
        for (const auto& kv : per_fmt) {
            if (!kv.second.empty()) { chosen = kv.second; break; }
        }
    }
    std::vector<CameraMode> modes;
    for (const auto& kv : chosen) {
        modes.push_back(CameraMode{kv.first.first, kv.first.second, kv.second});
    }
    std::sort(modes.begin(), modes.end(), [](const CameraMode& a, const CameraMode& b) {
        long pa = static_cast<long>(a.width) * a.height;
        long pb = static_cast<long>(b.width) * b.height;
        if (pa != pb) return pa < pb;
        return a.width < b.width;
    });
    return {has_mjpg, std::move(modes)};
}

std::tuple<int, int, double> select_best_mode(const std::vector<CameraMode>& modes,
                                              int req_w, int req_h, double req_fps) {
    req_w = std::max(160, req_w);
    req_h = std::max(120, req_h);
    req_fps = std::max(1.0, std::min(60.0, req_fps));
    if (modes.empty()) return {req_w, req_h, std::min(30.0, req_fps)};
    for (const auto& m : modes) {
        if (m.width == req_w && m.height == req_h) {
            return {m.width, m.height, std::min(req_fps, std::max(1.0, m.max_fps))};
        }
    }
    auto best = std::min_element(modes.begin(), modes.end(), [&](const CameraMode& a, const CameraMode& b) {
        auto score = [&](const CameraMode& m) {
            return std::abs(m.width - req_w) * 10.0 + std::abs(m.height - req_h) * 10.0 +
                   std::abs(m.width * m.height - req_w * req_h) * 0.001;
        };
        return score(a) < score(b);
    });
    return {best->width, best->height, std::min(req_fps, std::max(1.0, best->max_fps))};
}

static std::vector<CameraDescriptor> probe_uvc_cameras() {
    std::vector<CameraDescriptor> found;
    std::error_code ec;
    if (!fs::exists("/sys/class/video4linux", ec)) return found;
    std::vector<std::string> entries;
    for (const auto& e : fs::directory_iterator("/sys/class/video4linux", ec)) {
        std::string n = e.path().filename().string();
        if (n.rfind("video", 0) == 0) entries.push_back(n);
    }
    auto dev_num = [](const std::string& n) -> int {
        try { return std::stoi(n.substr(5)); } catch (...) { return 9999; }
    };
    std::sort(entries.begin(), entries.end(), [&](const std::string& a, const std::string& b) {
        return dev_num(a) < dev_num(b);
    });

    std::string v4l2_bin = find_in_path("v4l2-ctl");
    for (const auto& base : entries) {
        std::string dev_path = "/dev/" + base;
        if (!fs::exists(dev_path, ec)) continue;
        std::string card_name, idx_text = "0";
        {
            std::ifstream f("/sys/class/video4linux/" + base + "/name");
            std::getline(f, card_name);
        }
        {
            std::ifstream f("/sys/class/video4linux/" + base + "/index");
            if (f.is_open()) std::getline(f, idx_text);
        }
        if (!sysfs_v4l2_ok(base, card_name, idx_text)) continue;

        bool has_mjpg = false;
        std::vector<CameraMode> modes;
        if (!v4l2_bin.empty()) {
            std::string out = run_capture({v4l2_bin, "-d", dev_path, "--list-formats-ext"});
            auto parsed = parse_v4l2_formats_ext(out);
            has_mjpg = parsed.first;
            modes = std::move(parsed.second);
        }
        if (modes.empty()) continue;
        size_t colon = card_name.find(':');
        std::string clean_name = trim_copy(colon == std::string::npos ? card_name : card_name.substr(0, colon));
        if (clean_name.empty()) clean_name = base;
        found.push_back(CameraDescriptor{"uvc", dev_path, clean_name, has_mjpg, std::move(modes)});
    }
    return found;
}

static std::vector<CameraDescriptor> probe_csi_cameras() {
    std::vector<CameraDescriptor> found;
    std::string cmd = find_in_path("rpicam-hello");
    if (cmd.empty()) cmd = find_in_path("libcamera-hello");
    if (cmd.empty()) return found;
    std::string out = run_capture({cmd, "--list-cameras"});
    std::vector<CameraMode> default_modes = {
        {640, 480, 30.0}, {1280, 720, 30.0}, {1640, 1232, 30.0}, {1920, 1080, 30.0},
    };
    std::regex re_cam(R"(^\s*(\d+)\s*:\s*([^(\[]+))");
    std::istringstream iss(out);
    std::string line;
    while (std::getline(iss, line)) {
        std::smatch m;
        if (std::regex_search(line, m, re_cam)) {
            int idx = std::stoi(m[1].str());
            std::string model = trim_copy(m[2].str());
            found.push_back(CameraDescriptor{"csi", "csi:" + std::to_string(idx), model, true, default_modes});
        }
    }
    return found;
}

std::vector<CameraDescriptor> discover_cameras() {
    auto out = probe_csi_cameras();
    auto uvc = probe_uvc_cameras();
    out.insert(out.end(), std::make_move_iterator(uvc.begin()), std::make_move_iterator(uvc.end()));
    return out;
}

std::optional<CameraDescriptor> resolve_camera_selection(const std::string& req_spec,
                                                         const std::vector<CameraDescriptor>& discovered,
                                                         int auto_index) {
    std::string spec = trim_copy(req_spec);
    if (spec.empty()) return std::nullopt;
    std::string low = spec;
    for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (low == "none") return std::nullopt;
    if (low == "auto") {
        if (auto_index >= 0 && static_cast<size_t>(auto_index) < discovered.size()) {
            return discovered[static_cast<size_t>(auto_index)];
        }
        return std::nullopt;
    }
    std::error_code ec;
    for (const auto& cam : discovered) {
        if (cam.device == spec) return cam;
        auto ca = fs::canonical(cam.device, ec);
        auto cb = fs::canonical(spec, ec);
        if (!ec && ca == cb) return cam;
    }
    if (spec.rfind("/dev/video", 0) == 0 && fs::exists(spec, ec)) {
        return CameraDescriptor{
            "uvc", spec, fs::path(spec).filename().string(), true,
            {{640, 480, 30.0}, {1280, 720, 30.0}},
        };
    }
    return std::nullopt;
}

V4l2MmapMjpegStream::V4l2MmapMjpegStream(const std::string& dev_path, int width, int height, double fps)
    : dev_path_(dev_path), width_(width), height_(height), fps_(fps) {
    fd_ = ::open(dev_path_.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) throw std::runtime_error("Failed opening V4L2 device " + dev_path_);
    try {
        configure();
    } catch (...) {
        close();
        throw;
    }
}

V4l2MmapMjpegStream::~V4l2MmapMjpegStream() { close(); }

void V4l2MmapMjpegStream::configure() {
    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = static_cast<uint32_t>(width_);
    fmt.fmt.pix.height = static_cast<uint32_t>(height_);
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    fmt.fmt.pix.field = V4L2_FIELD_ANY;
    if (::ioctl(fd_, VIDIOC_S_FMT, &fmt) != 0) throw std::runtime_error("VIDIOC_S_FMT failed");
    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) {
        throw std::runtime_error(dev_path_ + " rejected MJPG pixel format");
    }
    width_ = static_cast<int>(fmt.fmt.pix.width);
    height_ = static_cast<int>(fmt.fmt.pix.height);

    v4l2_control ctrl{};
    ctrl.id = V4L2_CID_EXPOSURE_AUTO_PRIORITY;
    ctrl.value = 0;
    ::ioctl(fd_, VIDIOC_S_CTRL, &ctrl);

    v4l2_streamparm parm{};
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = std::max(1, static_cast<int>(std::llround(fps_)));
    ::ioctl(fd_, VIDIOC_S_PARM, &parm);

    v4l2_requestbuffers req{};
    req.count = 3;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(fd_, VIDIOC_REQBUFS, &req) != 0 || req.count < 1) {
        throw std::runtime_error("VIDIOC_REQBUFS failed");
    }

    for (uint32_t i = 0; i < req.count; ++i) {
        v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (::ioctl(fd_, VIDIOC_QUERYBUF, &buf) != 0) throw std::runtime_error("VIDIOC_QUERYBUF failed");
        void* ptr = ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buf.m.offset);
        if (ptr == MAP_FAILED) throw std::runtime_error("V4L2 mmap failed");
        buffers_.push_back({ptr, buf.length});
        if (::ioctl(fd_, VIDIOC_QBUF, &buf) != 0) throw std::runtime_error("VIDIOC_QBUF failed");
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (::ioctl(fd_, VIDIOC_STREAMON, &type) != 0) throw std::runtime_error("VIDIOC_STREAMON failed");
    streaming_ = true;
}

bool V4l2MmapMjpegStream::read_frame(std::vector<uint8_t>& out_jpeg, double timeout_s) {
    if (fd_ < 0 || !streaming_) return false;
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(fd_, &rfds);
    timeval tv{};
    tv.tv_sec = static_cast<time_t>(timeout_s);
    tv.tv_usec = static_cast<suseconds_t>((timeout_s - tv.tv_sec) * 1e6);
    if (::select(fd_ + 1, &rfds, nullptr, nullptr, &tv) <= 0 || !FD_ISSET(fd_, &rfds)) return false;

    v4l2_buffer dq{};
    dq.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    dq.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(fd_, VIDIOC_DQBUF, &dq) != 0) return false;
    bool valid = false;
    if (dq.index < buffers_.size() && dq.bytesused >= 16) {
        const uint8_t* ptr = static_cast<const uint8_t*>(buffers_[dq.index].ptr);
        if (ptr[0] == 0xFF && ptr[1] == 0xD8) {
            out_jpeg.assign(ptr, ptr + dq.bytesused);
            valid = true;
        }
    }
    ::ioctl(fd_, VIDIOC_QBUF, &dq);
    return valid;
}

void V4l2MmapMjpegStream::close() {
    if (streaming_ && fd_ >= 0) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ::ioctl(fd_, VIDIOC_STREAMOFF, &type);
        streaming_ = false;
    }
    for (auto& b : buffers_) {
        if (b.ptr && b.ptr != MAP_FAILED) ::munmap(b.ptr, b.length);
    }
    buffers_.clear();
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

RpicamMjpegStream::RpicamMjpegStream(int cam_index, int width, int height, double fps, int quality)
    : width_(width), height_(height), fps_(fps) {
    std::string vid_bin = find_in_path("rpicam-vid");
    if (vid_bin.empty()) vid_bin = find_in_path("libcamera-vid");
    if (vid_bin.empty()) throw std::runtime_error("Neither rpicam-vid nor libcamera-vid found");

    int pipefd[2]{-1, -1};
    if (::pipe(pipefd) != 0) throw std::runtime_error("pipe() failed");
    pid_t pid = ::fork();
    if (pid == 0) {
        ::close(pipefd[0]);
        ::dup2(pipefd[1], STDOUT_FILENO);
        ::close(pipefd[1]);
        int devnull = ::open("/dev/null", O_WRONLY);
        if (devnull >= 0) { ::dup2(devnull, STDERR_FILENO); ::close(devnull); }
        std::string s_idx = std::to_string(cam_index);
        std::string s_q = std::to_string(std::max(20, std::min(95, quality)));
        std::string s_w = std::to_string(width_);
        std::string s_h = std::to_string(height_);
        std::string s_fps = std::to_string(std::max(1, static_cast<int>(std::llround(fps_))));
        const char* argv[] = {
            vid_bin.c_str(), "--camera", s_idx.c_str(), "-n", "--codec", "mjpeg",
            "--quality", s_q.c_str(), "--width", s_w.c_str(), "--height", s_h.c_str(),
            "--framerate", s_fps.c_str(), "-t", "0", "-o", "-", nullptr
        };
        ::execv(vid_bin.c_str(), const_cast<char* const*>(argv));
        _exit(127);
    }
    ::close(pipefd[1]);
    if (pid < 0) { ::close(pipefd[0]); throw std::runtime_error("fork() failed"); }
    pid_ = pid;
    pipe_fd_ = pipefd[0];
    reader_thread_ = std::thread(&RpicamMjpegStream::reader_loop, this);
}

RpicamMjpegStream::~RpicamMjpegStream() { close(); }

void RpicamMjpegStream::reader_loop() {
    std::vector<uint8_t> buf;
    uint8_t chunk[32768];
    while (!stop_.load()) {
        ssize_t n = ::read(pipe_fd_, chunk, sizeof(chunk));
        if (n <= 0) break;
        buf.insert(buf.end(), chunk, chunk + n);
        while (buf.size() >= 4) {
            size_t soi = buf.size();
            for (size_t i = 0; i + 1 < buf.size(); ++i) {
                if (buf[i] == 0xFF && buf[i + 1] == 0xD8) { soi = i; break; }
            }
            if (soi == buf.size()) { buf.clear(); break; }
            if (soi > 0) buf.erase(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(soi));
            size_t eoi = buf.size();
            for (size_t i = 2; i + 1 < buf.size(); ++i) {
                if (buf[i] == 0xFF && buf[i + 1] == 0xD9) { eoi = i; break; }
            }
            if (eoi == buf.size()) break;
            std::vector<uint8_t> frame(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(eoi + 2));
            buf.erase(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(eoi + 2));
            {
                std::lock_guard<std::mutex> lk(mtx_);
                latest_ = std::move(frame);
            }
            cond_.notify_all();
        }
    }
}

bool RpicamMjpegStream::read_frame(std::vector<uint8_t>& out_jpeg, double timeout_s) {
    std::unique_lock<std::mutex> lk(mtx_);
    if (latest_.empty()) {
        cond_.wait_for(lk, std::chrono::duration<double>(timeout_s), [&] { return !latest_.empty() || stop_.load(); });
    }
    if (latest_.empty()) return false;
    out_jpeg = std::move(latest_);
    latest_.clear();
    return true;
}

void RpicamMjpegStream::close() {
    stop_.store(true);
    cond_.notify_all();
    if (pid_ > 0) {
        ::kill(pid_, SIGTERM);
        int st = 0;
        ::waitpid(pid_, &st, 0);
        pid_ = -1;
    }
    if (pipe_fd_ >= 0) { ::close(pipe_fd_); pipe_fd_ = -1; }
    if (reader_thread_.joinable()) reader_thread_.join();
}

OpenStreamResult open_camera_stream(const CameraDescriptor& desc, int width, int height, double fps, int quality) {
    auto [sw, sh, sfps] = select_best_mode(desc.modes, width, height, fps);
    if (desc.kind == "csi") {
        int idx = 0;
        size_t pos = desc.device.find(':');
        if (pos != std::string::npos) {
            try { idx = std::stoi(desc.device.substr(pos + 1)); } catch (...) {}
        }
        auto s = std::make_unique<RpicamMjpegStream>(idx, sw, sh, sfps, quality);
        return {std::move(s), sw, sh, sfps};
    }
    auto s = std::make_unique<V4l2MmapMjpegStream>(desc.device, sw, sh, sfps);
    int aw = s->width(), ah = s->height();
    return {std::move(s), aw, ah, sfps};
}

RpiAutoVideoRecorder::RpiAutoVideoRecorder(const std::string& out_dir,
                                           double segment_s,
                                           int min_free_mb,
                                           double fps,
                                           std::shared_ptr<RpiActivityLogger> activity_logger)
    : out_dir_((out_dir.empty() ? default_evidence_dir() : out_dir) + "/Videos"),
      segment_s_(std::max(30.0, segment_s)),
      min_free_bytes_(static_cast<uint64_t>(std::max(64, min_free_mb)) * 1024ULL * 1024ULL),
      fps_(std::max(1.0, fps)),
      activity_logger_(std::move(activity_logger)) {
    auto env_map = load_companion_env();
    std::string val = trim_copy(get_env_setting(env_map, "ISDC_AUTO_REC", "1"));
    for (char& c : val) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    enabled = (val != "0" && val != "false" && val != "no");
}

RpiAutoVideoRecorder::~RpiAutoVideoRecorder() { close(); }

bool RpiAutoVideoRecorder::has_disk_space(double now_s) {
    if (last_space_check_ > 0.0 && (now_s - last_space_check_) < 10.0) return !disk_low_;
    last_space_check_ = now_s;
    std::error_code ec;
    fs::create_directories(out_dir_, ec);
    auto sp = fs::space(out_dir_, ec);
    if (ec) return false;
    disk_low_ = sp.available < min_free_bytes_;
    return !disk_low_;
}

void RpiAutoVideoRecorder::open_segment(int width, int height, double fps, double now_s) {
    std::error_code ec;
    fs::create_directories(out_dir_, ec);
    width_ = width;
    height_ = height;
    fps_ = std::max(1.0, fps);
    started_at_ = now_s;
    auto ist = format_ist_now();

    std::string ff = find_in_path("ffmpeg");
    if (!ff.empty()) {
        std::string mp4_path = out_dir_ + "/Video_" + ist.tag + ".mp4";
        int pipefd[2]{-1, -1};
        if (::pipe(pipefd) == 0) {
            pid_t pid = ::fork();
            if (pid == 0) {
                ::close(pipefd[1]);
                ::dup2(pipefd[0], STDIN_FILENO);
                ::close(pipefd[0]);
                int dn = ::open("/dev/null", O_WRONLY);
                if (dn >= 0) { ::dup2(dn, STDOUT_FILENO); ::dup2(dn, STDERR_FILENO); ::close(dn); }
                char fps_s[32];
                std::snprintf(fps_s, sizeof(fps_s), "%.1f", fps_);
                const char* argv[] = {
                    ff.c_str(), "-y", "-loglevel", "error", "-f", "image2pipe", "-vcodec", "mjpeg",
                    "-framerate", fps_s, "-i", "-", "-c:v", "libx264", "-preset", "veryfast",
                    "-crf", "23", "-tune", "zerolatency", "-g", "30", "-pix_fmt", "yuv420p",
                    "-movflags", "+frag_keyframe+empty_moov+default_base_moof", mp4_path.c_str(), nullptr
                };
                ::execv(ff.c_str(), const_cast<char* const*>(argv));
                _exit(127);
            }
            ::close(pipefd[0]);
            if (pid > 0) {
                ff_pid_ = pid;
                ff_stdin_fd_ = pipefd[1];
                current_path = mp4_path;
                std::printf("[ISDC-REC] Auto H.264 MP4 started -> %s\n", mp4_path.c_str());
                std::fflush(stdout);
                if (activity_logger_) {
                    char det[512];
                    std::snprintf(det, sizeof(det), "{\"path\":\"%s\",\"format\":\"mp4\",\"width\":%d,\"height\":%d,\"fps\":%.1f}",
                                  json_escape(mp4_path).c_str(), width_, height_, fps_);
                    LogOptions opt; opt.now_s = now_s; opt.details_json = det;
                    activity_logger_->log("CAMERA", "INTERNAL", "AUTO_REC", "VIDEO_SEG_START",
                                         "Started H.264 MP4 recording -> " + fs::path(mp4_path).filename().string(), opt);
                }
                return;
            }
            ::close(pipefd[1]);
        }
    }

    // Zero-dependency RIFF MJPEG .avi fallback
    std::string avi_path = out_dir_ + "/Video_" + ist.tag + ".avi";
    avi_fp_.open(avi_path, std::ios::binary | std::ios::out | std::ios::trunc);
    if (!avi_fp_.is_open()) return;

    uint32_t usec = static_cast<uint32_t>(std::llround(1000000.0 / fps_));
    uint32_t rate = static_cast<uint32_t>(std::llround(fps_ * 1000.0));
    avi_fp_.write("RIFF\0\0\0\0AVI LIST\xc0\0\0\0hdrlavih\x38\0\0\0", 32);
    uint32_t avih[14] = {usec, 0, 0, 0x10, 0, 0, 1, 0, static_cast<uint32_t>(width_), static_cast<uint32_t>(height_), 0, 0, 0, 0};
    avi_fp_.write(reinterpret_cast<const char*>(avih), sizeof(avih));
    avi_fp_.write("LIST\x74\0\0\0strlstrh\x38\0\0\0vidsMJPG", 28);
    uint32_t strh[12] = {0, 0, 0, 1000, rate, 0, 0, 0, 10000, 0, 0, 0};
    avi_fp_.write(reinterpret_cast<const char*>(strh), sizeof(strh));
    avi_fp_.write("strf\x28\0\0\0", 8);
    uint32_t biSize = 40;
    int32_t biW = width_, biH = height_;
    uint16_t biPlanes = 1, biBpp = 24;
    uint32_t biSzImg = static_cast<uint32_t>(width_ * height_ * 3);
    write_stream_le(avi_fp_, biSize);
    write_stream_le(avi_fp_, biW);
    write_stream_le(avi_fp_, biH);
    write_stream_le(avi_fp_, biPlanes);
    write_stream_le(avi_fp_, biBpp);
    avi_fp_.write("MJPG", 4);
    write_stream_le(avi_fp_, biSzImg);
    uint32_t z4[4]{};
    avi_fp_.write(reinterpret_cast<const char*>(z4), sizeof(z4));
    avi_fp_.write("LIST\0\0\0\0movi", 12);

    avi_idx_.clear();
    avi_movi_bytes_ = 0;
    current_path = avi_path;
    std::printf("[ISDC-REC] Auto AVI MJPEG started -> %s\n", avi_path.c_str());
    std::fflush(stdout);
    if (activity_logger_) {
        char det[512];
        std::snprintf(det, sizeof(det), "{\"path\":\"%s\",\"format\":\"avi\",\"width\":%d,\"height\":%d,\"fps\":%.1f}",
                      json_escape(avi_path).c_str(), width_, height_, fps_);
        LogOptions opt; opt.now_s = now_s; opt.details_json = det;
        activity_logger_->log("CAMERA", "INTERNAL", "AUTO_REC", "VIDEO_SEG_START",
                             "Started AVI MJPEG recording -> " + fs::path(avi_path).filename().string(), opt);
    }
}

void RpiAutoVideoRecorder::write_frame(const uint8_t* jpeg, size_t len, int width, int height, double fps, double now_s) {
    if (!enabled || !jpeg || len == 0) return;
    if (!has_disk_space(now_s)) { close(); return; }
    if ((ff_pid_ <= 0 && !avi_fp_.is_open()) || (now_s - started_at_) >= segment_s_) {
        close();
        open_segment(width, height, fps, now_s);
    }
    if (ff_stdin_fd_ >= 0) {
        ssize_t wr = ::write(ff_stdin_fd_, jpeg, len);
        if (wr != static_cast<ssize_t>(len)) close();
        return;
    }
    if (avi_fp_.is_open()) {
        uint32_t n = static_cast<uint32_t>(len);
        uint32_t pad = n & 1U;
        uint32_t ofs = 4U + avi_movi_bytes_;
        avi_fp_.write("00dc", 4);
        write_stream_le(avi_fp_, n);
        avi_fp_.write(reinterpret_cast<const char*>(jpeg), static_cast<std::streamsize>(len));
        if (pad) avi_fp_.put('\0');
        avi_movi_bytes_ += 8U + n + pad;
        avi_idx_.emplace_back(ofs, n);
    }
}

void RpiAutoVideoRecorder::close() {
    std::string closed_path = (ff_pid_ > 0 || avi_fp_.is_open()) ? current_path : "";
    if (ff_stdin_fd_ >= 0) { ::close(ff_stdin_fd_); ff_stdin_fd_ = -1; }
    if (ff_pid_ > 0) {
        int st = 0;
        ::waitpid(ff_pid_, &st, 0);
        ff_pid_ = -1;
    }
    if (avi_fp_.is_open()) {
        uint32_t frames = static_cast<uint32_t>(avi_idx_.size());
        uint32_t idx1_sz = frames * 16U;
        avi_fp_.write("idx1", 4);
        write_stream_le(avi_fp_, idx1_sz);
        for (const auto& [ofs, sz] : avi_idx_) {
            avi_fp_.write("00dc", 4);
            uint32_t fl = 0x10U;
            write_stream_le(avi_fp_, fl);
            write_stream_le(avi_fp_, ofs);
            write_stream_le(avi_fp_, sz);
        }
        double elapsed = std::max(0.1, monotonic_sec() - started_at_);
        double avg_fps = std::max(1.0, std::min(120.0, frames / elapsed));
        uint32_t usec = static_cast<uint32_t>(std::llround(1000000.0 / avg_fps));
        uint32_t movi_sz = 4U + avi_movi_bytes_;
        uint32_t pos = static_cast<uint32_t>(avi_fp_.tellp());
        uint32_t riff_sz = pos - 8U;
        avi_fp_.flush();
        avi_fp_.seekp(4); write_stream_le(avi_fp_, riff_sz);
        avi_fp_.seekp(32); write_stream_le(avi_fp_, usec);
        avi_fp_.seekp(48); write_stream_le(avi_fp_, frames);
        avi_fp_.seekp(124); write_stream_le(avi_fp_, static_cast<uint32_t>(std::llround(avg_fps * 1000.0)));
        avi_fp_.seekp(132); write_stream_le(avi_fp_, frames);
        avi_fp_.seekp(static_cast<std::streamoff>(pos - idx1_sz - 8U - movi_sz));
        write_stream_le(avi_fp_, movi_sz);
        avi_fp_.flush();
        avi_fp_.close();
        avi_idx_.clear();
    }
    if (!closed_path.empty() && activity_logger_) {
        LogOptions opt;
        opt.details_json = "{\"path\":\"" + json_escape(closed_path) + "\"}";
        activity_logger_->log("CAMERA", "INTERNAL", "AUTO_REC", "VIDEO_SEG_STOP",
                             "Closed video segment -> " + fs::path(closed_path).filename().string(), opt);
        current_path.clear();
    }
}

PeerRegistry::PeerRegistry(double ttl_s, const std::vector<std::string>& static_targets)
    : ttl_s_(std::max(2.0, ttl_s)) {
    for (const auto& s : static_targets) {
        std::string t = trim_copy(s);
        if (!t.empty()) static_targets_.push_back(t);
    }
}

bool PeerRegistry::touch(const std::string& ip, std::optional<double> now_s) {
    if (ip.empty() || ip.rfind("127.", 0) == 0 || ip.rfind("169.254.", 0) == 0) return false;
    double t = now_s.value_or(monotonic_sec());
    bool is_new = (seen_.find(ip) == seen_.end());
    seen_[ip] = t;
    return is_new;
}

std::vector<std::string> PeerRegistry::active(std::optional<double> now_s) {
    double t = now_s.value_or(monotonic_sec());
    for (auto it = seen_.begin(); it != seen_.end();) {
        if ((t - it->second) > ttl_s_) it = seen_.erase(it);
        else ++it;
    }
    std::vector<std::pair<std::string, double>> items(seen_.begin(), seen_.end());
    std::sort(items.begin(), items.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    std::vector<std::string> ordered;
    for (const auto& kv : items) ordered.push_back(kv.first);
    for (const auto& sip : static_targets_) {
        if (std::find(ordered.begin(), ordered.end(), sip) == ordered.end()) ordered.push_back(sip);
    }
    return ordered;
}

std::vector<std::vector<uint8_t>> build_isdc_chunks(const uint8_t* raw_jpeg, size_t len,
                                                    uint32_t frame_seq, size_t chunk_sz) {
    size_t step = std::max<size_t>(256, std::min<size_t>(1400, chunk_sz));
    size_t total = std::max<size_t>(1, (len + step - 1) / step);
    std::vector<std::vector<uint8_t>> out;
    out.reserve(total);
    for (size_t idx = 0; idx < total; ++idx) {
        size_t ofs = idx * step;
        size_t part_len = (ofs < len) ? std::min(step, len - ofs) : 0;
        std::vector<uint8_t> pkt;
        pkt.reserve(12 + part_len);
        pkt.insert(pkt.end(), {'I', 'S', 'D', 'C'});
        write_le(pkt, frame_seq);
        write_le(pkt, static_cast<uint16_t>(idx));
        write_le(pkt, static_cast<uint16_t>(total));
        if (part_len > 0) pkt.insert(pkt.end(), raw_jpeg + ofs, raw_jpeg + ofs + part_len);
        out.push_back(std::move(pkt));
    }
    return out;
}

std::vector<std::string> local_ipv4_bcasts() {
    std::vector<std::string> bcasts;
    ifaddrs* ifap = nullptr;
    if (::getifaddrs(&ifap) != 0 || !ifap) return bcasts;
    for (ifaddrs* ifa = ifap; ifa != nullptr; ifa = ifa->ifa_next) {
        if (!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET) continue;
        if (!(ifa->ifa_flags & IFF_UP) || (ifa->ifa_flags & IFF_LOOPBACK)) continue;
        if (!(ifa->ifa_flags & IFF_BROADCAST) || !ifa->ifa_broadaddr) continue;
        auto* sin = reinterpret_cast<sockaddr_in*>(ifa->ifa_broadaddr);
        char ip[INET_ADDRSTRLEN]{};
        if (inet_ntop(AF_INET, &sin->sin_addr, ip, sizeof(ip))) {
            std::string s(ip);
            if (s != "0.0.0.0" && s != "127.255.255.255" &&
                std::find(bcasts.begin(), bcasts.end(), s) == bcasts.end()) {
                bcasts.push_back(std::move(s));
            }
        }
    }
    ::freeifaddrs(ifap);
    return bcasts;
}

void disable_usb_autosuspend_runtime() {
    std::error_code ec;
    if (!fs::exists("/sys/bus/usb/devices", ec)) return;
    for (const auto& entry : fs::directory_iterator("/sys/bus/usb/devices", ec)) {
        fs::path ctrl = entry.path() / "power" / "control";
        if (fs::exists(ctrl, ec)) {
            std::ofstream f(ctrl);
            if (f.is_open()) f << "on";
        }
    }
}

}  // namespace isdc
