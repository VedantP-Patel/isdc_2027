#pragma once

#include "activity_logger.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

namespace isdc {

struct CameraMode {
    int width = 640;
    int height = 480;
    double max_fps = 30.0;
};

struct CameraDescriptor {
    std::string kind;   // "uvc" or "csi"
    std::string device; // "/dev/video0" or "csi:0"
    std::string name;
    bool has_mjpg = false;
    std::vector<CameraMode> modes;
};

bool sysfs_v4l2_ok(const std::string& dev_name, const std::string& card_label, const std::string& idx_text);
std::pair<bool, std::vector<CameraMode>> parse_v4l2_formats_ext(const std::string& raw_text);
std::tuple<int, int, double> select_best_mode(const std::vector<CameraMode>& modes,
                                              int req_w, int req_h, double req_fps);
std::vector<CameraDescriptor> discover_cameras();
std::optional<CameraDescriptor> resolve_camera_selection(const std::string& req_spec,
                                                         const std::vector<CameraDescriptor>& discovered,
                                                         int auto_index);

class ICameraStream {
public:
    virtual ~ICameraStream() = default;
    virtual int width() const = 0;
    virtual int height() const = 0;
    virtual double fps() const = 0;
    virtual bool read_frame(std::vector<uint8_t>& out_jpeg, double timeout_s = 0.25) = 0;
    virtual void close() = 0;
};

class V4l2MmapMjpegStream : public ICameraStream {
public:
    V4l2MmapMjpegStream(const std::string& dev_path, int width, int height, double fps);
    ~V4l2MmapMjpegStream() override;

    int width() const override { return width_; }
    int height() const override { return height_; }
    double fps() const override { return fps_; }
    bool read_frame(std::vector<uint8_t>& out_jpeg, double timeout_s = 0.25) override;
    void close() override;

private:
    void configure();
    struct MmapBuf { void* ptr = nullptr; size_t length = 0; };

    std::string dev_path_;
    int width_;
    int height_;
    double fps_;
    int fd_ = -1;
    bool streaming_ = false;
    std::vector<MmapBuf> buffers_;
};

class RpicamMjpegStream : public ICameraStream {
public:
    RpicamMjpegStream(int cam_index, int width, int height, double fps, int quality = 65);
    ~RpicamMjpegStream() override;

    int width() const override { return width_; }
    int height() const override { return height_; }
    double fps() const override { return fps_; }
    bool read_frame(std::vector<uint8_t>& out_jpeg, double timeout_s = 0.25) override;
    void close() override;

private:
    void reader_loop();

    int width_;
    int height_;
    double fps_;
    pid_t pid_ = -1;
    int pipe_fd_ = -1;
    std::atomic<bool> stop_{false};
    std::mutex mtx_;
    std::condition_variable cond_;
    std::vector<uint8_t> latest_;
    std::thread reader_thread_;
};

struct OpenStreamResult {
    std::unique_ptr<ICameraStream> stream;
    int width = 0;
    int height = 0;
    double fps = 0.0;
};

OpenStreamResult open_camera_stream(const CameraDescriptor& desc, int width, int height, double fps, int quality = 55);

class RpiAutoVideoRecorder {
public:
    explicit RpiAutoVideoRecorder(const std::string& out_dir = "",
                                  double segment_s = 600.0,
                                  int min_free_mb = 512,
                                  double fps = 15.0,
                                  std::shared_ptr<RpiActivityLogger> activity_logger = nullptr);
    ~RpiAutoVideoRecorder();

    void write_frame(const uint8_t* jpeg, size_t len, int width, int height, double fps, double now_s);
    void close();

    bool enabled = true;
    std::string current_path;

private:
    bool has_disk_space(double now_s);
    void open_segment(int width, int height, double fps, double now_s);

    std::string out_dir_;
    double segment_s_;
    uint64_t min_free_bytes_;
    double fps_;
    std::shared_ptr<RpiActivityLogger> activity_logger_;
    pid_t ff_pid_ = -1;
    int ff_stdin_fd_ = -1;
    std::ofstream avi_fp_;
    std::vector<std::pair<uint32_t, uint32_t>> avi_idx_;
    uint32_t avi_movi_bytes_ = 0;
    int width_ = 640;
    int height_ = 480;
    double started_at_ = 0.0;
    double last_space_check_ = 0.0;
    bool disk_low_ = false;
};

class PeerRegistry {
public:
    PeerRegistry(double ttl_s = 12.0, const std::vector<std::string>& static_targets = {});

    bool touch(const std::string& ip, std::optional<double> now_s = std::nullopt);
    std::vector<std::string> active(std::optional<double> now_s = std::nullopt);

private:
    double ttl_s_;
    std::vector<std::string> static_targets_;
    std::map<std::string, double> seen_;
};

std::vector<std::vector<uint8_t>> build_isdc_chunks(const uint8_t* raw_jpeg, size_t len,
                                                    uint32_t frame_seq, size_t chunk_sz = 1280);
std::vector<std::string> local_ipv4_bcasts();
void disable_usb_autosuspend_runtime();

}  // namespace isdc
