#include "guideusb2/camera.hpp"

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

#include <libusb-1.0/libusb.h>

#include "frame_parser.hpp"
#include "transport_uvc.hpp"

namespace guideusb2 {

namespace {
std::string format_address(libusb_device* dev) {
    uint8_t bus = libusb_get_bus_number(dev);
    uint8_t port_path[8];
    int n = libusb_get_port_numbers(dev, port_path, sizeof(port_path));
    std::string s = std::to_string(bus) + "-";
    for (int i = 0; i < n; ++i) {
        if (i) s += '.';
        s += std::to_string(port_path[i]);
    }
    return s;
}
}  // namespace

struct Camera::Impl {
    UvcTransport          transport;
    FrameParser           parser;
    std::unique_ptr<Serial> serial;
    FrameCallback         on_frame;
    StatusCallback        on_status;
    std::atomic<bool>     streaming{false};

    // Stats.
    mutable std::mutex    stats_mu;
    uint64_t              frame_count = 0;
    Frame::clock::time_point last_fps_tick{};
    uint64_t              last_count_at_tick = 0;
    double                fps_ema = 0.0;

    Impl(int w, int h, VideoMode mode) : parser(w, h, mode) {}
};

std::vector<std::string> Camera::enumerate(uint16_t vid, uint16_t pid) {
    libusb_context* ctx = nullptr;
    if (libusb_init(&ctx) != 0) return {};

    libusb_device** list = nullptr;
    ssize_t n = libusb_get_device_list(ctx, &list);
    std::vector<std::string> out;
    for (ssize_t i = 0; n > 0 && i < n; ++i) {
        libusb_device_descriptor d{};
        if (libusb_get_device_descriptor(list[i], &d) < 0) continue;
        if (d.idVendor == vid && d.idProduct == pid) {
            out.push_back(format_address(list[i]));
        }
    }
    if (list) libusb_free_device_list(list, 1);
    libusb_exit(ctx);
    return out;
}

Camera::Camera(DeviceInfo info)
    : impl_(std::make_unique<Impl>(info.resolution.width,
                                   info.resolution.height,
                                   info.video_mode)),
      info_(std::move(info))
{
    // Serial first: callers typically configure_thermography() before
    // they start streaming. We delay the USB UVC probe/commit until
    // start() so that any CMOS-content change made via the serial side
    // happens before the camera negotiates a stream format — otherwise
    // the camera silently stops sending bulk data after the CMOS change.
    if (!info_.serial_port.empty()) {
        impl_->serial = std::make_unique<Serial>(info_.serial_port);
    }
}

Camera::~Camera() {
    try { stop(); } catch (...) {}
}

Serial& Camera::serial() {
    if (!impl_->serial) {
        throw Error(ErrorCode::NotConnected,
                    "serial channel not configured (DeviceInfo::serial_port empty)");
    }
    return *impl_->serial;
}

void Camera::start(FrameCallback on_frame, StatusCallback on_status) {
    if (impl_->streaming.exchange(true)) return;

    impl_->on_frame  = std::move(on_frame);
    impl_->on_status = std::move(on_status);
    // last_fps_tick is set lazily on the first delivered frame — initialising
    // here would charge the transport ramp-up (kernel detach + UVC probe/commit,
    // ~0.8 s) to the first measurement window and pull the EMA in half.
    impl_->last_fps_tick = {};
    impl_->last_count_at_tick = 0;
    impl_->fps_ema = 0.0;
    impl_->parser.reset();

    if (!impl_->transport.is_open()) {
        impl_->transport.open(info_.vid, info_.pid, info_.device_address,
                              info_.resolution);
    }

    impl_->parser.on_frame([this](const Frame& f) {
        {
            std::lock_guard<std::mutex> g(impl_->stats_mu);
            ++impl_->frame_count;
            auto now = Frame::clock::now();
            if (impl_->last_fps_tick == Frame::clock::time_point{}) {
                impl_->last_fps_tick = now;
                impl_->last_count_at_tick = impl_->frame_count;
            } else {
                double elapsed = std::chrono::duration<double>(
                    now - impl_->last_fps_tick).count();
                if (elapsed >= 1.0) {
                    double inst = static_cast<double>(
                        impl_->frame_count - impl_->last_count_at_tick) / elapsed;
                    impl_->fps_ema = impl_->fps_ema == 0.0
                                   ? inst
                                   : 0.5 * impl_->fps_ema + 0.5 * inst;
                    impl_->last_fps_tick = now;
                    impl_->last_count_at_tick = impl_->frame_count;
                }
            }
        }
        if (impl_->on_frame) impl_->on_frame(f);
    });

    impl_->transport.start(
        [this](const uint8_t* p, size_t n, bool fid, bool eof) {
            impl_->parser.on_chunk(p, n, fid, eof);
        },
        [this](bool connected) {
            if (impl_->on_status) {
                impl_->on_status(connected ? ConnectStatus::Connected
                                           : ConnectStatus::Disconnected);
            }
        });
}

void Camera::stop() {
    if (!impl_->streaming.exchange(false)) return;
    impl_->transport.stop();
}

bool Camera::is_streaming() const noexcept {
    return impl_->streaming.load();
}

void Camera::configure_thermography(const ThermographyConfig& cfg) {
    Serial& s = serial();
    s.send(0x01, 0x00, 0x08, 0);   // shutter mode auto
    s.send(0x01, 0x00, 0x01, 1);   // auto-FFC every 1 min
    s.send(0x01, 0x00, 0x07, 1);   // rising-temp auto-cal on
    s.set_cmos_content(CmosContent::kY16_ParamLine);
    s.send(0x02, 0x02, 0x01, 0);   // time-domain filter off
    s.send(0x02, 0x02, 0x05, 0);   // sharpening off
    s.set_temperature_range(cfg.temp_range_high);
    s.set_unit(cfg.unit);
    s.set_emissivity(cfg.emissivity);
    s.set_distance(cfg.distance);
    s.set_area_analysis_mode(1);   // full-screen min/max
    s.trigger_ffc();
}

FrameStats Camera::stats() const noexcept {
    FrameStats s;
    std::lock_guard<std::mutex> g(impl_->stats_mu);
    s.frame_index  = impl_->frame_count;
    s.dropped      = impl_->parser.dropped_count();
    s.short_frames = impl_->parser.short_frames();
    s.fps          = impl_->fps_ema;
    return s;
}

}  // namespace guideusb2
