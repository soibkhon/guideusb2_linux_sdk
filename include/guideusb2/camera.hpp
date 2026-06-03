#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "errors.hpp"
#include "serial.hpp"
#include "types.hpp"

namespace guideusb2 {

enum class ConnectStatus {
    Connected,
    Disconnected,
};

// One Camera owns one PLUG417 over libusb + (optionally) its /dev/ttyACMx
// command channel. Streaming runs on an internal libusb event thread; the
// frame callback is invoked on that thread, so do real work elsewhere.
//
// Lifetime: construct → optionally configure via .serial() setters →
// start(on_frame) → … → stop() or destructor.
class Camera {
public:
    using FrameCallback   = std::function<void(const Frame&)>;
    using StatusCallback  = std::function<void(ConnectStatus)>;

    // Lists every PLUG417-class camera currently on the bus. Useful when
    // pinning DeviceInfo::device_address in a multi-camera setup. Each
    // entry is `bus-addr` (libusb form, e.g. "1-3.4").
    static std::vector<std::string> enumerate(uint16_t vid = 0x04b4,
                                              uint16_t pid = 0xf9f9);

    explicit Camera(DeviceInfo info);
    ~Camera();

    Camera(const Camera&)            = delete;
    Camera& operator=(const Camera&) = delete;
    Camera(Camera&&)                 = delete;
    Camera& operator=(Camera&&)      = delete;

    // Start the bulk-IN streamer. Must be idempotent against double-start.
    void start(FrameCallback on_frame, StatusCallback on_status = nullptr);
    void stop();
    bool is_streaming() const noexcept;

    // Access to the serial control channel. Throws NotConnected if the
    // DeviceInfo had an empty `serial_port`.
    Serial& serial();

    // Apply the SDK's standard thermography configuration:
    //   shutter auto, FFC 1 min, rising-temp auto-cal on,
    //   CMOS = Y16+paramLine, time filter off, sharpening off,
    //   temperature range/unit/emiss/distance, full-screen area analysis,
    //   one manual FFC.
    // Mirrors `configure_camera` in your thermal_plug417_5x5.py.
    struct ThermographyConfig {
        bool    temp_range_high = false;
        uint8_t emissivity      = 95;
        uint8_t distance        = 1;
        char    unit            = 'C';
    };
    void configure_thermography(const ThermographyConfig& cfg);

    const DeviceInfo& info()  const noexcept { return info_; }
    FrameStats        stats() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    DeviceInfo            info_;
};

}
