#pragma once

#include <chrono>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace guideusb2 {

// Matches Windows SDK `guide_usb_video_mode_e` numerically, but we surface
// only the modes the PLUG417 USB2 path actually delivers. The Windows enum
// has YUV-only / Y16-only entries that are software-derived from the
// Y16+paramLine+YUV stream coming off the camera.
enum class VideoMode : int {
    Y16              = 2,
    Y16Param         = 3,
    YUV              = 4,
    Y16ParamYUV      = 7,
};

// Currently supported sensor resolutions. We probe what the camera reports
// and cross-check against this list; passing anything else throws InvalidArgument.
struct Resolution {
    int width;
    int height;          // image rows (excludes the paramLine row)
};

inline constexpr Resolution kRes384x288 = {384, 288};
inline constexpr Resolution kRes640x512 = {640, 512};

struct DeviceInfo {
    uint16_t   vid       = 0x04b4;
    uint16_t   pid       = 0xf9f9;
    Resolution resolution = kRes384x288;
    VideoMode  video_mode = VideoMode::Y16ParamYUV;
    // Empty means "first matching device". Set to a libusb bus:addr or USB
    // path (e.g. "1-3.4") to pin to a specific camera in a multi-camera rig.
    std::string device_address;
    // Path to /dev/ttyACMx for the PLUG417 control channel. Empty disables
    // the serial side — streaming still works, but command/get APIs throw
    // NotConnected.
    std::string serial_port = "/dev/ttyACM0";
};

struct FrameStats {
    uint64_t frame_index = 0;
    uint64_t dropped     = 0;       // libusb transfer failures
    uint64_t short_frames = 0;      // EOF reached before FRAME_BYTES
    double   fps         = 0.0;     // EMA over the last ~second
};

// One captured frame. `y16` is row-major image data after the BE→LE swap.
// `param_line` is the one extra row of metadata (per the YUV16_parameter_line
// CMOS mode) that the temperature decoder consumes.
//
// All spans point into a transport-owned ring buffer. Do NOT keep them alive
// past your callback — copy if you need them. If you need a longer-lived
// owned copy use Frame::clone() (allocates).
struct Frame {
    using clock = std::chrono::steady_clock;

    std::span<const uint16_t> y16;
    std::span<const uint16_t> param_line;
    int                       width  = 0;
    int                       height = 0;
    VideoMode                 mode   = VideoMode::Y16ParamYUV;
    clock::time_point         timestamp{};
    uint64_t                  index  = 0;
};

// Owned snapshot — useful when you need to publish a frame on a queue or
// across threads. Returned by Frame::clone().
struct OwnedFrame {
    std::vector<uint16_t> y16;
    std::vector<uint16_t> param_line;
    int                   width  = 0;
    int                   height = 0;
    VideoMode             mode   = VideoMode::Y16ParamYUV;
    Frame::clock::time_point timestamp{};
    uint64_t              index  = 0;

    Frame view() const noexcept;
};

OwnedFrame clone(const Frame&);

}
