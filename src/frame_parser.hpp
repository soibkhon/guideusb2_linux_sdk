#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "guideusb2/types.hpp"

namespace guideusb2 {

// Reassembles UVC bulk chunks (filtered by transport_uvc) into full
// `FRAME_W × FRAME_H` sensor frames and forwards them as guideusb2::Frame.
//
// Logic ported from thermal_plug417_5x5.py::read_frame + split_frame:
//   - track current fid bit; a flip starts a new frame
//   - accumulate payload until eof
//   - if accumulated >= width * (height+1) * 2, the first
//     height*width*2 bytes are Y16 BE image, the last row is paramLine
//   - byteswap to host endian on the way out
class FrameParser {
public:
    using FrameCallback = std::function<void(const Frame&)>;

    FrameParser(int image_width, int image_height, VideoMode mode);

    // Reset accumulator state — call when starting a new stream.
    void reset();

    // Push one UVC payload chunk. `eof` triggers a delivery attempt.
    void on_chunk(const uint8_t* payload, size_t length, bool fid, bool eof);

    // Subscribe to assembled frames. The Frame's spans point into the
    // parser's internal buffer and are only valid for the duration of the
    // callback (the next chunk may overwrite). Copy via clone() if needed.
    void on_frame(FrameCallback cb) { on_frame_ = std::move(cb); }

    uint64_t dropped_count() const noexcept { return dropped_; }
    uint64_t short_frames() const noexcept  { return short_frames_; }

private:
    int       image_width_;
    int       image_height_;
    VideoMode mode_;
    size_t    bytes_per_row_;
    size_t    image_bytes_;
    size_t    paramline_bytes_;
    size_t    frame_bytes_;

    std::vector<uint8_t>  raw_;
    std::vector<uint16_t> y16_le_;      // byteswap target
    std::vector<uint16_t> paramline_;

    int       cur_fid_     = -1;
    uint64_t  frame_index_ = 0;
    uint64_t  dropped_     = 0;
    uint64_t  short_frames_ = 0;

    FrameCallback on_frame_;
};

}
