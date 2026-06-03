#include "frame_parser.hpp"

#include <bit>
#include <chrono>
#include <cstring>

#include "guideusb2/errors.hpp"

namespace guideusb2 {

FrameParser::FrameParser(int image_width, int image_height, VideoMode mode)
    : image_width_(image_width),
      image_height_(image_height),
      mode_(mode),
      bytes_per_row_(static_cast<size_t>(image_width) * 2),
      image_bytes_(bytes_per_row_ * static_cast<size_t>(image_height)),
      paramline_bytes_(bytes_per_row_),
      frame_bytes_(image_bytes_ + paramline_bytes_)
{
    raw_.reserve(frame_bytes_ + bytes_per_row_);  // small headroom
    y16_le_.resize(static_cast<size_t>(image_width) * static_cast<size_t>(image_height));
    paramline_.resize(image_width);
}

void FrameParser::reset() {
    raw_.clear();
    cur_fid_ = -1;
}

void FrameParser::on_chunk(const uint8_t* payload, size_t length, bool fid, bool eof) {
    int fid_bit = fid ? 1 : 0;
    if (cur_fid_ < 0 || fid_bit != cur_fid_) {
        if (cur_fid_ >= 0 && !raw_.empty()) {
            // Previous frame never saw an EOF — count and drop.
            ++dropped_;
        }
        raw_.clear();
        cur_fid_ = fid_bit;
    }
    raw_.insert(raw_.end(), payload, payload + length);

    if (!eof) return;

    if (raw_.size() < frame_bytes_) {
        ++short_frames_;
        raw_.clear();
        cur_fid_ = -1;
        return;
    }

    // Byteswap Y16 BE → host LE. std::byteswap is C++23-ish; on libstdc++13 it's there.
    // For portability we do a manual loop — modern compilers vectorise this fine.
    const uint8_t* src = raw_.data();
    for (size_t i = 0; i < y16_le_.size(); ++i) {
        y16_le_[i] = static_cast<uint16_t>(src[2*i]) << 8
                   | static_cast<uint16_t>(src[2*i + 1]);
    }
    const uint8_t* pl_src = raw_.data() + image_bytes_;
    for (size_t i = 0; i < paramline_.size(); ++i) {
        paramline_[i] = static_cast<uint16_t>(pl_src[2*i]) << 8
                      | static_cast<uint16_t>(pl_src[2*i + 1]);
    }

    Frame f;
    f.y16        = {y16_le_.data(), y16_le_.size()};
    f.param_line = {paramline_.data(), paramline_.size()};
    f.width      = image_width_;
    f.height     = image_height_;
    f.mode       = mode_;
    f.timestamp  = Frame::clock::now();
    f.index      = frame_index_++;

    if (on_frame_) on_frame_(f);

    raw_.clear();
    cur_fid_ = -1;
}

// types.hpp helpers — these live here so we don't need a separate
// types.cpp for two tiny functions.

OwnedFrame clone(const Frame& f) {
    OwnedFrame o;
    o.y16.assign(f.y16.begin(), f.y16.end());
    o.param_line.assign(f.param_line.begin(), f.param_line.end());
    o.width = f.width;
    o.height = f.height;
    o.mode = f.mode;
    o.timestamp = f.timestamp;
    o.index = f.index;
    return o;
}

Frame OwnedFrame::view() const noexcept {
    Frame f;
    f.y16        = {y16.data(),        y16.size()};
    f.param_line = {param_line.data(), param_line.size()};
    f.width      = width;
    f.height     = height;
    f.mode       = mode;
    f.timestamp  = timestamp;
    f.index      = index;
    return f;
}

}
