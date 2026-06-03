#pragma once

#include <cstdint>
#include <span>

namespace guideusb2 {

// IDs match the Windows GuideUSB2LiveStream `guide_usb_setpalette(index)`
// argument so user code is portable. PLUG417 keeps an on-camera palette
// for analog video, but for digital Y16 we always apply host-side.
enum class Palette : int {
    WhiteHot   = 0,
    Fulgurite  = 1,
    IronRed    = 2,
    HotIron    = 3,
    Medical    = 4,
    Arctic     = 5,
    Rainbow1   = 6,
    Rainbow2   = 7,
    Tint       = 8,
    BlackHot   = 9,
};

struct ColormapView {
    // 256-entry LUT. `rgb[i*3+0..2]` is RGB for input 8-bit value i.
    std::span<const uint8_t> rgb;
};

ColormapView lookup_palette(Palette);

// AGC params for `apply_palette`. If `auto_range`, lo/hi are ignored.
struct PaletteOptions {
    bool     auto_range = true;
    uint16_t lo         = 0;
    uint16_t hi         = 65535;
    // Per the user's thermal-viewer-defaults memory: fixed AGC is the
    // non-negotiable default for any temperature work, since auto-range
    // re-normalises every frame and destroys the Y16 ↔ °C mapping. We
    // default to auto here because callers without temperature setup
    // want a reasonable picture; thermography users must set fixed_agc.
};

// Apply palette to a Y16 image, producing a row-major RGB8 buffer.
// `dst_rgb.size()` must equal `y16.size() * 3`. Thread-safe.
void apply_palette(std::span<const uint16_t> y16,
                   std::span<uint8_t>        dst_rgb,
                   Palette                   palette,
                   PaletteOptions            opts = {});

}
