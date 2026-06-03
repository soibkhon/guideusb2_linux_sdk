#include "guideusb2/palette.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace guideusb2 {

namespace {

using LUT = std::array<uint8_t, 256 * 3>;

// Compact generators — keep on-disk size tiny. Each builder produces a
// 256x3 RGB LUT at first use. We can hand-tune to exact Windows curves
// later once we read out the SDK's `Cpl64.dll` palette tables; for now
// these are visually close approximations that match the documented
// PLUG417 names.
LUT make_white_hot() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        l[3*i] = l[3*i+1] = l[3*i+2] = static_cast<uint8_t>(i);
    }
    return l;
}
LUT make_black_hot() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        uint8_t v = static_cast<uint8_t>(255 - i);
        l[3*i] = l[3*i+1] = l[3*i+2] = v;
    }
    return l;
}
LUT make_iron_red() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        double t = i / 255.0;
        l[3*i + 0] = static_cast<uint8_t>(std::clamp(255.0 * std::sqrt(t),         0.0, 255.0));
        l[3*i + 1] = static_cast<uint8_t>(std::clamp(255.0 * std::pow(t, 2.5),     0.0, 255.0));
        l[3*i + 2] = static_cast<uint8_t>(std::clamp(255.0 * std::pow(t, 5.0),     0.0, 255.0));
    }
    return l;
}
LUT make_hot_iron() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        double t = i / 255.0;
        l[3*i + 0] = static_cast<uint8_t>(std::clamp(255.0 * std::min(1.0, 1.5*t), 0.0, 255.0));
        l[3*i + 1] = static_cast<uint8_t>(std::clamp(255.0 * std::max(0.0, 1.5*t - 0.5), 0.0, 255.0));
        l[3*i + 2] = static_cast<uint8_t>(std::clamp(255.0 * std::max(0.0, 3.0*t - 2.0), 0.0, 255.0));
    }
    return l;
}
LUT make_rainbow1() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        double t = i / 255.0;
        double r = std::sin(3.14159265 * (t - 0.0));
        double g = std::sin(3.14159265 * (t - 0.33));
        double b = std::sin(3.14159265 * (t - 0.66));
        l[3*i + 0] = static_cast<uint8_t>(std::clamp(255.0 * std::max(0.0, r), 0.0, 255.0));
        l[3*i + 1] = static_cast<uint8_t>(std::clamp(255.0 * std::max(0.0, g), 0.0, 255.0));
        l[3*i + 2] = static_cast<uint8_t>(std::clamp(255.0 * std::max(0.0, b), 0.0, 255.0));
    }
    return l;
}
LUT make_arctic() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        double t = i / 255.0;
        l[3*i + 0] = static_cast<uint8_t>(std::clamp(255.0 * std::pow(t, 1.4),     0.0, 255.0));
        l[3*i + 1] = static_cast<uint8_t>(std::clamp(255.0 * std::pow(t, 0.6),     0.0, 255.0));
        l[3*i + 2] = static_cast<uint8_t>(std::clamp(255.0 * std::min(1.0, t + 0.4), 0.0, 255.0));
    }
    return l;
}
LUT make_medical() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        double t = i / 255.0;
        l[3*i + 0] = static_cast<uint8_t>(255.0 * (0.5 + 0.5 * std::sin(6.28 * t)));
        l[3*i + 1] = static_cast<uint8_t>(255.0 * t);
        l[3*i + 2] = static_cast<uint8_t>(255.0 * (1.0 - t));
    }
    return l;
}
LUT make_fulgurite() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        double t = i / 255.0;
        l[3*i + 0] = static_cast<uint8_t>(255.0 * std::pow(t, 0.8));
        l[3*i + 1] = static_cast<uint8_t>(255.0 * std::pow(t, 1.6));
        l[3*i + 2] = static_cast<uint8_t>(255.0 * std::pow(t, 3.2));
    }
    return l;
}
LUT make_tint() {
    LUT l{};
    for (int i = 0; i < 256; ++i) {
        l[3*i + 0] = static_cast<uint8_t>(i);
        l[3*i + 1] = static_cast<uint8_t>(i / 2);
        l[3*i + 2] = static_cast<uint8_t>(i / 4);
    }
    return l;
}

// Lazy singletons.
const LUT& cached(Palette p) {
    static const LUT k_white    = make_white_hot();
    static const LUT k_black    = make_black_hot();
    static const LUT k_iron     = make_iron_red();
    static const LUT k_hotiron  = make_hot_iron();
    static const LUT k_rainbow1 = make_rainbow1();
    static const LUT k_rainbow2 = make_rainbow1();  // TODO: tweak phase
    static const LUT k_arctic   = make_arctic();
    static const LUT k_medical  = make_medical();
    static const LUT k_fulgurite= make_fulgurite();
    static const LUT k_tint     = make_tint();
    switch (p) {
        case Palette::WhiteHot:  return k_white;
        case Palette::BlackHot:  return k_black;
        case Palette::IronRed:   return k_iron;
        case Palette::HotIron:   return k_hotiron;
        case Palette::Rainbow1:  return k_rainbow1;
        case Palette::Rainbow2:  return k_rainbow2;
        case Palette::Arctic:    return k_arctic;
        case Palette::Medical:   return k_medical;
        case Palette::Fulgurite: return k_fulgurite;
        case Palette::Tint:      return k_tint;
    }
    return k_white;
}

}  // namespace

ColormapView lookup_palette(Palette p) {
    const LUT& l = cached(p);
    return {std::span<const uint8_t>(l.data(), l.size())};
}

void apply_palette(std::span<const uint16_t> y16,
                   std::span<uint8_t>        dst_rgb,
                   Palette                   palette,
                   PaletteOptions            opts) {
    if (dst_rgb.size() != y16.size() * 3) return;
    const LUT& lut = cached(palette);

    uint16_t lo = opts.lo, hi = opts.hi;
    if (opts.auto_range) {
        lo = 65535; hi = 0;
        for (uint16_t v : y16) {
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        if (hi <= lo) hi = static_cast<uint16_t>(lo + 1);
    }
    const float scale = 255.0f / static_cast<float>(hi - lo);
    for (size_t i = 0; i < y16.size(); ++i) {
        int v = y16[i] - lo;
        if (v < 0) v = 0;
        v = static_cast<int>(v * scale + 0.5f);
        if (v > 255) v = 255;
        uint8_t* dst = &dst_rgb[i * 3];
        const uint8_t* src = &lut[v * 3];
        dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2];
    }
}

}  // namespace guideusb2
