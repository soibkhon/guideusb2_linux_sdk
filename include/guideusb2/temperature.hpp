#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "serial.hpp"
#include "types.hpp"

namespace guideusb2 {

// Two stacked temperature decoders, both ported from your existing Python
// reference implementation:
//
//   1. CameraLinearCal: cheap linear fit from a recent on-camera min/max
//      reading (TempStatus from Serial::query_temp_status). Re-fit
//      whenever a new query arrives. Works while the scene is static
//      enough that y_min/y_max stay near the reading.
//
//   2. CurveCal: applies the per-range polynomial from the Windows
//      `measure.o` LUT (the "real" thermography path). Set the
//      coefficients via load_curve() or rely on auto-load from a
//      .calib file written by the calibrate_measure.py companion.
//
// Both expose `temp_of(uint16_t)` for one pixel and a vectorised
// `decode(span<const u16>, span<float>)` for full-frame work.
class CameraLinearCal {
public:
    bool ready() const noexcept { return ready_; }
    bool fit(std::span<const uint16_t> y16, const TempStatus& cam_status);
    float temp_of(uint16_t y) const noexcept;
    void  decode(std::span<const uint16_t> src,
                 std::span<float>          dst_celsius) const noexcept;

    float scale()  const noexcept { return scale_; }
    float offset() const noexcept { return offset_; }
    const std::optional<TempStatus>& last_status() const noexcept { return last_; }

private:
    float scale_  = 1.0f;
    float offset_ = 0.0f;
    bool  ready_  = false;
    std::optional<TempStatus> last_;
};

// Polynomial calibration matching Windows `measure.o` curves. The Windows
// SDK ships per-range curves: low (-20..150°C) and high (-20..800°C).
// Coefficient layout matches a y = c0 + c1*Y + c2*Y² + … expansion in Y16.
class CurveCal {
public:
    static constexpr size_t kMaxOrder = 6;

    void load(bool range_high, std::span<const double> coeffs);
    bool ready(bool range_high) const noexcept;

    float temp_of(uint16_t y, bool range_high) const noexcept;
    void  decode(std::span<const uint16_t> src,
                 std::span<float>          dst_celsius,
                 bool                      range_high) const noexcept;

    // Read coefficients from a path written by calibrate_measure.py
    // (the user's existing tool). Format: one line per range, plain text:
    //   range=low  c0 c1 c2 ... cN
    //   range=high c0 c1 c2 ... cN
    bool load_file(const std::string& path);

private:
    struct Range {
        std::array<double, kMaxOrder + 1> c{};
        size_t order = 0;
        bool   ready = false;
    };
    Range low_;
    Range high_;
};

// External-parameter struct passed to guide_measure_convertgray2temper.
// Field-by-field layout mirrors guide_usb_measure_external_param_t from
// the Windows/Linux SDK header (see [[reference-guide-sdk-paths]]). Sizes
// and bounds are taken from the disassembly of measure.o.
struct MeasureExtParam {
    uint16_t emiss              = 98;     // 1..100 (%)
    uint16_t rel_hum            = 60;     // 0..100 (%)
    uint16_t distance_cm        = 50;     // 5..5000
    int16_t  reflected_temper   = 230;    // tenths of °C, ≤5500
    int16_t  atmospheric_temper = 230;    // tenths of °C
    uint16_t modify_k           = 100;    // gain ×100, 0..200
    int16_t  modify_b           = 0;      // offset, ≤100
};

// Wrapper around the vendor's `measure.o` (built into libmeasure.so), the
// same function the Windows SDK and our Python Calibrator both call.
//
// `guide_measure_convertgray2temper(devtype, lenstype, pY16, pParamLine,
//  N, pExtParam, pTemper)` — produces a per-pixel float32 °C array given
// the Y16 image, the paramLine, and the environmental params.
//
// GOTCHA #1: the wire paramLine starts with `55 AA …` but the SDK checks
// `AA 55 …`. MeasureCal swaps every 2-byte word internally.
//
// GOTCHA #2: the right (devtype, lenstype) for this f9f9 PLUG417 is (1, 1)
// (validated by calibrate_measure.py against the camera's own min/max).
class MeasureCal {
public:
    // Defaults: devtype=1, lenstype=1, libmeasure.so on the default search
    // path or at $GUIDEUSB2_MEASURE_LIB.
    MeasureCal();
    ~MeasureCal();

    // Resolution of the y16 buffers we will receive. Required before convert().
    void set_resolution(int width, int height);

    // Load libmeasure.so explicitly. Returns false if dlopen / dlsym fail.
    // If you don't call this, the first convert() tries the default lookup.
    bool load(const std::string& path);

    bool ready() const noexcept;
    int  devtype()  const noexcept { return devtype_; }
    int  lenstype() const noexcept { return lenstype_; }

    void set_devtype(int d)  noexcept { devtype_ = d; }
    void set_lenstype(int l) noexcept { lenstype_ = l; }
    void set_ext_param(const MeasureExtParam& p) noexcept { ext_ = p; }
    const MeasureExtParam& ext_param() const noexcept { return ext_; }

    // Decode a frame. `param_line` is the raw on-wire bytes (16-bit words
    // little-endian — i.e. what comes out of Frame::param_line viewed as
    // bytes); MeasureCal byte-swaps internally.
    // Returns false (and leaves dst untouched) if the underlying SDK call
    // reports failure or the library is not loaded.
    bool convert(std::span<const uint16_t> y16,
                 std::span<const uint16_t> param_line,
                 std::span<float>          dst_celsius);

    // Convenience: pull from a Frame (or OwnedFrame::view()) directly.
    bool convert(const Frame& f, std::span<float> dst_celsius);

private:
    bool ensure_loaded_();

    struct Impl;
    std::unique_ptr<Impl> impl_;

    int devtype_  = 1;
    int lenstype_ = 1;
    int width_    = 0;
    int height_   = 0;
    MeasureExtParam ext_{};
};

}
