#include "guideusb2/temperature.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

#include <dlfcn.h>

namespace guideusb2 {

bool CameraLinearCal::fit(std::span<const uint16_t> y16, const TempStatus& cam) {
    if (y16.empty()) return false;
    uint16_t y_lo = 65535, y_hi = 0;
    for (uint16_t v : y16) { if (v < y_lo) y_lo = v; if (v > y_hi) y_hi = v; }
    if (y_hi - y_lo < 50) return false;
    scale_  = (cam.max_c - cam.min_c) / static_cast<float>(y_hi - y_lo);
    offset_ = cam.min_c - scale_ * static_cast<float>(y_lo);
    ready_  = true;
    last_   = cam;
    return true;
}

float CameraLinearCal::temp_of(uint16_t y) const noexcept {
    return static_cast<float>(y) * scale_ + offset_;
}

void CameraLinearCal::decode(std::span<const uint16_t> src,
                             std::span<float> dst) const noexcept {
    const size_t n = std::min(src.size(), dst.size());
    for (size_t i = 0; i < n; ++i) {
        dst[i] = static_cast<float>(src[i]) * scale_ + offset_;
    }
}

void CurveCal::load(bool range_high, std::span<const double> coeffs) {
    Range& r = range_high ? high_ : low_;
    r.order = std::min(coeffs.size(), kMaxOrder + 1);
    for (size_t i = 0; i < r.order; ++i) r.c[i] = coeffs[i];
    for (size_t i = r.order; i <= kMaxOrder; ++i) r.c[i] = 0.0;
    r.ready = r.order > 0;
}

bool CurveCal::ready(bool range_high) const noexcept {
    return (range_high ? high_ : low_).ready;
}

float CurveCal::temp_of(uint16_t y, bool range_high) const noexcept {
    const Range& r = range_high ? high_ : low_;
    if (!r.ready) return std::numeric_limits<float>::quiet_NaN();
    // Horner.
    double x = static_cast<double>(y);
    double acc = r.c[r.order - 1];
    for (size_t i = r.order - 1; i > 0; --i) {
        acc = acc * x + r.c[i - 1];
    }
    return static_cast<float>(acc);
}

void CurveCal::decode(std::span<const uint16_t> src,
                      std::span<float> dst,
                      bool range_high) const noexcept {
    const Range& r = range_high ? high_ : low_;
    if (!r.ready) {
        std::fill(dst.begin(), dst.end(), std::numeric_limits<float>::quiet_NaN());
        return;
    }
    const size_t n = std::min(src.size(), dst.size());
    for (size_t i = 0; i < n; ++i) {
        dst[i] = temp_of(src[i], range_high);
    }
}

// ---------------------------------------------------------------------------
// MeasureCal — wraps libmeasure.so (vendor `measure.o`)
// ---------------------------------------------------------------------------

namespace {

// The C struct layout the vendor's function expects. Must stay packed in
// the natural alignment (uint16/int16 fields, total 14 bytes — matches
// `_MeasureExtParam` from thermal_uvc.py).
struct MeasureExtParamCABI {
    uint16_t emiss;
    uint16_t relHum;
    uint16_t distance;
    int16_t  reflectedTemper;
    int16_t  atmosphericTemper;
    uint16_t modifyK;
    int16_t  modifyB;
};
static_assert(sizeof(MeasureExtParamCABI) == 14,
              "MeasureExtParam layout must match Guide SDK");

using ConvertFn = int (*)(int devtype, int lenstype,
                          const int16_t* pGray,
                          const uint8_t* pParamLine,
                          int            len,
                          const MeasureExtParamCABI* pExt,
                          float*         pTemper);

constexpr const char kSymbol[]      = "guide_measure_convertgray2temper";
constexpr const char kDefaultLib[]  = "libmeasure.so";

}  // namespace

struct MeasureCal::Impl {
    void*     handle = nullptr;
    ConvertFn fn     = nullptr;

    ~Impl() {
        if (handle) ::dlclose(handle);
    }
};

MeasureCal::MeasureCal() : impl_(std::make_unique<Impl>()) {}
MeasureCal::~MeasureCal() = default;

void MeasureCal::set_resolution(int width, int height) {
    width_  = width;
    height_ = height;
}

bool MeasureCal::load(const std::string& path) {
    if (impl_->handle) {
        ::dlclose(impl_->handle);
        impl_->handle = nullptr;
        impl_->fn     = nullptr;
    }
    void* h = ::dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!h) return false;
    auto sym = reinterpret_cast<ConvertFn>(::dlsym(h, kSymbol));
    if (!sym) {
        ::dlclose(h);
        return false;
    }
    impl_->handle = h;
    impl_->fn     = sym;
    return true;
}

bool MeasureCal::ready() const noexcept {
    return impl_ && impl_->fn != nullptr;
}

bool MeasureCal::ensure_loaded_() {
    if (impl_->fn) return true;
    if (const char* env = std::getenv("GUIDEUSB2_MEASURE_LIB")) {
        if (load(env)) return true;
    }
    return load(kDefaultLib);
}

bool MeasureCal::convert(std::span<const uint16_t> y16,
                         std::span<const uint16_t> param_line,
                         std::span<float>          dst) {
    if (!ensure_loaded_())                return false;
    if (y16.empty() || param_line.empty()) return false;
    if (dst.size() < y16.size())          return false;

    // The SDK expects paramLine bytes starting `AA 55 …`. Frame::param_line
    // is uint16 with each value parsed from BE wire bytes — so on a LE host
    // the in-memory byte layout is already `AA 55 …`, which is what the SDK
    // wants. Pass through; the byte-swap done by the Python wrapper is the
    // mirror image of what FrameParser already did to produce these words.
    const auto* pl_bytes = reinterpret_cast<const uint8_t*>(param_line.data());

    MeasureExtParamCABI ext;
    ext.emiss             = ext_.emiss;
    ext.relHum            = ext_.rel_hum;
    ext.distance          = ext_.distance_cm;
    ext.reflectedTemper   = ext_.reflected_temper;
    ext.atmosphericTemper = ext_.atmospheric_temper;
    ext.modifyK           = ext_.modify_k;
    ext.modifyB           = ext_.modify_b;

    const auto* gray = reinterpret_cast<const int16_t*>(y16.data());
    const int   n    = static_cast<int>(y16.size());
    int ret = impl_->fn(devtype_, lenstype_,
                        gray, pl_bytes, n,
                        &ext, dst.data());
    return ret >= 0;
}

bool MeasureCal::convert(const Frame& f, std::span<float> dst) {
    if (width_ == 0 || height_ == 0) set_resolution(f.width, f.height);
    return convert(f.y16, f.param_line, dst);
}

bool CurveCal::load_file(const std::string& path) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    bool loaded_any = false;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream is(line);
        std::string tag;
        if (!(is >> tag)) continue;
        bool high;
        if      (tag == "range=low"  || tag == "low")  high = false;
        else if (tag == "range=high" || tag == "high") high = true;
        else continue;
        std::vector<double> cs;
        double v;
        while (is >> v) cs.push_back(v);
        if (!cs.empty()) {
            load(high, cs);
            loaded_any = true;
        }
    }
    return loaded_any;
}

}  // namespace guideusb2
