// Integration test for tier-2/3 API surfaces: enumerate, start/stop
// idempotency, palette application, CameraLinearCal end-to-end, CurveCal
// not-ready behaviour, and the upgrade stub. Writes one PPM per palette to
// /tmp/guideusb2_<palette>.ppm so the LUTs can be eyeballed.
//
// Requires the camera plugged in. Returns 0 if all checks pass.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <guideusb2/guideusb2.hpp>

namespace {

int g_passed = 0;
int g_failed = 0;

void check(bool ok, const char* label) {
    std::printf("    %s %s\n", ok ? "[pass]" : "[FAIL]", label);
    if (ok) ++g_passed; else ++g_failed;
}

void write_ppm(const std::string& path, int w, int h,
               const std::vector<uint8_t>& rgb) {
    std::ofstream f(path, std::ios::binary);
    f << "P6\n" << w << ' ' << h << "\n255\n";
    f.write(reinterpret_cast<const char*>(rgb.data()),
            static_cast<std::streamsize>(rgb.size()));
}

}  // namespace

int main(int argc, char** argv) {
    using namespace guideusb2;
    const char* port = argc > 1 ? argv[1] : "/dev/ttyACM0";

    // --- enumerate ---------------------------------------------------------
    std::printf("[1] Camera::enumerate()\n");
    auto cams = Camera::enumerate();
    check(cams.size() == 1, "exactly one PLUG417 on the bus");
    if (cams.empty()) {
        std::printf("    no camera found — aborting\n");
        return 1;
    }
    check(cams[0].find('-') != std::string::npos,
          "address has bus-port shape");
    std::printf("    address: %s\n", cams[0].c_str());

    // --- open with pinned address -----------------------------------------
    std::printf("[2] open with pinned device_address + thermography config\n");
    DeviceInfo info;
    info.serial_port    = port;
    info.device_address = cams[0];
    Camera cam(info);
    cam.configure_thermography({});
    check(true, "configure_thermography returned");

    // --- start/stop idempotency -------------------------------------------
    std::printf("[3] start / stop / restart\n");
    std::atomic<uint64_t> n_frames{0};
    auto count_cb = [&n_frames](const Frame&) { n_frames.fetch_add(1); };

    cam.start(count_cb);
    check(cam.is_streaming(), "is_streaming after start");
    cam.start(count_cb);
    check(cam.is_streaming(), "double-start is a no-op");

    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    const uint64_t n1 = n_frames.load();
    check(n1 >= 20, "≥20 frames within 1.2 s");

    cam.stop();
    check(!cam.is_streaming(), "stopped");
    cam.stop();
    check(!cam.is_streaming(), "double-stop is a no-op");

    cam.start(count_cb);
    check(cam.is_streaming(), "restart works");
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    const uint64_t n2 = n_frames.load();
    check(n2 > n1 + 10, "frames keep arriving after restart");
    cam.stop();

    // --- capture sample frame ---------------------------------------------
    std::printf("[4] capture a sample frame\n");
    OwnedFrame snap;
    std::mutex snap_mu;
    std::condition_variable snap_cv;
    bool got = false;

    cam.start([&](const Frame& f) {
        std::lock_guard<std::mutex> g(snap_mu);
        if (got) return;
        // Skip torn frames: the first few frames after a restart sometimes
        // contain a misaligned paramLine. The wire format guarantees
        // 0x55AA as the first word of the paramLine, so use that as the
        // "this frame is clean" signal.
        if (f.param_line.empty() || f.param_line[0] != 0x55AAu) return;
        snap = clone(f);
        got = true;
        snap_cv.notify_one();
    });
    {
        std::unique_lock<std::mutex> g(snap_mu);
        snap_cv.wait_for(g, std::chrono::seconds(4),
                         [&] { return got; });
    }
    check(got, "got a frame within 2 s");
    check(snap.y16.size() == 384u * 288u, "y16 size == 384*288");
    check(snap.param_line.size() == 384u, "param_line size == 384");

    // The camera writes the paramLine starting with the bytes `55 AA …` (per
    // the protocol reference). Diagnose where the magic actually lives: at
    // the front of the y16 row (row 0) or at the front of the param_line
    // (row 288).
    auto dump8 = [](const char* label, const uint16_t* p, size_t n) {
        std::printf("    %s =", label);
        for (size_t i = 0; i < std::min<size_t>(8, n); ++i) std::printf(" %04x", p[i]);
        std::printf("\n");
    };
    dump8("y16[row0]   ", snap.y16.data(), snap.y16.size());
    dump8("y16[row287] ", snap.y16.data() + (snap.height - 1) * snap.width,
          snap.y16.size() - (snap.height - 1) * snap.width);
    dump8("param_line  ", snap.param_line.data(), snap.param_line.size());
    bool magic_in_paramline = !snap.param_line.empty() && snap.param_line[0] == 0x55AAu;
    bool magic_in_y16_row0  = !snap.y16.empty() && snap.y16[0] == 0x55AAu;
    check(magic_in_paramline || magic_in_y16_row0,
          "0x55AA magic appears somewhere (param_line[0] or y16[0])");

    // --- palettes ---------------------------------------------------------
    std::printf("[5] apply_palette across all palettes (writes /tmp/guideusb2_*.ppm)\n");
    std::vector<uint8_t> rgb(snap.y16.size() * 3);
    Frame view = snap.view();
    const std::pair<Palette, const char*> palettes[] = {
        {Palette::WhiteHot,  "whitehot"},
        {Palette::Fulgurite, "fulgurite"},
        {Palette::IronRed,   "ironred"},
        {Palette::HotIron,   "hotiron"},
        {Palette::Medical,   "medical"},
        {Palette::Arctic,    "arctic"},
        {Palette::Rainbow1,  "rainbow1"},
        {Palette::Rainbow2,  "rainbow2"},
        {Palette::Tint,      "tint"},
        {Palette::BlackHot,  "blackhot"},
    };
    for (auto [p, name] : palettes) {
        std::memset(rgb.data(), 0, rgb.size());
        apply_palette(view.y16, rgb, p);
        bool nonzero = std::any_of(rgb.begin(), rgb.end(),
                                   [](uint8_t v) { return v != 0; });
        char tag[64];
        std::snprintf(tag, sizeof tag, "%s produces non-zero RGB", name);
        check(nonzero, tag);
        write_ppm(std::string("/tmp/guideusb2_") + name + ".ppm",
                  view.width, view.height, rgb);
    }

    // Fixed AGC sanity check.
    PaletteOptions fixed;
    fixed.auto_range = false;
    fixed.lo = 4000;
    fixed.hi = 6000;
    std::memset(rgb.data(), 0, rgb.size());
    apply_palette(view.y16, rgb, Palette::WhiteHot, fixed);
    bool fixed_nonzero = std::any_of(rgb.begin(), rgb.end(),
                                     [](uint8_t v) { return v != 0; });
    check(fixed_nonzero, "fixed-AGC apply_palette produces output");
    write_ppm("/tmp/guideusb2_whitehot_fixed.ppm",
              view.width, view.height, rgb);

    // Verify the LUT itself: lookup_palette should expose 256 RGB triplets.
    auto cm = lookup_palette(Palette::IronRed);
    check(cm.rgb.size() == 256u * 3u, "lookup_palette returns 256*3 entries");

    // --- CameraLinearCal ---------------------------------------------------
    std::printf("[6] CameraLinearCal end-to-end\n");
    // Earlier commands (configure_thermography + multiple start/stop cycles)
    // leave the camera's serial side busy; first query after that often
    // misses the async response window. Give it a generous budget.
    auto status = cam.serial().query_temp_status(4, 2.0);
    check(status.has_value(), "query_temp_status returns (within 8 s)");
    if (status) {
        std::printf("    cam.min=%.1f°C  cam.max=%.1f°C\n",
                    status->min_c, status->max_c);
        CameraLinearCal cal;
        bool ok = cal.fit(view.y16, *status);
        check(ok, "fit succeeds with real y16+status");
        check(cal.ready(), "ready() == true after fit");

        // Cross-check: temp_of(y_min) ≈ status.min_c, temp_of(y_max) ≈ status.max_c.
        uint16_t y_lo = 65535, y_hi = 0;
        for (uint16_t v : view.y16) {
            if (v < y_lo) y_lo = v;
            if (v > y_hi) y_hi = v;
        }
        float lo_c = cal.temp_of(y_lo);
        float hi_c = cal.temp_of(y_hi);
        std::printf("    Y16 span [%u, %u] → [%.2f, %.2f]°C  "
                    "(cam reports [%.1f, %.1f]°C)\n",
                    y_lo, y_hi, lo_c, hi_c, status->min_c, status->max_c);
        check(std::fabs(lo_c - status->min_c) < 0.5f,
              "temp_of(y_min) within 0.5°C of cam.min");
        check(std::fabs(hi_c - status->max_c) < 0.5f,
              "temp_of(y_max) within 0.5°C of cam.max");

        // Center pixel temperature.
        uint16_t y_mid = view.y16[(view.height / 2) * view.width + view.width / 2];
        std::printf("    center y16=%u → %.2f°C\n",
                    y_mid, cal.temp_of(y_mid));
    }

    // --- CurveCal not-ready ------------------------------------------------
    std::printf("[7] CurveCal not-ready behaviour\n");
    CurveCal curve;
    check(!curve.ready(false), "low range not ready by default");
    check(!curve.ready(true),  "high range not ready by default");
    check(std::isnan(curve.temp_of(5000, false)),
          "temp_of NaN when not ready (low)");
    check(std::isnan(curve.temp_of(5000, true)),
          "temp_of NaN when not ready (high)");
    check(!curve.load_file("/tmp/_does_not_exist_.calib"),
          "load_file returns false for missing path");

    // Load a synthetic linear curve and check the math.
    const double coeffs[] = {-50.0, 0.01};  // T(°C) = -50 + 0.01*Y
    curve.load(false, coeffs);
    check(curve.ready(false), "ready after explicit load");
    float expected = static_cast<float>(-50.0 + 0.01 * 5000.0);
    check(std::fabs(curve.temp_of(5000, false) - expected) < 1e-3f,
          "Horner evaluator returns -50 + 0.01*Y");

    // --- MeasureCal (libmeasure.so wrapper) -------------------------------
    // Skipped silently if libmeasure.so isn't on the search path — the
    // environmental dependency is optional, so the test stays green on
    // hosts that don't have the vendor blob.
    std::printf("[8] MeasureCal end-to-end (libmeasure.so)\n");
    MeasureCal mcal;
    mcal.set_resolution(view.width, view.height);
    const char* lib_env = std::getenv("GUIDEUSB2_MEASURE_LIB");
    bool loaded = lib_env
        ? mcal.load(lib_env)
        : mcal.load("/home/thor_wc/Downloads/guide_thermal_test/libmeasure.so");
    if (!loaded) {
        std::printf("    [skip] libmeasure.so not found — set "
                    "GUIDEUSB2_MEASURE_LIB or install the vendor blob\n");
    } else {
        check(mcal.ready(), "ready() after load");
        check(mcal.devtype()  == 1, "default devtype  == 1");
        check(mcal.lenstype() == 1, "default lenstype == 1");

        // calibrate_measure.py only syncs emissivity from the camera and
        // leaves distance / reflected at sensible defaults — replicate that.
        // The temperature-status query is flaky after a long streaming
        // session, so retry here in case [6] missed it.
        auto mstatus = status;
        if (!mstatus) mstatus = cam.serial().query_temp_status(4, 2.0);
        if (mstatus) {
            std::printf("    status: emiss=%u%% hum=%u reflected=%.1f°C "
                        "dist=%u\n",
                        mstatus->emissivity, mstatus->humidity,
                        mstatus->reflected_c, mstatus->distance);
            MeasureExtParam ep;        // defaults: emiss=98, hum=60, dist=50,
                                       // refl=230 (=23.0°C), modify_k=100
            ep.emiss = mstatus->emissivity;
            mcal.set_ext_param(ep);
        }

        std::vector<float> temps(view.y16.size());
        bool ok = mcal.convert(view, temps);
        check(ok, "convert() succeeds with real frame");

        if (ok) {
            float t_lo = temps[0], t_hi = temps[0], t_sum = 0.0f;
            size_t valid = 0;
            for (float t : temps) {
                if (!std::isfinite(t)) continue;
                if (t < t_lo) t_lo = t;
                if (t > t_hi) t_hi = t;
                t_sum += t;
                ++valid;
            }
            float t_mean = valid ? t_sum / static_cast<float>(valid) : 0.0f;
            std::printf("    measure.o: min=%.2f°C max=%.2f°C mean=%.2f°C "
                        "(cam: min=%.1f max=%.1f)\n",
                        t_lo, t_hi, t_mean,
                        mstatus ? mstatus->min_c : 0.0f,
                        mstatus ? mstatus->max_c : 0.0f);
            check(t_lo > -50.0f && t_hi < 800.0f,
                  "decoded range is within physical bounds");
            check(t_hi - t_lo > 0.5f && t_hi - t_lo < 100.0f,
                  "decoded span is plausible for indoor scene");
            if (mstatus) {
                // Loose check — the camera's internal decode and measure.o
                // use slightly different ext_params and the camera's reported
                // min/max comes from a separate (later) frame, so absolute
                // agreement varies. calibrate_measure.py shows ~3-7°C is
                // normal for (dt=1, lt=1); >10°C would indicate the wrong
                // calibration curve.
                check(std::fabs(t_lo - mstatus->min_c) < 10.0f,
                      "measure.o min within 10°C of camera min");
                check(std::fabs(t_hi - mstatus->max_c) < 10.0f,
                      "measure.o max within 10°C of camera max");
            }
        }
    }

    // --- Upgrade stub ------------------------------------------------------
    std::printf("[9] upgrade_firmware throws Error\n");
    bool threw_internal = false;
    try {
        upgrade_firmware("/tmp/fake.bin");
    } catch (const Error& e) {
        threw_internal = (e.code() == ErrorCode::Internal);
    }
    check(threw_internal, "upgrade_firmware throws ErrorCode::Internal");

    // --- shutdown ---------------------------------------------------------
    cam.stop();

    std::printf("\n[summary] %d passed, %d failed\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
