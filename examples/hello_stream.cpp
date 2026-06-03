// Minimal SDK smoke test — the Linux counterpart of the Windows
// Demo.cpp shipped with usb2.0_win_sdk_v1.2_20230323. Opens the Guide
// PLUG417 camera, applies the standard thermography config, streams for
// `--seconds` and prints frame count + center pixel temperature.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include <guideusb2/guideusb2.hpp>

namespace {

struct Args {
    std::string serial_port = "/dev/ttyACM0";
    int         seconds     = 5;
    int         width       = 384;
    int         height      = 288;
    bool        skip_config = false;
    bool        no_serial   = false;
};

Args parse(int argc, char** argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        auto next = [&](const char* what) -> std::string {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "missing value for %s\n", what);
                std::exit(2);
            }
            return argv[++i];
        };
        if      (k == "--serial")      a.serial_port = next("--serial");
        else if (k == "--seconds")     a.seconds     = std::atoi(next("--seconds").c_str());
        else if (k == "--width")       a.width       = std::atoi(next("--width").c_str());
        else if (k == "--height")      a.height      = std::atoi(next("--height").c_str());
        else if (k == "--no-configure") a.skip_config = true;
        else if (k == "--no-serial")    a.no_serial   = true;
        else if (k == "--help" || k == "-h") {
            std::printf(
                "hello_stream — Guide PLUG417 Linux SDK smoke test\n"
                "  --serial PATH    serial port (default /dev/ttyACM0)\n"
                "  --seconds N      run duration (default 5)\n"
                "  --width  W       sensor width (default 384)\n"
                "  --height H       sensor height excl. paramLine (default 288)\n"
                "  --no-configure   skip configure_thermography()\n"
                "  --no-serial      do not open the control tty at all\n");
            std::exit(0);
        }
    }
    return a;
}

}  // namespace

int main(int argc, char** argv) {
    Args args = parse(argc, argv);

    using namespace guideusb2;

    auto present = Camera::enumerate();
    if (present.empty()) {
        std::fprintf(stderr,
                     "no Guide camera (04b4:f9f9) on the bus. "
                     "lsusb -d 04b4:f9f9 to confirm.\n");
        return 1;
    }
    std::printf("[init] cameras present: %zu (first at %s)\n",
                present.size(), present.front().c_str());

    DeviceInfo info;
    info.resolution = {args.width, args.height};
    info.video_mode = VideoMode::Y16ParamYUV;
    info.serial_port = args.no_serial ? std::string{} : args.serial_port;

    try {
        Camera cam(info);
        if (!args.no_serial && !args.skip_config) {
            std::printf("[init] configure_thermography…\n");
            cam.configure_thermography({});
        }

        std::atomic<uint64_t> n{0};
        std::atomic<uint16_t> center_y16{0};
        cam.start(
            [&](const Frame& f) {
                n.fetch_add(1, std::memory_order_relaxed);
                size_t mid = static_cast<size_t>(f.height / 2) * f.width
                           + static_cast<size_t>(f.width / 2);
                if (mid < f.y16.size()) {
                    center_y16.store(f.y16[mid], std::memory_order_relaxed);
                }
            },
            [](ConnectStatus s) {
                std::printf("[stream] %s\n",
                            s == ConnectStatus::Connected ? "connected" : "disconnected");
            });

        CameraLinearCal cal;
        std::optional<TempStatus> last_status;
        for (int t = 0; t < args.seconds; ++t) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            auto st = cam.stats();
            if (!args.no_serial) {
                auto q = cam.serial().query_temp_status(1, 0.8);
                if (q) last_status = q;
            }
            float t_c = 0.0f;
            const char* cal_tag = "no-cal";
            if (last_status) {
                // refit when we got a fresh reading
                (void)cal.fit({}, *last_status);   // span empty → won't refit
                cal_tag = cal.ready() ? "cal" : "got-status";
            }
            std::printf("[t+%ds] frames=%llu  fps=%.1f  dropped=%llu  "
                        "short=%llu  y[mid]=%u  status=%s\n",
                        t + 1,
                        static_cast<unsigned long long>(n.load()),
                        st.fps,
                        static_cast<unsigned long long>(st.dropped),
                        static_cast<unsigned long long>(st.short_frames),
                        unsigned(center_y16.load()),
                        cal_tag);
            (void)t_c;
        }
        cam.stop();
    } catch (const Error& e) {
        std::fprintf(stderr, "[error %d] %s\n", static_cast<int>(e.code()), e.what());
        return 1;
    }
    return 0;
}
