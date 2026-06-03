// pybind11 bindings for guideusb2. See plan
// /home/thor_wc/.claude/plans/lovely-splashing-parasol.md.

#include <pybind11/pybind11.h>
#include <pybind11/functional.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <chrono>
#include <cstring>
#include <stdexcept>
#include <string>

#include <guideusb2/guideusb2.hpp>

namespace py = pybind11;
using namespace guideusb2;

namespace {

py::array_t<uint16_t> make_u16_array(std::span<const uint16_t> src, py::ssize_t rows, py::ssize_t cols) {
    // 2-D row-major copy. `src` is from the transport ring buffer and only
    // valid for the duration of the callback, so we always copy.
    py::array_t<uint16_t> arr({rows, cols});
    if (static_cast<size_t>(rows * cols) != src.size()) {
        // Fall back to a flat array if dimensions don't match what the
        // caller passed (shouldn't happen for normal frames).
        arr = py::array_t<uint16_t>(static_cast<py::ssize_t>(src.size()));
        std::memcpy(arr.mutable_data(), src.data(), src.size_bytes());
        return arr;
    }
    std::memcpy(arr.mutable_data(), src.data(), src.size_bytes());
    return arr;
}

py::array_t<uint16_t> make_u16_flat(std::span<const uint16_t> src) {
    py::array_t<uint16_t> arr(static_cast<py::ssize_t>(src.size()));
    std::memcpy(arr.mutable_data(), src.data(), src.size_bytes());
    return arr;
}

double tp_to_seconds(Frame::clock::time_point tp) {
    return std::chrono::duration<double>(tp.time_since_epoch()).count();
}

// Materialized Python-owned frame. Bound as guideusb2.Frame so users can
// stash it past the callback.
struct PyFrame {
    py::array_t<uint16_t> y16;          // shape (H, W)
    py::array_t<uint16_t> param_line;   // shape (N,)
    int                   width  = 0;
    int                   height = 0;
    VideoMode             mode   = VideoMode::Y16ParamYUV;
    double                timestamp = 0.0;
    uint64_t              index  = 0;
};

PyFrame to_pyframe(const Frame& f) {
    PyFrame out;
    out.width      = f.width;
    out.height     = f.height;
    out.mode       = f.mode;
    out.timestamp  = tp_to_seconds(f.timestamp);
    out.index      = f.index;
    out.y16        = make_u16_array(f.y16, f.height, f.width);
    out.param_line = make_u16_flat(f.param_line);
    return out;
}

// Read a numpy uint16 array as a flat span (asserts contiguity).
std::span<const uint16_t> as_u16_span(const py::array_t<uint16_t,
                                       py::array::c_style | py::array::forcecast>& a) {
    auto buf = a.request();
    return {static_cast<const uint16_t*>(buf.ptr), static_cast<size_t>(buf.size)};
}

}  // namespace

PYBIND11_MODULE(_guideusb2, m) {
    m.doc() = "Linux SDK for Guide PLUG417-family thermal cameras";
    m.attr("__version__") = kVersionString;

    // -------------------------------------------------------------------
    // Errors
    // -------------------------------------------------------------------
    py::enum_<ErrorCode>(m, "ErrorCode")
        .value("Ok",               ErrorCode::Ok)
        .value("NotFound",         ErrorCode::NotFound)
        .value("PermissionDenied", ErrorCode::PermissionDenied)
        .value("Busy",             ErrorCode::Busy)
        .value("UsbError",         ErrorCode::UsbError)
        .value("ProtocolError",    ErrorCode::ProtocolError)
        .value("Timeout",          ErrorCode::Timeout)
        .value("InvalidArgument",  ErrorCode::InvalidArgument)
        .value("NotConnected",     ErrorCode::NotConnected)
        .value("SerialError",      ErrorCode::SerialError)
        .value("Internal",         ErrorCode::Internal);

    // Translate guideusb2::Error → a Python class with .code attribute.
    static py::object exc_type =
        py::reinterpret_borrow<py::object>(
            py::module_::import("builtins").attr("type")(
                "Error",
                py::make_tuple(py::reinterpret_borrow<py::object>(PyExc_RuntimeError)),
                py::dict()));
    m.add_object("Error", exc_type);

    py::register_exception_translator([](std::exception_ptr p) {
        if (!p) return;
        try { std::rethrow_exception(p); }
        catch (const Error& e) {
            py::object inst = exc_type(py::str(e.what()));
            inst.attr("code") = e.code();
            PyErr_SetObject(exc_type.ptr(), inst.ptr());
        }
    });

    // -------------------------------------------------------------------
    // Enums and POD types
    // -------------------------------------------------------------------
    py::enum_<VideoMode>(m, "VideoMode")
        .value("Y16",         VideoMode::Y16)
        .value("Y16Param",    VideoMode::Y16Param)
        .value("YUV",         VideoMode::YUV)
        .value("Y16ParamYUV", VideoMode::Y16ParamYUV);

    py::enum_<Palette>(m, "Palette")
        .value("WhiteHot",  Palette::WhiteHot)
        .value("Fulgurite", Palette::Fulgurite)
        .value("IronRed",   Palette::IronRed)
        .value("HotIron",   Palette::HotIron)
        .value("Medical",   Palette::Medical)
        .value("Arctic",    Palette::Arctic)
        .value("Rainbow1",  Palette::Rainbow1)
        .value("Rainbow2",  Palette::Rainbow2)
        .value("Tint",      Palette::Tint)
        .value("BlackHot",  Palette::BlackHot);

    py::enum_<ConnectStatus>(m, "ConnectStatus")
        .value("Connected",    ConnectStatus::Connected)
        .value("Disconnected", ConnectStatus::Disconnected);

    py::class_<Resolution>(m, "Resolution")
        .def(py::init([](int w, int h) { return Resolution{w, h}; }),
             py::arg("width"), py::arg("height"))
        .def_readwrite("width",  &Resolution::width)
        .def_readwrite("height", &Resolution::height)
        .def("__repr__", [](const Resolution& r) {
            return "Resolution(" + std::to_string(r.width) + "," +
                   std::to_string(r.height) + ")";
        });
    m.attr("RES_384x288") = kRes384x288;
    m.attr("RES_640x512") = kRes640x512;

    py::class_<DeviceInfo>(m, "DeviceInfo")
        .def(py::init([](uint16_t vid, uint16_t pid, Resolution res,
                         VideoMode mode, std::string addr, std::string port) {
                 DeviceInfo d;
                 d.vid = vid; d.pid = pid; d.resolution = res;
                 d.video_mode = mode; d.device_address = std::move(addr);
                 d.serial_port = std::move(port);
                 return d;
             }),
             py::arg("vid") = 0x04b4,
             py::arg("pid") = 0xf9f9,
             py::arg("resolution") = kRes384x288,
             py::arg("video_mode") = VideoMode::Y16ParamYUV,
             py::arg("device_address") = std::string(),
             py::arg("serial_port") = std::string("/dev/ttyACM0"))
        .def_readwrite("vid", &DeviceInfo::vid)
        .def_readwrite("pid", &DeviceInfo::pid)
        .def_readwrite("resolution", &DeviceInfo::resolution)
        .def_readwrite("video_mode", &DeviceInfo::video_mode)
        .def_readwrite("device_address", &DeviceInfo::device_address)
        .def_readwrite("serial_port", &DeviceInfo::serial_port);

    py::class_<FrameStats>(m, "FrameStats")
        .def_readonly("frame_index",  &FrameStats::frame_index)
        .def_readonly("dropped",      &FrameStats::dropped)
        .def_readonly("short_frames", &FrameStats::short_frames)
        .def_readonly("fps",          &FrameStats::fps)
        .def("__repr__", [](const FrameStats& s) {
            return "FrameStats(frame_index=" + std::to_string(s.frame_index) +
                   ", dropped=" + std::to_string(s.dropped) +
                   ", fps=" + std::to_string(s.fps) + ")";
        });

    py::class_<PyFrame>(m, "Frame")
        .def_readonly("y16",        &PyFrame::y16)
        .def_readonly("param_line", &PyFrame::param_line)
        .def_readonly("width",      &PyFrame::width)
        .def_readonly("height",     &PyFrame::height)
        .def_readonly("mode",       &PyFrame::mode)
        .def_readonly("timestamp",  &PyFrame::timestamp,
                      "Monotonic seconds (steady_clock epoch)")
        .def_readonly("index",      &PyFrame::index)
        .def("__repr__", [](const PyFrame& f) {
            return "Frame(index=" + std::to_string(f.index) +
                   ", " + std::to_string(f.width) + "x" + std::to_string(f.height) + ")";
        });

    // -------------------------------------------------------------------
    // CmosContent constants
    // -------------------------------------------------------------------
    py::class_<CmosContent> cmos(m, "CmosContent");
    cmos.attr("YUV422")            = py::int_(CmosContent::kYUV422);
    cmos.attr("YUV422_PARAM_LINE") = py::int_(CmosContent::kYUV422_ParamLine);
    cmos.attr("Y16")               = py::int_(CmosContent::kY16);
    cmos.attr("Y16_PARAM_LINE")    = py::int_(CmosContent::kY16_ParamLine);
    cmos.attr("Y16_YUV422")        = py::int_(CmosContent::kY16_YUV422);
    cmos.attr("Y16_PARAM_LINE_YUV") = py::int_(CmosContent::kY16_ParamLine_YUV);

    // -------------------------------------------------------------------
    // Palette
    // -------------------------------------------------------------------
    py::class_<PaletteOptions>(m, "PaletteOptions")
        .def(py::init([](bool auto_range, uint16_t lo, uint16_t hi) {
                 return PaletteOptions{auto_range, lo, hi};
             }),
             py::arg("auto_range") = true,
             py::arg("lo") = 0,
             py::arg("hi") = 65535)
        .def_readwrite("auto_range", &PaletteOptions::auto_range)
        .def_readwrite("lo",         &PaletteOptions::lo)
        .def_readwrite("hi",         &PaletteOptions::hi);

    m.def("lookup_palette", [](Palette p) {
        ColormapView v = lookup_palette(p);
        py::array_t<uint8_t> arr({static_cast<py::ssize_t>(v.rgb.size() / 3),
                                  static_cast<py::ssize_t>(3)});
        std::memcpy(arr.mutable_data(), v.rgb.data(), v.rgb.size());
        return arr;
    }, py::arg("palette"),
       "Return the 256x3 uint8 RGB LUT for the given palette.");

    m.def("apply_palette",
          [](py::array_t<uint16_t, py::array::c_style | py::array::forcecast> y16,
             Palette palette, PaletteOptions opts) {
              auto buf = y16.request();
              py::ssize_t total = buf.size;
              std::vector<py::ssize_t> shape;
              if (buf.ndim == 2) {
                  shape = {buf.shape[0], buf.shape[1], 3};
              } else {
                  shape = {total, 3};
              }
              py::array_t<uint8_t> dst(shape);
              std::span<const uint16_t> src(static_cast<const uint16_t*>(buf.ptr),
                                            static_cast<size_t>(total));
              std::span<uint8_t> out(dst.mutable_data(),
                                     static_cast<size_t>(dst.size()));
              apply_palette(src, out, palette, opts);
              return dst;
          },
          py::arg("y16"), py::arg("palette"), py::arg("opts") = PaletteOptions{},
          "Apply a palette to a uint16 image, returning a uint8 RGB image.");

    // -------------------------------------------------------------------
    // Temperature
    // -------------------------------------------------------------------
    py::class_<TempStatus>(m, "TempStatus")
        .def_readonly("distance",    &TempStatus::distance)
        .def_readonly("emissivity",  &TempStatus::emissivity)
        .def_readonly("mode",        &TempStatus::mode)
        .def_readonly("unit",        &TempStatus::unit)
        .def_readonly("min_x",       &TempStatus::min_x)
        .def_readonly("min_y",       &TempStatus::min_y)
        .def_readonly("min_c",       &TempStatus::min_c)
        .def_readonly("max_x",       &TempStatus::max_x)
        .def_readonly("max_y",       &TempStatus::max_y)
        .def_readonly("max_c",       &TempStatus::max_c)
        .def_readonly("reflected_c", &TempStatus::reflected_c)
        .def_readonly("humidity",    &TempStatus::humidity)
        .def_readonly("range_high",  &TempStatus::range_high)
        .def("__repr__", [](const TempStatus& s) {
            char buf[160];
            std::snprintf(buf, sizeof(buf),
                          "TempStatus(min=%.1f@(%u,%u) max=%.1f@(%u,%u) emiss=%u%% unit=%c)",
                          s.min_c, s.min_x, s.min_y,
                          s.max_c, s.max_x, s.max_y,
                          s.emissivity, s.unit);
            return std::string(buf);
        });

    py::class_<CameraLinearCal>(m, "CameraLinearCal")
        .def(py::init<>())
        .def("ready",       &CameraLinearCal::ready)
        .def("scale",       &CameraLinearCal::scale)
        .def("offset",      &CameraLinearCal::offset)
        .def("last_status", &CameraLinearCal::last_status)
        .def("fit",
             [](CameraLinearCal& c,
                py::array_t<uint16_t, py::array::c_style | py::array::forcecast> y16,
                const TempStatus& s) {
                 return c.fit(as_u16_span(y16), s);
             },
             py::arg("y16"), py::arg("cam_status"))
        .def("temp_of",
             [](const CameraLinearCal& c, uint16_t y) { return c.temp_of(y); })
        .def("decode",
             [](const CameraLinearCal& c,
                py::array_t<uint16_t, py::array::c_style | py::array::forcecast> y16) {
                 auto buf = y16.request();
                 std::vector<py::ssize_t> shape = buf.shape;
                 py::array_t<float> out(shape);
                 c.decode(as_u16_span(y16),
                          {out.mutable_data(), static_cast<size_t>(out.size())});
                 return out;
             },
             py::arg("y16"));

    py::class_<CurveCal>(m, "CurveCal")
        .def(py::init<>())
        .def("load",
             [](CurveCal& c, bool range_high, const std::vector<double>& coeffs) {
                 c.load(range_high, std::span<const double>(coeffs.data(), coeffs.size()));
             },
             py::arg("range_high"), py::arg("coeffs"))
        .def("ready",     &CurveCal::ready, py::arg("range_high"))
        .def("temp_of",
             [](const CurveCal& c, uint16_t y, bool h) { return c.temp_of(y, h); },
             py::arg("y"), py::arg("range_high"))
        .def("decode",
             [](const CurveCal& c,
                py::array_t<uint16_t, py::array::c_style | py::array::forcecast> y16,
                bool range_high) {
                 auto buf = y16.request();
                 std::vector<py::ssize_t> shape = buf.shape;
                 py::array_t<float> out(shape);
                 c.decode(as_u16_span(y16),
                          {out.mutable_data(), static_cast<size_t>(out.size())},
                          range_high);
                 return out;
             },
             py::arg("y16"), py::arg("range_high"))
        .def("load_file", &CurveCal::load_file, py::arg("path"));

    py::class_<MeasureExtParam>(m, "MeasureExtParam")
        .def(py::init<>())
        .def_readwrite("emiss",              &MeasureExtParam::emiss)
        .def_readwrite("rel_hum",            &MeasureExtParam::rel_hum)
        .def_readwrite("distance_cm",        &MeasureExtParam::distance_cm)
        .def_readwrite("reflected_temper",   &MeasureExtParam::reflected_temper)
        .def_readwrite("atmospheric_temper", &MeasureExtParam::atmospheric_temper)
        .def_readwrite("modify_k",           &MeasureExtParam::modify_k)
        .def_readwrite("modify_b",           &MeasureExtParam::modify_b);

    py::class_<MeasureCal>(m, "MeasureCal")
        .def(py::init<>())
        .def("set_resolution", &MeasureCal::set_resolution,
             py::arg("width"), py::arg("height"))
        .def("load",           &MeasureCal::load, py::arg("path"),
             py::call_guard<py::gil_scoped_release>())
        .def("ready",          &MeasureCal::ready)
        .def("devtype",        &MeasureCal::devtype)
        .def("lenstype",       &MeasureCal::lenstype)
        .def("set_devtype",    &MeasureCal::set_devtype,  py::arg("devtype"))
        .def("set_lenstype",   &MeasureCal::set_lenstype, py::arg("lenstype"))
        .def("ext_param",      &MeasureCal::ext_param,
             py::return_value_policy::reference_internal)
        .def("set_ext_param",  &MeasureCal::set_ext_param, py::arg("p"))
        .def("convert",
             [](MeasureCal& c,
                py::array_t<uint16_t, py::array::c_style | py::array::forcecast> y16,
                py::array_t<uint16_t, py::array::c_style | py::array::forcecast> pl) {
                 auto y_buf  = y16.request();
                 auto pl_buf = pl.request();
                 std::vector<py::ssize_t> shape = y_buf.shape;
                 py::array_t<float> out(shape);
                 // Resolve span views and raw pointers BEFORE releasing the
                 // GIL — these methods touch the Python object graph.
                 std::span<const uint16_t> y_span(
                     static_cast<const uint16_t*>(y_buf.ptr),
                     static_cast<size_t>(y_buf.size));
                 std::span<const uint16_t> pl_span(
                     static_cast<const uint16_t*>(pl_buf.ptr),
                     static_cast<size_t>(pl_buf.size));
                 float* out_ptr  = out.mutable_data();
                 size_t out_size = static_cast<size_t>(out.size());
                 bool ok;
                 {
                     py::gil_scoped_release rel;
                     ok = c.convert(y_span, pl_span, {out_ptr, out_size});
                 }
                 if (!ok) throw std::runtime_error(
                     "MeasureCal::convert failed (libmeasure not loaded? "
                     "set GUIDEUSB2_MEASURE_LIB)");
                 return out;
             },
             py::arg("y16"), py::arg("param_line"))
        .def("convert_frame",
             [](MeasureCal& c, const PyFrame& f) {
                 if (f.height == 0 || f.width == 0)
                     throw std::runtime_error("frame has zero size");
                 c.set_resolution(f.width, f.height);
                 py::array_t<float> out({(py::ssize_t)f.height, (py::ssize_t)f.width});
                 auto y_buf  = f.y16.request();
                 auto pl_buf = f.param_line.request();
                 std::span<const uint16_t> y_span(
                     static_cast<const uint16_t*>(y_buf.ptr),
                     static_cast<size_t>(y_buf.size));
                 std::span<const uint16_t> pl_span(
                     static_cast<const uint16_t*>(pl_buf.ptr),
                     static_cast<size_t>(pl_buf.size));
                 float* out_ptr  = out.mutable_data();
                 size_t out_size = static_cast<size_t>(out.size());
                 bool ok;
                 {
                     py::gil_scoped_release rel;
                     ok = c.convert(y_span, pl_span, {out_ptr, out_size});
                 }
                 if (!ok) throw std::runtime_error(
                     "MeasureCal::convert failed (libmeasure not loaded? "
                     "set GUIDEUSB2_MEASURE_LIB)");
                 return out;
             },
             py::arg("frame"));

    // -------------------------------------------------------------------
    // Serial — bound but not directly constructible from Python; obtain via
    // Camera.serial.
    // -------------------------------------------------------------------
    py::class_<Serial>(m, "Serial")
        .def("send",
             [](Serial& s, uint8_t func, uint8_t page, uint8_t opt, uint32_t cmd) {
                 s.send(func, page, opt, cmd);
             },
             py::arg("func"), py::arg("page"), py::arg("option"), py::arg("command"),
             py::call_guard<py::gil_scoped_release>())
        .def("send_raw",
             [](Serial& s, py::bytes b) {
                 std::string bytes = b;  // owns a copy
                 s.send_raw({reinterpret_cast<const uint8_t*>(bytes.data()),
                             bytes.size()});
             },
             py::arg("data"),
             py::call_guard<py::gil_scoped_release>())
        .def("set_cmos_content",       &Serial::set_cmos_content,
             py::arg("value"), py::call_guard<py::gil_scoped_release>())
        .def("set_temperature_range",  &Serial::set_temperature_range,
             py::arg("high"), py::call_guard<py::gil_scoped_release>())
        .def("set_emissivity",         &Serial::set_emissivity,
             py::arg("percent"), py::call_guard<py::gil_scoped_release>())
        .def("set_distance",           &Serial::set_distance,
             py::arg("scale"), py::call_guard<py::gil_scoped_release>())
        .def("set_unit",               &Serial::set_unit,
             py::arg("unit"), py::call_guard<py::gil_scoped_release>())
        .def("set_area_analysis_mode", &Serial::set_area_analysis_mode,
             py::arg("mode"), py::call_guard<py::gil_scoped_release>())
        .def("set_palette_index",      &Serial::set_palette_index,
             py::arg("idx"), py::call_guard<py::gil_scoped_release>())
        .def("trigger_ffc",            &Serial::trigger_ffc,
             py::call_guard<py::gil_scoped_release>())
        .def("query_temp_status",      &Serial::query_temp_status,
             py::arg("retries") = 2, py::arg("wait_seconds") = 2.0,
             py::call_guard<py::gil_scoped_release>());

    // -------------------------------------------------------------------
    // Camera
    // -------------------------------------------------------------------
    py::class_<Camera::ThermographyConfig>(m, "ThermographyConfig")
        .def(py::init([](bool range_high, uint8_t emiss, uint8_t dist, char unit) {
                 return Camera::ThermographyConfig{range_high, emiss, dist, unit};
             }),
             py::arg("temp_range_high") = false,
             py::arg("emissivity") = 95,
             py::arg("distance") = 1,
             py::arg("unit") = 'C')
        .def_readwrite("temp_range_high", &Camera::ThermographyConfig::temp_range_high)
        .def_readwrite("emissivity",      &Camera::ThermographyConfig::emissivity)
        .def_readwrite("distance",        &Camera::ThermographyConfig::distance)
        .def_readwrite("unit",            &Camera::ThermographyConfig::unit);

    py::class_<Camera>(m, "Camera")
        .def(py::init<DeviceInfo>(), py::arg("info") = DeviceInfo{})
        .def_static("enumerate", &Camera::enumerate,
                    py::arg("vid") = 0x04b4, py::arg("pid") = 0xf9f9,
                    py::call_guard<py::gil_scoped_release>())
        .def("start",
             [](Camera& c, py::function on_frame, py::object on_status) {
                 // Wrap the Python callbacks so they grab the GIL on the
                 // libusb event thread.
                 auto fcb = [cb = std::move(on_frame)](const Frame& f) {
                     py::gil_scoped_acquire gil;
                     try {
                         cb(to_pyframe(f));
                     } catch (py::error_already_set& e) {
                         e.discard_as_unraisable("guideusb2 frame callback");
                     }
                 };
                 Camera::StatusCallback scb;
                 if (!on_status.is_none()) {
                     scb = [cb = std::move(on_status)](ConnectStatus s) {
                         py::gil_scoped_acquire gil;
                         try { cb(s); }
                         catch (py::error_already_set& e) {
                             e.discard_as_unraisable("guideusb2 status callback");
                         }
                     };
                 }
                 py::gil_scoped_release rel;
                 c.start(std::move(fcb), std::move(scb));
             },
             py::arg("on_frame"), py::arg("on_status") = py::none())
        .def("stop", &Camera::stop, py::call_guard<py::gil_scoped_release>())
        .def("is_streaming", &Camera::is_streaming)
        .def("serial",
             [](Camera& c) -> Serial& { return c.serial(); },
             py::return_value_policy::reference_internal)
        .def("configure_thermography",
             [](Camera& c, const Camera::ThermographyConfig& cfg) {
                 c.configure_thermography(cfg);
             },
             py::arg("config") = Camera::ThermographyConfig{},
             py::call_guard<py::gil_scoped_release>())
        .def("stats", &Camera::stats)
        .def_property_readonly("info",
             [](const Camera& c) { return c.info(); });

    // -------------------------------------------------------------------
    // Firmware upgrade — bound but unimplemented; throws when called.
    // -------------------------------------------------------------------
    m.def("upgrade_firmware",
          [](const std::string& path) { upgrade_firmware(path); },
          py::arg("path"),
          "Firmware upgrade — currently unimplemented; throws Error.");
}
