# guideusb2 — Linux SDK for Guide PLUG417 thermal cameras

Linux-native C++20 SDK for the Guide PLUG417 family of uncooled infrared
thermal cameras (USB ID `04b4:f9f9`). API-equivalent to the Windows-only
`GuideUSB2LiveStream.dll` (shipped in
`SDK/usb2.0_win_sdk_v1.2_20230323/`), with a modern callback-based
surface designed for embedded use and ROS2 integration.

## Status

| Component               | State                                                   |
|-------------------------|---------------------------------------------------------|
| UVC bulk-IN streaming   | Working (~45 fps on Jetson, 384×288 Y16+paramLine)      |
| Serial command channel  | Working (full PLUG417 page coverage via libplug417serial)|
| Thermography config     | Working (`Camera::configure_thermography`)              |
| Palette LUTs            | Approximate — exact Windows curves TBD                  |
| Temperature decode      | Linear camera-fit only — polynomial path needs coeffs   |
| Firmware upgrade        | Stub — needs Windows-side pcap to reverse-engineer      |
| Python bindings         | Working (`pip`-less dev workflow, numpy frames)         |
| ROS2 node               | Skeleton (publishes Image + Temperature)                |

## Build

```bash
sudo apt install libusb-1.0-0-dev cmake build-essential pkg-config
# build libplug417serial.so first (one-time):
cd ~/Downloads/plug417serial && make
# then the SDK:
cd ~/Downloads/guideusb2_linux_sdk
cmake -B build
cmake --build build -j
```

## Run the smoke test

```bash
build/examples/probe_status /dev/ttyACM1      # serial-only check
build/examples/hello_stream --serial /dev/ttyACM1 --seconds 5
```

`hello_stream` is the Linux counterpart of the Windows `Demo.cpp` that
ships with the original USB SDK. Streams for N seconds, prints fps +
center pixel + camera min/max status.

## Quick API tour

```cpp
#include <guideusb2/guideusb2.hpp>

using namespace guideusb2;

DeviceInfo info{};
info.serial_port = "/dev/ttyACM1";   // empty = streaming only, no serial
Camera cam(info);

// Optional: push the standard indoor thermography config (emiss, range,
// CMOS=Y16+paramLine, time filter off, full-screen min/max, FFC).
cam.configure_thermography({.emissivity = 95, .temp_range_high = false});

cam.start([&](const Frame& f) {
    // Hot path — runs on the libusb event thread. Copy what you need
    // and offload to your own pool.
    auto center = f.y16[f.height/2 * f.width + f.width/2];
    // f.param_line[…] for temperature decode
});

// Camera::serial() exposes the PLUG417 command channel. Throws
// NotConnected if DeviceInfo::serial_port was empty.
auto status = cam.serial().query_temp_status();
if (status) {
    fmt::print("hot {:.1f}C cold {:.1f}C\n", status->max_c, status->min_c);
}

cam.stop();
```

## Python bindings

Mirror of the C++ API. Build with `-DGUIDEUSB2_BUILD_PYTHON=ON`, then
run from the build tree:

```bash
sudo apt install pybind11-dev python3-numpy
cmake -B build -DGUIDEUSB2_BUILD_PYTHON=ON
cmake --build build -j
PYTHONPATH=build/python python3 python/tests/smoke.py /dev/ttyACM0
```

Minimal example:

```python
import guideusb2 as g

cam = g.Camera(g.DeviceInfo(serial_port="/dev/ttyACM0"))
cam.configure_thermography(g.ThermographyConfig(emissivity=95))

def on_frame(f):
    # f.y16 is a numpy uint16 ndarray with shape (height, width) — owned
    # copy, safe to stash past the callback.
    print(f.index, f.y16[144, 192])

cam.start(on_frame)
```

For thermography, set `GUIDEUSB2_MEASURE_LIB=/path/to/libmeasure.so` and
use `g.MeasureCal()`:

```python
mc = g.MeasureCal()
temps_celsius = mc.convert_frame(frame)   # float32 numpy (H, W)
```

## Permissions

Without a udev rule you'll need `sudo` to open the camera. Install:

```bash
sudo cp packaging/99-guide-usb2.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
```

(also unbinds `uvcvideo` automatically — without that, the kernel grabs
the camera and our `libusb_detach_kernel_driver` is racy.)

## Why the Linux SDK exists

The vendor distributes only a Windows DLL SDK and a "Linux SDK" that
turns out to be cross-compilation toolchains, not a library. This
project ports the Windows `GuideUSB2LiveStream.dll` surface to a clean
C++ API on top of:

- libusb-1.0 for the UVC bulk-IN streaming path (uvcvideo can't drive
  this camera correctly — Y16 BE in a YUYV container confuses the
  kernel format negotiation)
- the existing `libplug417serial.so` (separate project) for the serial
  command channel — same wire protocol as the Windows `comm.dll`

## Layout

```
include/guideusb2/    public headers (camera, serial, palette, temperature, …)
src/                  implementation
  transport_uvc.cpp     libusb async bulk-IN pool + UVC probe/commit
  frame_parser.cpp      Y16 BE→LE + paramLine split
  serial.cpp            wraps libplug417serial with C++ idioms
  palette.cpp           10 colormap LUTs
  temperature.cpp       linear fit + polynomial decode
  camera.cpp            top-level Camera owning the above
examples/             hello_stream, probe_status, sync_probe diagnostic
ros2/guideusb2_ros2/  ament_cmake package, publishes Image + Temperature
python/               pybind11 bindings (bindings.cpp) + smoke test
cmake/                FindPlug417Serial.cmake
```

## Known traps

- **UVC 1.0 probe-state length**: this camera returns 26 bytes for
  `GET_CUR(VS_PROBE_CONTROL)`, not 48. Committing a zero-padded 48-byte
  buffer succeeds at the control level but the camera silently stops
  streaming. See `src/transport_uvc.cpp::negotiate_uvc`.
- **Config order**: change CMOS content (serial) *before* the UVC
  probe/commit, otherwise the commit's negotiated format mismatches what
  the camera will produce after the CMOS change. The SDK handles this by
  deferring `transport.open()` to `Camera::start()`.
- **Cold-boot serial timeouts**: after a USB replug the camera takes 2–4
  seconds before responding to serial commands. The first
  `query_temp_status` call may return `nullopt`; retry.
