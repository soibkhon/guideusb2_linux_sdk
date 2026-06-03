#!/usr/bin/env python3
# End-to-end smoke test for guideusb2 Python bindings.
# Run from the SDK root after a build with -DGUIDEUSB2_BUILD_PYTHON=ON:
#   PYTHONPATH=build/python python3 python/tests/smoke.py /dev/ttyACM0

import sys
import threading
import time

import numpy as np

import guideusb2 as g

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
TARGET_FRAMES = 100
# Threshold is loose because configure_thermography() triggers an FFC that
# pauses output ~1 s right before this measurement window starts; the EMA
# carries that gap. The C++ hello_stream from a warm camera shows ~45 fps.
FPS_THRESHOLD = 20.0


def step(label):
    print(f"\n=== {label} ===")


def main():
    step(f"1. enumerate (port={PORT})")
    devs = g.Camera.enumerate()
    print(f"  PLUG417 devices: {devs}")
    assert devs, "no PLUG417 found on bus"

    step("2. construct camera")
    info = g.DeviceInfo(serial_port=PORT)
    cam = g.Camera(info)
    print(f"  serial_port={cam.info.serial_port}  resolution="
          f"{cam.info.resolution.width}x{cam.info.resolution.height}")

    step("3. configure_thermography")
    cam.configure_thermography(g.ThermographyConfig(emissivity=95))
    print("  config applied")

    # Query before the first start/stop cycle. Integration_test shows the
    # query becomes flaky after multiple start/stops — see project memory.
    step("4. query_temp_status (pre-stream)")
    status = None
    for attempt in range(3):
        status = cam.serial().query_temp_status(retries=2, wait_seconds=2.0)
        if status is not None:
            break
        print(f"  attempt {attempt + 1}: no response, retrying")
    assert status is not None, "query_temp_status returned None"
    print(f"  min={status.min_c:.1f}C@({status.min_x},{status.min_y}) "
          f"max={status.max_c:.1f}C@({status.max_x},{status.max_y}) "
          f"emiss={status.emissivity}% unit={status.unit}")

    step(f"5. capture {TARGET_FRAMES} frames")
    received = []
    done = threading.Event()

    def on_frame(f):
        received.append(f)
        if len(received) >= TARGET_FRAMES:
            done.set()

    cam.start(on_frame)
    if not done.wait(timeout=15.0):
        cam.stop()
        raise RuntimeError(f"only got {len(received)} frames in 15 s")
    stats = cam.stats()
    cam.stop()
    print(f"  collected {len(received)} frames, fps={stats.fps:.1f} "
          f"(dropped={stats.dropped} short={stats.short_frames})")
    assert stats.fps >= FPS_THRESHOLD, f"fps {stats.fps:.1f} < {FPS_THRESHOLD}"

    last = received[-1]
    assert last.y16.shape == (288, 384), last.y16.shape
    assert last.y16.dtype == np.uint16
    assert last.param_line.size > 0
    print(f"  last frame: shape={last.y16.shape} dtype={last.y16.dtype} "
          f"center={last.y16[144, 192]}")

    # Grab the last clean frame from this same session — paramLine magic
    # must be 0x55AA. After a stop/start the alignment can be off (the
    # known multi-restart flakiness from the project memory), so we work
    # from this single streaming session.
    clean = [f for f in received if f.param_line.size > 0
             and f.param_line[0] == 0x55AA]
    assert clean, "no frames with intact paramLine magic in this session"

    step("6. MeasureCal.convert_frame")
    mc = g.MeasureCal()
    import os
    explicit = os.environ.get("GUIDEUSB2_MEASURE_LIB",
                              "/home/thor_wc/Downloads/guide_thermal_test/libmeasure.so")
    ok = mc.load(explicit)
    print(f"  load() ok={ok} ready={mc.ready()} dev={mc.devtype()} lens={mc.lenstype()}")
    assert ok and mc.ready(), "libmeasure failed to load"
    # Reuse the freshly-captured clean frame from step 5 — the camera's
    # paramLine alignment can drift across stop/start cycles.
    frame = clean[-1]
    print(f"  using frame from step 5: y16={frame.y16.shape} "
          f"param_line.size={frame.param_line.size} "
          f"magic=0x{frame.param_line[0]:04x}")
    temps = mc.convert_frame(frame)
    assert temps.shape == (288, 384), temps.shape
    assert temps.dtype == np.float32
    finite = temps[np.isfinite(temps)]
    print(f"  temps: min={finite.min():.1f}C max={finite.max():.1f}C "
          f"mean={finite.mean():.1f}C  vs camera status min={status.min_c:.1f}C "
          f"max={status.max_c:.1f}C")
    # Loose check: peak-temp pixel within 20 C of the camera-reported max.
    assert abs(finite.max() - status.max_c) < 20.0, (
        f"MeasureCal max {finite.max():.1f} too far from camera {status.max_c:.1f}")

    step("7. apply_palette on the frame")
    rgb = g.apply_palette(frame.y16, g.Palette.IronRed)
    assert rgb.shape == (288, 384, 3) and rgb.dtype == np.uint8
    print(f"  rgb shape={rgb.shape} dtype={rgb.dtype} "
          f"center_pix={tuple(rgb[144, 192])}")

    print("\n[OK] all smoke checks passed")


if __name__ == "__main__":
    main()
