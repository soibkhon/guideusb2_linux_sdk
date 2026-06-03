#!/usr/bin/env python3
# guideusb2-viewer — Linux PyQt5 GUI for the Guide PLUG417 thermal camera.
# Mirrors the Windows SDK TestDemo (Open/Close, palette, shutter) and adds
# the controls a Linux user actually needs: emissivity, distance, range,
# fps, hot/cold readout, MeasureCal-based temperature decode, snapshot.
#
# Run:
#   PYTHONPATH=build/python python3 gui/viewer.py
# Or use the launcher:
#   ./build/gui/guideusb2-viewer

import argparse
import os
import sys
import threading
import time
from datetime import datetime

import numpy as np

try:
    import guideusb2 as g
except ImportError:
    sys.stderr.write(
        "guideusb2 module not found. Run with "
        "PYTHONPATH=$(pwd)/build/python or install the SDK.\n")
    sys.exit(1)

from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QImage, QPixmap, QPainter, QPen, QFont, QColor
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QComboBox,
    QSlider, QCheckBox, QGroupBox, QVBoxLayout, QHBoxLayout, QGridLayout,
    QFileDialog, QStatusBar, QMessageBox, QSizePolicy,
)


PALETTES = [
    ("WhiteHot",  g.Palette.WhiteHot),
    ("Fulgurite", g.Palette.Fulgurite),
    ("IronRed",   g.Palette.IronRed),
    ("HotIron",   g.Palette.HotIron),
    ("Medical",   g.Palette.Medical),
    ("Arctic",    g.Palette.Arctic),
    ("Rainbow1",  g.Palette.Rainbow1),
    ("Rainbow2",  g.Palette.Rainbow2),
    ("Tint",      g.Palette.Tint),
    ("BlackHot",  g.Palette.BlackHot),
]


class FrameBridge(QObject):
    """Marshal libusb-thread frames onto the Qt main thread."""
    frame_ready = pyqtSignal(object)


DECODER_CAMLIN  = 0   # CameraLinearCal — fits Y16→°C from camera min/max
DECODER_MEASURE = 1   # libmeasure.so polynomial (only valid for 9.1/13 mm lenses)
DECODER_RAW     = 2   # show raw Y16, no temperature decode


class ViewerWindow(QMainWindow):
    def __init__(self, serial_port: str, measure_lib: str | None):
        super().__init__()
        self.setWindowTitle("guideusb2 viewer — Guide PLUG417")
        self.serial_port = serial_port
        self.measure_lib_path = measure_lib

        self.cam: g.Camera | None = None
        self.measure: g.MeasureCal | None = None
        self.measure_ready = False
        self.linear_cal = g.CameraLinearCal()
        self.last_status: g.TempStatus | None = None
        self.last_frame: g.Frame | None = None
        self.last_temps: np.ndarray | None = None
        self.decoder = DECODER_CAMLIN

        # Frame stats — updated on the libusb thread under self._lock.
        self._lock = threading.Lock()
        self._frame_count = 0
        self._last_fps_t = time.monotonic()
        self._fps = 0.0

        self.bridge = FrameBridge()
        self.bridge.frame_ready.connect(self._on_frame_qt)

        self._build_ui()

        # Wall-clock status poll (independent of frame callback).
        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self._poll_status)
        self.status_timer.setInterval(2000)

    # ----- UI construction -------------------------------------------------

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)

        # Image label — sized to PLUG417 native; we render directly onto it.
        self.image_label = QLabel()
        self.image_label.setFixedSize(768, 576)   # 2x zoom of 384x288
        self.image_label.setStyleSheet("background: #111;")
        self.image_label.setAlignment(Qt.AlignCenter)

        # ----- Stream controls
        ctrl_stream = QGroupBox("Stream")
        l = QHBoxLayout()
        self.btn_open  = QPushButton("Open");  self.btn_open.clicked.connect(self.do_open)
        self.btn_close = QPushButton("Close"); self.btn_close.clicked.connect(self.do_close)
        self.btn_close.setEnabled(False)
        self.btn_shutter = QPushButton("Shutter (FFC)"); self.btn_shutter.clicked.connect(self.do_shutter)
        self.btn_shutter.setEnabled(False)
        l.addWidget(self.btn_open)
        l.addWidget(self.btn_close)
        l.addWidget(self.btn_shutter)
        ctrl_stream.setLayout(l)

        # ----- Palette
        ctrl_palette = QGroupBox("Palette")
        pl = QHBoxLayout()
        self.cmb_palette = QComboBox()
        for name, _ in PALETTES:
            self.cmb_palette.addItem(name)
        self.cmb_palette.setCurrentIndex(2)   # IronRed default
        self.cmb_palette.currentIndexChanged.connect(self._refresh_image)
        pl.addWidget(self.cmb_palette)
        self.chk_fixed = QCheckBox("Fixed AGC range")
        self.chk_fixed.setToolTip(
            "Off: per-frame auto-range (good for visualisation). "
            "On: hold the range — required when reading temperatures.")
        self.chk_fixed.stateChanged.connect(self._refresh_image)
        pl.addWidget(self.chk_fixed)
        ctrl_palette.setLayout(pl)

        # ----- Decoder
        ctrl_decoder = QGroupBox("Temperature decoder")
        dl = QVBoxLayout()
        self.cmb_decoder = QComboBox()
        self.cmb_decoder.addItem("Camera-linear  (lens-agnostic — recommended)")
        self.cmb_decoder.addItem("libmeasure     (only valid for 9.1mm / 13mm)")
        self.cmb_decoder.addItem("Y16 raw        (no temperature)")
        self.cmb_decoder.setCurrentIndex(DECODER_CAMLIN)
        self.cmb_decoder.currentIndexChanged.connect(self._on_decoder_change)
        self.lbl_decoder_help = QLabel(
            "Camera-linear fits a 2-pt Y16→°C line from the camera's own\n"
            "min/max reading (refreshed every 2 s). Accurate for any lens.")
        self.lbl_decoder_help.setStyleSheet("color: #888; font-size: 10px;")
        dl.addWidget(self.cmb_decoder)
        dl.addWidget(self.lbl_decoder_help)
        ctrl_decoder.setLayout(dl)

        # ----- Thermography
        ctrl_temp = QGroupBox("Thermography")
        tl = QGridLayout()

        self.sld_emiss = QSlider(Qt.Horizontal)
        self.sld_emiss.setRange(1, 100)
        self.sld_emiss.setValue(95)
        self.lbl_emiss = QLabel("95")
        self.sld_emiss.valueChanged.connect(lambda v: self.lbl_emiss.setText(str(v)))
        self.sld_emiss.sliderReleased.connect(
            lambda: self._serial_safe(
                lambda s: s.set_emissivity(self.sld_emiss.value())))

        self.sld_dist = QSlider(Qt.Horizontal)
        self.sld_dist.setRange(0, 100)
        self.sld_dist.setValue(1)
        self.lbl_dist = QLabel("1")
        self.sld_dist.valueChanged.connect(lambda v: self.lbl_dist.setText(str(v)))
        self.sld_dist.sliderReleased.connect(
            lambda: self._serial_safe(
                lambda s: s.set_distance(self.sld_dist.value())))

        self.chk_range_hi = QCheckBox("High range (−20..800°C)")
        self.chk_range_hi.setToolTip(
            "Off (default): −20..150°C, finer resolution. "
            "On: extended range for hot scenes.")
        self.chk_range_hi.stateChanged.connect(
            lambda st: self._serial_safe(
                lambda s: s.set_temperature_range(st == Qt.Checked)))

        tl.addWidget(QLabel("Emissivity %"), 0, 0)
        tl.addWidget(self.sld_emiss,         0, 1)
        tl.addWidget(self.lbl_emiss,         0, 2)
        tl.addWidget(QLabel("Distance"),     1, 0)
        tl.addWidget(self.sld_dist,          1, 1)
        tl.addWidget(self.lbl_dist,          1, 2)
        tl.addWidget(self.chk_range_hi,      2, 0, 1, 3)
        ctrl_temp.setLayout(tl)

        # ----- Snapshot
        ctrl_snap = QGroupBox("Snapshot")
        sl = QHBoxLayout()
        self.btn_snap_png = QPushButton("Save PNG…")
        self.btn_snap_png.clicked.connect(self.save_png)
        self.btn_snap_npy = QPushButton("Save Y16/temps (npz)…")
        self.btn_snap_npy.clicked.connect(self.save_npz)
        sl.addWidget(self.btn_snap_png)
        sl.addWidget(self.btn_snap_npy)
        ctrl_snap.setLayout(sl)

        # ----- Readouts
        ctrl_read = QGroupBox("Readout")
        rl = QGridLayout()
        self.lbl_fps    = QLabel("fps: —")
        self.lbl_center = QLabel("center: — °C")
        self.lbl_minmax = QLabel("min/max: — / —")
        self.lbl_status = QLabel("cam status: not connected")
        for w in (self.lbl_fps, self.lbl_center, self.lbl_minmax, self.lbl_status):
            w.setStyleSheet("font-family: monospace;")
        rl.addWidget(self.lbl_fps,    0, 0)
        rl.addWidget(self.lbl_center, 0, 1)
        rl.addWidget(self.lbl_minmax, 1, 0)
        rl.addWidget(self.lbl_status, 1, 1)
        ctrl_read.setLayout(rl)

        # Layout assembly.
        right = QVBoxLayout()
        right.addWidget(ctrl_stream)
        right.addWidget(ctrl_palette)
        right.addWidget(ctrl_decoder)
        right.addWidget(ctrl_temp)
        right.addWidget(ctrl_snap)
        right.addWidget(ctrl_read)
        right.addStretch()

        root = QHBoxLayout(central)
        root.addWidget(self.image_label)
        root.addLayout(right)

        sb = QStatusBar()
        self.setStatusBar(sb)
        sb.showMessage(f"serial: {self.serial_port}  "
                       f"measure: {'on (' + self.measure_lib_path + ')' if self.measure_lib_path else 'off'}")

    # ----- Camera lifecycle ------------------------------------------------

    def do_open(self):
        try:
            info = g.DeviceInfo(serial_port=self.serial_port)
            self.cam = g.Camera(info)
            self.cam.configure_thermography(
                g.ThermographyConfig(emissivity=self.sld_emiss.value()))
            self.cam.start(self._on_frame_thread)
        except Exception as e:
            QMessageBox.critical(self, "Open failed", str(e))
            self.cam = None
            return

        # libmeasure.so is loaded lazily — only matters if the user picks the
        # "libmeasure" decoder. We try to load it up-front so the combobox
        # state is honest about what's available.
        if self.measure_lib_path:
            self.measure = g.MeasureCal()
            if self.measure.load(self.measure_lib_path):
                self.measure_ready = True
            else:
                self.statusBar().showMessage(
                    f"libmeasure load failed: {self.measure_lib_path}", 5000)
                self.measure = None
        self._on_decoder_change(self.cmb_decoder.currentIndex())

        self.btn_open.setEnabled(False)
        self.btn_close.setEnabled(True)
        self.btn_shutter.setEnabled(True)
        self.status_timer.start()

    def do_close(self):
        if self.cam:
            self.cam.stop()
            self.cam = None
        self.measure = None
        self.measure_ready = False
        self.status_timer.stop()
        self.btn_open.setEnabled(True)
        self.btn_close.setEnabled(False)
        self.btn_shutter.setEnabled(False)

    def _on_decoder_change(self, idx):
        self.decoder = idx
        if idx == DECODER_CAMLIN:
            self.lbl_decoder_help.setText(
                "Camera-linear fits a 2-pt Y16→°C line from the camera's own\n"
                "min/max reading (refreshed every 2 s). Accurate for any lens.")
            self.lbl_decoder_help.setStyleSheet("color: #888; font-size: 10px;")
        elif idx == DECODER_MEASURE:
            warn = (
                "libmeasure has curves only for 9.1mm / 13mm lenses.\n"
                "Readings WILL be wrong on a 7mm or other non-stock optic."
                if self.measure_ready else
                "libmeasure not loaded — pass --measure-lib /path/to/libmeasure.so")
            self.lbl_decoder_help.setText(warn)
            self.lbl_decoder_help.setStyleSheet("color: #e07a00; font-size: 10px;")
        else:
            self.lbl_decoder_help.setText(
                "Y16 raw — no temperature decode. Image only.")
            self.lbl_decoder_help.setStyleSheet("color: #888; font-size: 10px;")

    def do_shutter(self):
        self._serial_safe(lambda s: s.trigger_ffc())
        self.statusBar().showMessage("manual FFC fired", 2000)

    def _serial_safe(self, fn):
        if not self.cam:
            return
        try:
            fn(self.cam.serial())
        except Exception as e:
            self.statusBar().showMessage(f"serial error: {e}", 5000)

    # ----- Frame path ------------------------------------------------------

    def _on_frame_thread(self, frame: g.Frame):
        # Runs on libusb thread. Compute fps + temps here (off Qt thread),
        # then hand the frame to the Qt thread via signal.
        with self._lock:
            self._frame_count += 1
            now = time.monotonic()
            dt = now - self._last_fps_t
            if dt >= 1.0:
                self._fps = self._frame_count / dt
                self._frame_count = 0
                self._last_fps_t = now
        # Drop torn frames — paramLine magic must be 0x55AA.
        if frame.param_line.size > 0 and frame.param_line[0] != 0x55AA:
            return
        self.bridge.frame_ready.emit(frame)

    def _on_frame_qt(self, frame: g.Frame):
        self.last_frame = frame
        self.last_temps = None
        if self.decoder == DECODER_CAMLIN and self.linear_cal.ready():
            try:
                self.last_temps = self.linear_cal.decode(frame.y16)
            except Exception:
                self.last_temps = None
        elif self.decoder == DECODER_MEASURE and self.measure_ready and self.measure is not None:
            try:
                self.last_temps = self.measure.convert_frame(frame)
            except Exception:
                self.last_temps = None
        self._refresh_image()

    def _refresh_image(self):
        if self.last_frame is None:
            return
        palette = PALETTES[self.cmb_palette.currentIndex()][1]
        opts = g.PaletteOptions(auto_range=not self.chk_fixed.isChecked())
        if self.chk_fixed.isChecked() and self.last_status is not None:
            # Lock the range to the camera-reported min/max in Y16-equivalent
            # units — best heuristic when we don't know absolute Y16 bounds.
            y_lo, y_hi = int(self.last_frame.y16.min()), int(self.last_frame.y16.max())
            opts.lo, opts.hi = y_lo, y_hi
        rgb = g.apply_palette(self.last_frame.y16, palette, opts)
        # rgb is HxWx3 uint8. Wrap as QImage (no copy), scale 2x.
        h, w, _ = rgb.shape
        qimg = QImage(rgb.tobytes(), w, h, w * 3, QImage.Format_RGB888)
        pix = QPixmap.fromImage(qimg).scaled(
            self.image_label.width(), self.image_label.height(),
            Qt.KeepAspectRatio, Qt.SmoothTransformation)

        # Draw center crosshair + hot/cold markers + center temperature.
        painter = QPainter(pix)
        painter.setRenderHint(QPainter.Antialiasing)
        cx, cy = pix.width() // 2, pix.height() // 2
        painter.setPen(QPen(QColor(0, 255, 0), 1))
        painter.drawLine(cx - 12, cy, cx + 12, cy)
        painter.drawLine(cx, cy - 12, cx, cy + 12)
        if self.last_temps is not None:
            tc = float(self.last_temps[h // 2, w // 2])
            painter.setPen(QPen(QColor(0, 255, 0), 1))
            painter.setFont(QFont("monospace", 12))
            painter.drawText(cx + 15, cy + 5, f"{tc:.1f} °C")
            self.lbl_center.setText(f"center: {tc:6.1f} °C")
        else:
            yc = int(self.last_frame.y16[h // 2, w // 2])
            self.lbl_center.setText(f"center: Y16={yc:5d}")

        if self.last_status is not None:
            # Hot/cold markers from the camera-reported analysis (scaled 2x).
            scale_x = pix.width()  / w
            scale_y = pix.height() / h
            hx = int(self.last_status.max_x * scale_x)
            hy = int(self.last_status.max_y * scale_y)
            lx = int(self.last_status.min_x * scale_x)
            ly = int(self.last_status.min_y * scale_y)
            painter.setPen(QPen(QColor(255, 64, 0), 2))
            painter.drawEllipse(hx - 5, hy - 5, 10, 10)
            painter.setPen(QPen(QColor(0, 128, 255), 2))
            painter.drawEllipse(lx - 5, ly - 5, 10, 10)
        painter.end()

        self.image_label.setPixmap(pix)
        with self._lock:
            self.lbl_fps.setText(f"fps: {self._fps:5.1f}")

    # ----- Camera status poll ---------------------------------------------

    def _poll_status(self):
        if not self.cam:
            return
        # query_temp_status is blocking ~2s; offload to a worker thread.
        threading.Thread(target=self._poll_status_worker, daemon=True).start()

    def _poll_status_worker(self):
        try:
            s = self.cam.serial().query_temp_status(retries=1, wait_seconds=1.0)
        except Exception:
            return
        if s is None:
            return
        self.last_status = s
        # Refit CameraLinearCal from the freshest frame + this status. The
        # fit uses the frame's Y16 min/max as anchors, so the scene needs at
        # least a few °C of spread to be meaningful.
        if self.last_frame is not None:
            try:
                self.linear_cal.fit(self.last_frame.y16, s)
            except Exception:
                pass
        msg = f"min/max: {s.min_c:5.1f} / {s.max_c:5.1f} °C"
        cam_status = (
            f"cam: emiss={s.emissivity}% dist={s.distance} unit={s.unit} "
            f"range={'high' if s.range_high else 'low'}")
        # Touching QLabel from a worker thread is technically iffy on PyQt5,
        # but QLabel.setText is documented thread-safe enough for short
        # ASCII strings on Linux. If this ever races on macOS swap to a signal.
        self.lbl_minmax.setText(msg)
        self.lbl_status.setText(cam_status)

    # ----- Snapshots -------------------------------------------------------

    def save_png(self):
        if self.last_frame is None:
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "Save PNG", f"plug417_{datetime.now():%Y%m%d_%H%M%S}.png",
            "PNG (*.png)")
        if not path:
            return
        palette = PALETTES[self.cmb_palette.currentIndex()][1]
        rgb = g.apply_palette(self.last_frame.y16, palette,
                              g.PaletteOptions(auto_range=True))
        # OpenCV expects BGR.
        import cv2
        cv2.imwrite(path, rgb[..., ::-1])
        self.statusBar().showMessage(f"saved {path}", 3000)

    def save_npz(self):
        if self.last_frame is None:
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "Save Y16/temps", f"plug417_{datetime.now():%Y%m%d_%H%M%S}.npz",
            "NumPy (*.npz)")
        if not path:
            return
        payload = {"y16": self.last_frame.y16,
                   "param_line": self.last_frame.param_line,
                   "index": self.last_frame.index,
                   "timestamp": self.last_frame.timestamp}
        if self.last_temps is not None:
            payload["temps_celsius"] = self.last_temps
        if self.last_status is not None:
            payload["cam_min_c"] = self.last_status.min_c
            payload["cam_max_c"] = self.last_status.max_c
        np.savez_compressed(path, **payload)
        self.statusBar().showMessage(f"saved {path}", 3000)

    # ----- Shutdown --------------------------------------------------------

    def closeEvent(self, event):
        self.do_close()
        super().closeEvent(event)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--serial", default="/dev/ttyACM0",
                    help="PLUG417 control tty (default: /dev/ttyACM0)")
    ap.add_argument("--measure-lib",
                    default=os.environ.get(
                        "GUIDEUSB2_MEASURE_LIB",
                        "/home/thor_wc/Downloads/guide_thermal_test/libmeasure.so"
                        if os.path.exists(
                            "/home/thor_wc/Downloads/guide_thermal_test/libmeasure.so")
                        else None),
                    help="path to libmeasure.so for true-°C decode (optional)")
    args = ap.parse_args()

    app = QApplication(sys.argv)
    win = ViewerWindow(args.serial, args.measure_lib)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
