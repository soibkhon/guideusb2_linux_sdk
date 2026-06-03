#include "transport_uvc.hpp"

#include <libusb-1.0/libusb.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

#include "guideusb2/errors.hpp"

namespace guideusb2 {

namespace {

constexpr uint8_t kUvcSetCur = 0x01;
constexpr uint8_t kUvcGetCur = 0x81;
constexpr uint16_t kVsProbeControl  = 0x0100;  // (CT_VIDEO_PROBE_CONTROL  << 8) | 0
constexpr uint16_t kVsCommitControl = 0x0200;  // (CT_VIDEO_COMMIT_CONTROL << 8) | 0

void throw_usb(int rc, const char* what) {
    if (rc >= 0) return;
    std::string msg = std::string(what) + ": ";
    msg += libusb_strerror(static_cast<libusb_error>(rc));
    ErrorCode code = ErrorCode::UsbError;
    switch (rc) {
        case LIBUSB_ERROR_NOT_FOUND:    code = ErrorCode::NotFound;         break;
        case LIBUSB_ERROR_ACCESS:       code = ErrorCode::PermissionDenied; break;
        case LIBUSB_ERROR_BUSY:         code = ErrorCode::Busy;             break;
        case LIBUSB_ERROR_TIMEOUT:      code = ErrorCode::Timeout;          break;
        case LIBUSB_ERROR_NO_DEVICE:    code = ErrorCode::NotConnected;     break;
        default: break;
    }
    throw Error(code, std::move(msg));
}

std::string format_address(libusb_device* dev) {
    uint8_t bus  = libusb_get_bus_number(dev);
    uint8_t port_path[8];
    int n = libusb_get_port_numbers(dev, port_path, sizeof(port_path));
    std::string s = std::to_string(bus) + "-";
    for (int i = 0; i < n; ++i) {
        if (i) s += '.';
        s += std::to_string(port_path[i]);
    }
    return s;
}

}  // namespace

UvcTransport::UvcTransport() {
    int rc = libusb_init(&ctx_);
    throw_usb(rc, "libusb_init");
}

UvcTransport::~UvcTransport() {
    try { stop(); } catch (...) {}
    try { close(); } catch (...) {}
    if (ctx_) libusb_exit(ctx_);
}

void UvcTransport::open(uint16_t vid, uint16_t pid,
                        const std::string& device_address,
                        Resolution resolution,
                        uint32_t frame_interval_100ns) {
    if (handle_) throw Error(ErrorCode::Busy, "transport already open");

    libusb_device** list = nullptr;
    ssize_t n = libusb_get_device_list(ctx_, &list);
    if (n < 0) throw_usb(static_cast<int>(n), "libusb_get_device_list");

    libusb_device* chosen = nullptr;
    for (ssize_t i = 0; i < n; ++i) {
        libusb_device_descriptor d{};
        if (libusb_get_device_descriptor(list[i], &d) < 0) continue;
        if (d.idVendor != vid || d.idProduct != pid) continue;
        if (!device_address.empty() && format_address(list[i]) != device_address) continue;
        chosen = list[i];
        break;
    }
    if (!chosen) {
        libusb_free_device_list(list, 1);
        throw Error(ErrorCode::NotFound,
                    "no Guide camera matching vid:pid (or device_address)");
    }
    int rc = libusb_open(chosen, &handle_);
    libusb_free_device_list(list, 1);
    throw_usb(rc, "libusb_open");

    libusb_set_auto_detach_kernel_driver(handle_, 1);
    // Even with auto-detach, claim() may race with uvcvideo binding both
    // interfaces, so detach explicitly first. Track what we detached so
    // close() can reattach.
    detach_kernel(kIfaceVc);
    detach_kernel(kIfaceVs);

    rc = libusb_claim_interface(handle_, kIfaceVs);
    throw_usb(rc, "claim VS interface");

    resolution_ = resolution;
    negotiate_uvc(frame_interval_100ns);
}

void UvcTransport::detach_kernel(int iface) {
    int active = libusb_kernel_driver_active(handle_, iface);
    if (active == 1) {
        int rc = libusb_detach_kernel_driver(handle_, iface);
        if (rc == 0) detached_ifaces_.push_back(static_cast<uint8_t>(iface));
    }
}

void UvcTransport::reattach_kernel(int iface) {
    libusb_attach_kernel_driver(handle_, iface);
}

void UvcTransport::negotiate_uvc(uint32_t frame_interval_100ns) {
    // 48-byte probe payload. Mirrors thermal_plug417_5x5.py:
    //   <HBBI : bmHint=0, bFormatIndex=1, bFrameIndex=8, bFrameInterval
    // Frame index 8 is what the Guide f9f9 advertises for 384x288 Y16 in
    // its USB descriptor; we trust the camera to echo back the correct
    // dwMaxPayloadTransferSize.
    std::array<uint8_t, 48> probe{};
    probe[0] = 0x00; probe[1] = 0x00;     // bmHint
    probe[2] = 1;                          // bFormatIndex
    probe[3] = 8;                          // bFrameIndex
    probe[4] = static_cast<uint8_t>( frame_interval_100ns        & 0xff);
    probe[5] = static_cast<uint8_t>((frame_interval_100ns >> 8 ) & 0xff);
    probe[6] = static_cast<uint8_t>((frame_interval_100ns >> 16) & 0xff);
    probe[7] = static_cast<uint8_t>((frame_interval_100ns >> 24) & 0xff);

    int rc = libusb_control_transfer(
        handle_, 0x21, kUvcSetCur, kVsProbeControl, kIfaceVs,
        probe.data(), static_cast<uint16_t>(probe.size()), 500);
    throw_usb(rc, "UVC SET_CUR(probe)");

    std::array<uint8_t, 48> got{};
    rc = libusb_control_transfer(
        handle_, 0xA1, kUvcGetCur, kVsProbeControl, kIfaceVs,
        got.data(), static_cast<uint16_t>(got.size()), 500);
    throw_usb(rc, "UVC GET_CUR(probe)");
    // The camera's probe state is 26 bytes (UVC 1.0), not 48 (UVC 1.5). It
    // returns its real length here; we must commit *exactly* that prefix.
    // Committing a longer buffer (with zero padding) silently fails — the
    // camera negotiates but never streams. pyusb gets this right because
    // `bytes(ctrl_transfer(...))` is sized to the actual transfer.
    const uint16_t probe_len = static_cast<uint16_t>(rc);

    rc = libusb_control_transfer(
        handle_, 0x21, kUvcSetCur, kVsCommitControl, kIfaceVs,
        got.data(), probe_len, 500);
    throw_usb(rc, "UVC SET_CUR(commit)");

    // dwMaxPayloadTransferSize is at offset 22..25, little-endian.
    xfer_size_ = static_cast<uint32_t>(got[22])
               | (static_cast<uint32_t>(got[23]) << 8)
               | (static_cast<uint32_t>(got[24]) << 16)
               | (static_cast<uint32_t>(got[25]) << 24);
    if (xfer_size_ < 64 || xfer_size_ > (1u << 20)) {
        throw Error(ErrorCode::ProtocolError,
                    "implausible xfer size from UVC probe: "
                    + std::to_string(xfer_size_));
    }
}

void UvcTransport::close() {
    if (!handle_) return;
    libusb_release_interface(handle_, kIfaceVs);
    for (auto iface : detached_ifaces_) reattach_kernel(iface);
    detached_ifaces_.clear();
    libusb_close(handle_);
    handle_ = nullptr;
}

void UvcTransport::start(ChunkCallback on_chunk, StatusCallback on_status) {
    if (!handle_) throw Error(ErrorCode::NotConnected, "transport not open");
    if (streaming_.exchange(true)) return;

    on_chunk_  = std::move(on_chunk);
    on_status_ = std::move(on_status);

    transfers_.resize(kNumTransfers);
    transfer_buffers_.assign(kNumTransfers, std::vector<uint8_t>(xfer_size_));
    for (int i = 0; i < kNumTransfers; ++i) {
        transfers_[i] = libusb_alloc_transfer(0);
        if (!transfers_[i]) throw Error(ErrorCode::Internal, "alloc_transfer");
        libusb_fill_bulk_transfer(
            transfers_[i], handle_, kEpVideo,
            transfer_buffers_[i].data(),
            static_cast<int>(xfer_size_),
            &UvcTransport::on_transfer_static, this, 0 /* no timeout */);
    }

    submit_all();
    event_thread_ = std::thread([this]{ event_loop(); });

    if (on_status_) on_status_(true);
}

void UvcTransport::submit_all() {
    for (auto* t : transfers_) {
        int rc = libusb_submit_transfer(t);
        if (rc != 0) throw_usb(rc, "submit_transfer");
    }
}

void UvcTransport::stop() {
    if (!streaming_.exchange(false)) return;

    // Cancel all in-flight, then drain the event loop until completions arrive.
    for (auto* t : transfers_) if (t) libusb_cancel_transfer(t);
    if (event_thread_.joinable()) event_thread_.join();

    for (auto* t : transfers_) if (t) libusb_free_transfer(t);
    transfers_.clear();
    transfer_buffers_.clear();

    if (on_status_) on_status_(false);
}

void UvcTransport::event_loop() {
    while (streaming_.load(std::memory_order_acquire)) {
        timeval tv{.tv_sec = 0, .tv_usec = 100'000};
        libusb_handle_events_timeout_completed(ctx_, &tv, nullptr);
    }
    // Drain pending completions after cancel().
    for (int i = 0; i < 100; ++i) {
        timeval tv{.tv_sec = 0, .tv_usec = 10'000};
        libusb_handle_events_timeout_completed(ctx_, &tv, nullptr);
    }
}

void LIBUSB_CALL UvcTransport::on_transfer_static(libusb_transfer* t) {
    static_cast<UvcTransport*>(t->user_data)->on_transfer(t);
}

void UvcTransport::on_transfer(libusb_transfer* t) {
    const bool still_running = streaming_.load(std::memory_order_acquire);
    if (!still_running) return;  // shutting down; let the loop reap

    if (t->status == LIBUSB_TRANSFER_COMPLETED && t->actual_length >= 12) {
        const uint8_t* buf = t->buffer;
        uint8_t hlen  = buf[0];
        uint8_t flags = buf[1];
        if (hlen >= 2 && hlen <= t->actual_length) {
            bool fid = flags & 0x01;
            bool eof = flags & 0x02;
            on_chunk_(buf + hlen,
                      static_cast<size_t>(t->actual_length - hlen),
                      fid, eof);
        }
    }
    // Resubmit unless we're shutting down or the transfer was cancelled.
    if (streaming_.load(std::memory_order_acquire) &&
        t->status != LIBUSB_TRANSFER_CANCELLED) {
        libusb_submit_transfer(t);
    }
}

}  // namespace guideusb2
