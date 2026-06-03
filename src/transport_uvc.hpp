#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <libusb-1.0/libusb.h>

#include "guideusb2/types.hpp"

namespace guideusb2 {

// Low-level UVC bulk-IN transport. Owns the libusb context, the device
// handle, the kernel-driver detach lifecycle, and a pool of async
// transfers feeding back into the frame parser.
//
// Why a separate class: keeps libusb plumbing out of camera.cpp, which
// stays focused on lifecycle + public API. Also makes a future libuvc
// or v4l2 backend a drop-in.
class UvcTransport {
public:
    // Raw chunk callback: each completed bulk-IN transfer is forwarded as
    // `(payload_after_uvc_header, payload_length, fid_bit, eof_bit)`. The
    // caller (frame_parser) reassembles full sensor frames.
    using ChunkCallback = std::function<void(const uint8_t* payload,
                                             size_t        length,
                                             bool          fid,
                                             bool          eof)>;
    using StatusCallback = std::function<void(bool connected)>;

    UvcTransport();
    ~UvcTransport();

    UvcTransport(const UvcTransport&)            = delete;
    UvcTransport& operator=(const UvcTransport&) = delete;

    // device_address: empty = first match; else libusb sysfs-style "bus-port.port..."
    // resolution + frame_interval pin the UVC probe/commit negotiation.
    void open(uint16_t vid, uint16_t pid,
              const std::string& device_address,
              Resolution         resolution,
              uint32_t           frame_interval_100ns = 200'000);  // 50 fps
    void close();
    bool is_open() const noexcept { return handle_ != nullptr; }

    void start(ChunkCallback on_chunk, StatusCallback on_status);
    void stop();

    // Resolved during open() — the parser needs this to size its frame buffer.
    int        width()  const noexcept { return resolution_.width; }
    int        height() const noexcept { return resolution_.height; }
    Resolution resolution() const noexcept { return resolution_; }
    uint32_t   xfer_size() const noexcept { return xfer_size_; }

private:
    static constexpr int kNumTransfers = 16;
    static constexpr uint8_t kEpVideo  = 0x83;
    static constexpr int kIfaceVc      = 0;
    static constexpr int kIfaceVs      = 1;

    void negotiate_uvc(uint32_t frame_interval_100ns);
    void detach_kernel(int iface);
    void reattach_kernel(int iface);
    void submit_all();
    void event_loop();
    static void LIBUSB_CALL on_transfer_static(libusb_transfer*);
    void on_transfer(libusb_transfer*);

    libusb_context*       ctx_     = nullptr;
    libusb_device_handle* handle_  = nullptr;
    Resolution            resolution_{};
    uint32_t              xfer_size_   = 0;
    std::vector<libusb_transfer*>     transfers_;
    std::vector<std::vector<uint8_t>> transfer_buffers_;
    std::vector<uint8_t>              detached_ifaces_;

    ChunkCallback  on_chunk_;
    StatusCallback on_status_;

    std::atomic<bool> streaming_{false};
    std::thread       event_thread_;
};

}
