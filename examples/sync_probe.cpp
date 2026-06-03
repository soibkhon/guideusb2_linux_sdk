// Minimal synchronous bulk-read test mirroring the Python probe verbatim.
// If THIS gets data but the async transport doesn't, the async setup is
// the culprit. If THIS also gets nothing, our negotiate_uvc has the bug.

#include <libusb-1.0/libusb.h>

#include <array>
#include <cstdio>
#include <cstring>
#include <vector>

int main() {
    libusb_context* ctx = nullptr;
    libusb_init(&ctx);
    libusb_set_option(ctx, LIBUSB_OPTION_LOG_LEVEL, LIBUSB_LOG_LEVEL_INFO);

    libusb_device_handle* h = libusb_open_device_with_vid_pid(ctx, 0x04b4, 0xf9f9);
    if (!h) { std::printf("device not found\n"); return 1; }
    libusb_set_auto_detach_kernel_driver(h, 1);

    for (int i : {0, 1}) {
        int a = libusb_kernel_driver_active(h, i);
        if (a == 1) {
            int rc = libusb_detach_kernel_driver(h, i);
            std::printf("detach iface %d rc=%d\n", i, rc);
        } else {
            std::printf("iface %d kernel-active=%d\n", i, a);
        }
    }

    int rc = libusb_claim_interface(h, 1);
    std::printf("claim rc=%d\n", rc);

    std::array<uint8_t, 48> probe{};
    probe[2] = 1; probe[3] = 8;
    uint32_t fi = 200000;
    probe[4] = fi & 0xff; probe[5] = (fi >> 8) & 0xff;
    probe[6] = (fi >> 16) & 0xff; probe[7] = (fi >> 24) & 0xff;

    rc = libusb_control_transfer(h, 0x21, 0x01, 0x0100, 1, probe.data(), 48, 500);
    std::printf("SET_CUR(probe) rc=%d\n", rc);

    std::array<uint8_t, 48> got{};
    rc = libusb_control_transfer(h, 0xA1, 0x81, 0x0100, 1, got.data(), 48, 500);
    std::printf("GET_CUR(probe) rc=%d  got[2..4]=[%u %u]  got[22..26]=[%u %u %u %u]\n",
                rc, got[2], got[3], got[22], got[23], got[24], got[25]);

    rc = libusb_control_transfer(h, 0x21, 0x01, 0x0200, 1, got.data(), 48, 500);
    std::printf("SET_CUR(commit) rc=%d\n", rc);

    uint32_t xfer = got[22] | (got[23] << 8) | (got[24] << 16) | (got[25] << 24);
    std::printf("xfer=%u\n", xfer);

    std::vector<uint8_t> buf(xfer);
    for (int i = 0; i < 5; ++i) {
        int actual = 0;
        rc = libusb_bulk_transfer(h, 0x83, buf.data(), buf.size(), &actual, 500);
        std::printf("sync bulk %d: rc=%d actual=%d\n", i, rc, actual);
        if (rc == 0 && actual > 0) {
            std::printf("  hdr [%u %u %u %u %u %u %u %u]\n",
                        buf[0], buf[1], buf[2], buf[3],
                        buf[4], buf[5], buf[6], buf[7]);
        }
    }

    libusb_release_interface(h, 1);
    libusb_close(h);
    libusb_exit(ctx);
    return 0;
}
