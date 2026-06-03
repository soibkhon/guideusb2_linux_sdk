#include "guideusb2/serial.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

// libplug417serial.so was built with DEBUG defined (the symbol
// `plug417serial_debug_level_set` is exported, see `nm -D`). The
// public header collapses the prototype into a `static inline` stub
// unless DEBUG is also defined at consumer-include time, which then
// conflicts with that prototype. Define DEBUG here so we pick up the
// extern prototype that actually resolves at link time.
#define DEBUG 1
extern "C" {
#include <plug417serial.h>
}

#include "guideusb2/errors.hpp"

namespace guideusb2 {

namespace {

// Open a parallel raw 8N1 115200 fd on the same tty. libplug417serial
// already holds one descriptor; the kernel multiplexes reads/writes for
// us, so we use this second fd to scan for async data responses that the
// C library's `plug417_request` can't catch (its loop returns after the
// 1-byte handshake).
int open_parallel_tty(const std::string& path) {
    int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY);
    if (fd < 0) return -1;
    termios t{};
    if (tcgetattr(fd, &t) != 0) { ::close(fd); return -1; }
    cfmakeraw(&t);
    cfsetispeed(&t, B115200);
    cfsetospeed(&t, B115200);
    t.c_cflag |= (CLOCAL | CREAD);
    t.c_cflag &= ~CSTOPB;
    t.c_cflag &= ~PARENB;
    t.c_cflag &= ~CRTSCTS;
    t.c_cc[VMIN]  = 0;
    t.c_cc[VTIME] = 2;  // 200 ms inter-byte timeout
    if (tcsetattr(fd, TCSANOW, &t) != 0) { ::close(fd); return -1; }
    tcflush(fd, TCIOFLUSH);
    return fd;
}

int16_t read_i16_be(const uint8_t* p) {
    int16_t v = static_cast<int16_t>(static_cast<uint16_t>(p[0]) << 8 | p[1]);
    return v;
}
uint16_t read_u16_be(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) << 8 | p[1]);
}

}  // namespace

struct Serial::Impl {
    plug417_serial* h            = nullptr;
    int             parallel_fd  = -1;
    std::string     device;
    std::mutex      serial_mu;      // long-held during query
    std::mutex      state_mu;       // short-held; protects rx subscribers
    RxCallback      rx_cb;
    std::atomic<bool> rx_running{false};
    std::thread     rx_thread;

    void start_rx() {
        if (parallel_fd < 0) return;
        if (rx_running.exchange(true)) return;
        rx_thread = std::thread([this]{
            uint8_t buf[256];
            while (rx_running.load(std::memory_order_acquire)) {
                pollfd pf{parallel_fd, POLLIN, 0};
                int pr = ::poll(&pf, 1, 200);
                if (pr <= 0) continue;
                ssize_t n = ::read(parallel_fd, buf, sizeof(buf));
                if (n <= 0) continue;
                // While a foreground query holds serial_mu, we skip
                // dispatching so it can drain bytes itself.
                std::unique_lock<std::mutex> ql(serial_mu, std::try_to_lock);
                if (!ql.owns_lock()) continue;
                ql.unlock();
                std::lock_guard<std::mutex> sl(state_mu);
                if (rx_cb) rx_cb({buf, static_cast<size_t>(n)});
            }
        });
    }

    void stop_rx() {
        if (!rx_running.exchange(false)) return;
        if (rx_thread.joinable()) rx_thread.join();
    }
};

Serial::Serial(std::string device) : impl_(std::make_unique<Impl>()) {
    impl_->device = std::move(device);
    impl_->h = plug417_open(impl_->device.c_str());
    if (!impl_->h) {
        throw Error(ErrorCode::SerialError,
                    "plug417_open(" + impl_->device + ") failed");
    }
    impl_->parallel_fd = open_parallel_tty(impl_->device);
    // Not having the parallel fd is non-fatal — typed setters still work,
    // but query_temp_status() will return std::nullopt.
}

Serial::~Serial() {
    if (!impl_) return;
    impl_->stop_rx();
    if (impl_->parallel_fd >= 0) ::close(impl_->parallel_fd);
    if (impl_->h) plug417_close(impl_->h);
}

Serial::Serial(Serial&&) noexcept = default;
Serial& Serial::operator=(Serial&&) noexcept = default;

void Serial::send(uint8_t func, uint8_t page, uint8_t option, uint32_t command) {
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    int rc = plug417_send(impl_->h, func, page, option, command);
    if (rc < 0) {
        throw Error(ErrorCode::SerialError,
                    "plug417_send rc=" + std::to_string(rc));
    }
}

void Serial::send_raw(std::span<const uint8_t> bytes) {
    if (impl_->parallel_fd < 0) {
        throw Error(ErrorCode::SerialError,
                    "send_raw needs parallel tty fd (open failed)");
    }
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    size_t off = 0;
    while (off < bytes.size()) {
        ssize_t n = ::write(impl_->parallel_fd, bytes.data() + off,
                            bytes.size() - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            throw Error(ErrorCode::SerialError,
                        "tty write: " + std::string(std::strerror(errno)));
        }
        off += static_cast<size_t>(n);
    }
}

void Serial::set_cmos_content(uint8_t v) {
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    plug417_set_cmos_content(impl_->h, v);
}

void Serial::set_temperature_range(bool high) {
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    plug417_set_temperature_measurement_range(impl_->h, high ? 1 : 0);
}

void Serial::set_emissivity(uint8_t pct) {
    if (pct < 1 || pct > 100) throw Error(ErrorCode::InvalidArgument, "emissivity 1..100");
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    plug417_set_temperature_measurement_emissivity(impl_->h, pct);
}

void Serial::set_distance(uint8_t v) {
    if (v > 100) throw Error(ErrorCode::InvalidArgument, "distance 0..100");
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    plug417_set_temperature_measurement_distance(impl_->h, v);
}

void Serial::set_unit(char unit) {
    unsigned int u;
    switch (unit) {
        case 'C': case 'c': u = 0; break;
        case 'F': case 'f': u = 1; break;
        case 'K': case 'k': u = 2; break;
        default: throw Error(ErrorCode::InvalidArgument, "unit must be C/F/K");
    }
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    plug417_set_temperature_measurement_show(impl_->h, u);
}

void Serial::set_area_analysis_mode(uint8_t mode) {
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    plug417_set_area_analisys_mode(impl_->h, mode);
}

void Serial::set_palette_index(uint8_t idx) {
    std::lock_guard<std::mutex> g(impl_->serial_mu);
    plug417_set_pseudo_color(impl_->h, idx);
}

void Serial::trigger_ffc() {
    // PLUG417 setup-page option 0x08 (SHUTTER_CONTROL) with cmd=1 = manual FFC.
    send(0x02, 0x01, 0x08, 1);
}

std::optional<TempStatus> Serial::query_temp_status(int retries, double wait_seconds) {
    if (impl_->parallel_fd < 0) return std::nullopt;
    using namespace std::chrono;

    std::lock_guard<std::mutex> g(impl_->serial_mu);
    tcflush(impl_->parallel_fd, TCIFLUSH);
    int rc = plug417_send(impl_->h, 0x04, 0x00, 0x80, 0);
    if (rc < 0) return std::nullopt;

    std::vector<uint8_t> data;
    data.reserve(1024);

    for (int attempt = 0; attempt < retries; ++attempt) {
        const auto deadline = steady_clock::now()
                            + duration_cast<steady_clock::duration>(
                                duration<double>(wait_seconds));
        while (steady_clock::now() < deadline && data.size() < 1024) {
            pollfd pf{impl_->parallel_fd, POLLIN, 0};
            int wait_ms = 50;
            int pr = ::poll(&pf, 1, wait_ms);
            if (pr <= 0) continue;
            uint8_t buf[256];
            ssize_t n = ::read(impl_->parallel_fd, buf, sizeof(buf));
            if (n > 0) data.insert(data.end(), buf, buf + n);
        }
        // Scan for the temperature-page reply: 55 AA 19 04 00 …
        static const uint8_t magic[5] = {0x55, 0xaa, 0x19, 0x04, 0x00};
        for (size_t i = 0; i + 30 <= data.size(); ++i) {
            if (std::memcmp(&data[i], magic, sizeof(magic)) != 0) continue;
            const uint8_t* f = &data[i];
            TempStatus s;
            s.distance     = f[5];
            s.emissivity   = f[6];
            s.mode         = f[7];
            s.unit         = (f[8] == 0) ? 'C' : (f[8] == 1) ? 'F' : 'K';
            s.min_x        = read_u16_be(f + 11);
            s.min_y        = read_u16_be(f + 13);
            s.min_c        = read_i16_be(f + 15) / 10.0f;
            s.max_x        = read_u16_be(f + 17);
            s.max_y        = read_u16_be(f + 19);
            s.max_c        = read_i16_be(f + 21) / 10.0f;
            s.reflected_c  = read_i16_be(f + 23) / 10.0f;
            s.humidity     = f[25];
            s.range_high   = (f[26] != 0);
            return s;
        }
    }
    return std::nullopt;
}

void Serial::on_rx(RxCallback cb) {
    {
        std::lock_guard<std::mutex> g(impl_->state_mu);
        impl_->rx_cb = std::move(cb);
    }
    impl_->start_rx();
}

}  // namespace guideusb2
