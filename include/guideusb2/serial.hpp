#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>

#include "errors.hpp"

namespace guideusb2 {

// Snapshot of what `query_temp_params` returns (PLUG417 frame
// `55 AA 19 04 00 …`). Temperatures are already in °C; the wire format
// is signed int16 deci-degrees, divided by 10 here.
struct TempStatus {
    uint8_t  distance         = 0;       // camera-internal scale, 0..100
    uint8_t  emissivity       = 95;      // percent, 1..100
    uint8_t  mode             = 0;       // measurement mode (page 4 setting)
    char     unit             = 'C';     // 'C' | 'F' | 'K'
    uint16_t min_x = 0, min_y = 0;
    float    min_c            = 0.0f;
    uint16_t max_x = 0, max_y = 0;
    float    max_c            = 0.0f;
    float    reflected_c      = 20.0f;
    uint8_t  humidity         = 60;
    bool     range_high       = false;   // false = -20..150°C, true = -20..800°C
};

// PLUG417 SoC pages (matches plug417serial.h). These exist as type-safe
// shortcuts to the most common settings — full coverage of all 6 pages is
// available via send_raw().
struct CmosContent {
    static constexpr uint8_t kYUV422             = 0;
    static constexpr uint8_t kYUV422_ParamLine   = 1;
    static constexpr uint8_t kY16                = 2;
    static constexpr uint8_t kY16_ParamLine      = 3;     // what the SDK uses
    static constexpr uint8_t kY16_YUV422         = 4;
    static constexpr uint8_t kY16_ParamLine_YUV  = 5;
};

class Serial {
public:
    explicit Serial(std::string device);
    ~Serial();

    Serial(const Serial&)            = delete;
    Serial& operator=(const Serial&) = delete;
    Serial(Serial&&) noexcept;
    Serial& operator=(Serial&&) noexcept;

    // Send a raw plug417 frame body (func, page, option, command). The
    // libplug417serial library prepends 0x55 0xAA, computes the XOR
    // checksum, and appends 0xF0.
    void send(uint8_t func, uint8_t page, uint8_t option, uint32_t command);

    // Send a fully-formed frame including 0x55 0xAA header + checksum + 0xF0.
    // Matches the Windows `guide_usb_sendcommand(char*, int)` contract.
    void send_raw(std::span<const uint8_t> bytes);

    // Typed setters — thin wrappers around the equivalent
    // `plug417_set_*` C functions. Returns the C return code; throws Error
    // if the library reports a hard failure.
    void set_cmos_content(uint8_t value);
    void set_temperature_range(bool high);          // false: 150°C, true: 800°C
    void set_emissivity(uint8_t percent);           // 1..100
    void set_distance(uint8_t scale);               // 0..100
    void set_unit(char unit);                       // 'C' | 'F' | 'K'
    void set_area_analysis_mode(uint8_t mode);      // 0=off, 1=fullscreen, 2..4=areas
    void set_palette_index(uint8_t idx);            // on-camera analog palette
    void trigger_ffc();

    // Synchronously query the temperature page. Camera ACKs each command
    // with a 1-byte handshake then sends the actual response 1-3 s later
    // on the same tty, so this blocks for up to `wait_seconds * retries`.
    // Returns std::nullopt on no response.
    std::optional<TempStatus> query_temp_status(int retries = 2,
                                                double wait_seconds = 2.0);

    // Subscribe to inbound serial bytes (the libplug417serial RX path —
    // 1-byte handshakes and any spontaneous messages). The query_*
    // functions need exclusive access to the tty, so subscribers see a
    // gap during a query. Callback runs on the serial-reader thread.
    using RxCallback = std::function<void(std::span<const uint8_t>)>;
    void on_rx(RxCallback cb);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}
