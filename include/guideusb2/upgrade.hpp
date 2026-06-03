#pragma once

#include <string>

#include "errors.hpp"

namespace guideusb2 {

// Mirrors the Windows `guide_usb_upgrade(const char* path)` entry point.
// The wire protocol is not yet ported — capture a Windows-side upgrade pcap
// and re-enable the implementation in src/upgrade.cpp. Calling this function
// today throws Error(ErrorCode::Internal). The symbol exists so callers can
// wire it up against the eventual implementation without a recompile of
// their build system.
[[noreturn]] void upgrade_firmware_unimplemented();

inline void upgrade_firmware(const std::string&) {
    upgrade_firmware_unimplemented();
}

}  // namespace guideusb2
