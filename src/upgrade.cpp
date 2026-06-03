// Firmware upgrade (guide_usb_upgrade) port — placeholder.
//
// We don't have a confirmed wire protocol for the upgrade flow yet. The
// Windows GuideUSB2LiveStream.dll exposes guide_usb_upgrade(const char*)
// taking a firmware blob path; the actual USB exchange will need to be
// reverse-engineered either from a pcap of the Windows tool upgrading a
// camera, or from disassembly of the DLL.
//
// Leaving this as a deliberately-failing entry point so the symbol exists
// for callers and the surface is documented. Switching the body on once
// we have a reference upgrade pcap.

#include "guideusb2/errors.hpp"

namespace guideusb2 {

[[noreturn]] void upgrade_firmware_unimplemented() {
    throw Error(ErrorCode::Internal,
                "firmware upgrade is not yet ported — capture a Windows-side "
                "upgrade pcap and re-enable in src/upgrade.cpp");
}

}  // namespace guideusb2
