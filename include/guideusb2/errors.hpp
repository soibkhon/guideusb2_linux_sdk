#pragma once

#include <exception>
#include <string>
#include <system_error>

namespace guideusb2 {

enum class ErrorCode {
    Ok = 0,
    NotFound,            // device not present
    PermissionDenied,    // libusb couldn't open — usually missing udev rule
    Busy,                // another process holds the interface
    UsbError,            // libusb_* call failed (see message)
    ProtocolError,       // frame layout or UVC negotiation invalid
    Timeout,
    InvalidArgument,
    NotConnected,
    SerialError,
    Internal,
};

const char* to_string(ErrorCode);

class Error : public std::exception {
public:
    Error(ErrorCode code, std::string message);
    const char* what() const noexcept override { return message_.c_str(); }
    ErrorCode   code() const noexcept { return code_; }

private:
    ErrorCode   code_;
    std::string message_;
};

}
