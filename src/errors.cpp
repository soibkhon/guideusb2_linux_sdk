#include "guideusb2/errors.hpp"

namespace guideusb2 {

const char* to_string(ErrorCode c) {
    switch (c) {
        case ErrorCode::Ok:                return "ok";
        case ErrorCode::NotFound:          return "device not found";
        case ErrorCode::PermissionDenied:  return "permission denied (check udev)";
        case ErrorCode::Busy:              return "device busy";
        case ErrorCode::UsbError:          return "libusb error";
        case ErrorCode::ProtocolError:     return "protocol error";
        case ErrorCode::Timeout:           return "timeout";
        case ErrorCode::InvalidArgument:   return "invalid argument";
        case ErrorCode::NotConnected:      return "not connected";
        case ErrorCode::SerialError:       return "serial error";
        case ErrorCode::Internal:          return "internal error";
    }
    return "unknown";
}

Error::Error(ErrorCode code, std::string message)
    : code_(code), message_(std::move(message)) {}

}
