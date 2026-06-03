// Quick check that the serial channel is responsive — no UVC streaming,
// just opens the tty and reads back the temperature page.

#include <cstdio>
#include <cstdlib>

#include <guideusb2/serial.hpp>
#include <guideusb2/errors.hpp>

int main(int argc, char** argv) {
    const char* port = argc > 1 ? argv[1] : "/dev/ttyACM0";
    try {
        guideusb2::Serial s(port);
        auto q = s.query_temp_status(3, 2.0);
        if (!q) {
            std::printf("no response from %s after 6s — try power-cycling the camera\n", port);
            return 1;
        }
        std::printf("device %s\n", port);
        std::printf("  range:       %s\n",  q->range_high ? "-20..800°C" : "-20..150°C");
        std::printf("  emissivity:  %u%%\n", unsigned(q->emissivity));
        std::printf("  distance:    %u\n",   unsigned(q->distance));
        std::printf("  unit:        %c\n",   q->unit);
        std::printf("  reflected:   %.1f°C\n", q->reflected_c);
        std::printf("  humidity:    %u%%\n", unsigned(q->humidity));
        std::printf("  min:         %.1f°C  @ (%u,%u)\n", q->min_c, q->min_x, q->min_y);
        std::printf("  max:         %.1f°C  @ (%u,%u)\n", q->max_c, q->max_x, q->max_y);
        return 0;
    } catch (const guideusb2::Error& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 2;
    }
}
