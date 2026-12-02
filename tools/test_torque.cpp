// tools/test_torque.cpp
// Standalone test: read the torque amplifier (ATO DY610) over RS485 and print it. Uses the same ModbusTorque class as the daemon,
// so if this works, the daemon's torque thread will work with the same settings.
//
// Build (from the project folder, headers in include/):
//   g++ -std=c++17 -O2 -Wall -Iinclude tools/test_torque.cpp -o test_torque
//
// Run (stop the mixr daemon first, only one program may own the serial port):
//   ./test_torque                                  # /dev/serial0, 9600 baud, slave 1, 20 samples at 5 Hz
//   ./test_torque --port=/dev/ttyUSB0              # if you use a USB-RS485 adapter instead of the TTL board
//   ./test_torque --count=0 --hz=10                # run until Ctrl+C
//   ./test_torque --tare                           # zero the amplifier first (NO load on the shaft!)
//   ./test_torque --scan                           # find baud rate + slave ID if nothing answers
//
// Wiring for the TTL-to-RS485 board (auto direction control, no DE/RE pin needed):
//   Pi 3V3 -> board VCC, Pi GND -> board GND, Pi TXD (GPIO 14) -> board TXD/DI, Pi RXD (GPIO 15) -> board RXD/RO
//   (check the board silk: some boards label from the module's point of view, so if nothing answers try swapping TX/RX)
//   board A -> amplifier A(+), board B -> amplifier B(-); join GND of the two sides if the amplifier has a 485 GND.
//   Pi side: enable_uart=1 and the serial console OFF (raspi-config -> Interface -> Serial: login shell NO, hardware port YES).
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <unistd.h>
#include "modbus_torque.hpp"

static volatile std::sig_atomic_t g_stop = 0;
static void on_sigint(int) { g_stop = 1; }

static bool starts_with(const char* s, const char* p, const char** val) {
    const size_t n = std::strlen(p);
    if (std::strncmp(s, p, n) != 0) return false;
    *val = s + n;
    return true;
}

static void usage(const char* me) {
    std::printf(
        "Usage: %s [options]\n"
        "  --port=PATH       serial port (default /dev/serial0)\n"
        "  --baud=N          9600 default (2400..115200)\n"
        "  --slave=N         Modbus slave ID, default 1\n"
        "  --regaddr=N       first register, default 0\n"
        "  --regcount=1|2    default 2\n"
        "  --format=F        int16|uint16|int32|uint32|float32, default int32\n"
        "  --word=big|little word order for 32-bit values, default big\n"
        "  --scale=X         counts -> N.m, default 0.001\n"
        "  --stop=1|2        stop bits, default 1\n"
        "  --timeout=MS      reply timeout, default 200\n"
        "  --count=N         number of samples (0 = until Ctrl+C), default 20\n"
        "  --hz=X            sample rate, default 5\n"
        "  --tare            send the zero command first (no load on the sensor!)\n"
        "  --scan            try several baud rates / slave IDs / stop bits and report which answers\n",
        me);
}

static std::string regs_hex(const std::vector<uint16_t>& r) {
    std::string s;
    char t[8];
    for (uint16_t v : r) { std::snprintf(t, sizeof(t), "%04X ", v); s += t; }
    return s;
}

static int do_scan(ModbusTorque::Settings base) {
    const int bauds[] = {19200, 9600, 4800, 2400, 38400, 57600, 115200};   // 19200 = the DY610 factory default (protocol sheet, parameter 56 = 4)
    std::printf("Scanning %s (slave 1..8, stop bits 1 and 2) ...\n", base.port.c_str());
    int found = 0;
    for (int b : bauds) {
        std::printf("  trying %d baud ...\n", b);
        std::fflush(stdout);
        for (int stop = 1; stop <= 2; ++stop) {
            for (int id = 1; id <= 8; ++id) {
                ModbusTorque::Settings s = base;
                s.baud = b; s.stop_bits = stop; s.slave_id = id; s.timeout_ms = 120;
                ModbusTorque t(s, false);
                if (!t.opened()) { std::printf("cannot open port: %s\n", t.last_error().c_str()); return 2; }
                std::vector<uint16_t> r;
                if (t.read_regs(r)) {
                    std::printf("  ANSWER: baud=%d stop=%d slave=%d  regs=%s\n", b, stop, id, regs_hex(r).c_str());
                    ++found;
                }
            }
        }
    }
    if (!found) std::printf("No answer at all. Check power, A/B wires, TX/RX swap, UART enabled, serial console off.\n");
    return found ? 0 : 1;
}

int main(int argc, char** argv) {
    ModbusTorque::Settings s;
    s.port = "/dev/serial0";
    int count = 20;
    double hz = 5.0;
    bool do_tare = false, scan = false;

    for (int i = 1; i < argc; ++i) {
        const char* v = nullptr;
        if (starts_with(argv[i], "--port=", &v)) s.port = v;
        else if (starts_with(argv[i], "--baud=", &v)) s.baud = std::atoi(v);
        else if (starts_with(argv[i], "--slave=", &v)) s.slave_id = std::atoi(v);
        else if (starts_with(argv[i], "--regaddr=", &v)) s.reg_addr = static_cast<unsigned>(std::atoi(v));
        else if (starts_with(argv[i], "--regcount=", &v)) s.reg_count = static_cast<unsigned>(std::atoi(v));
        else if (starts_with(argv[i], "--format=", &v)) s.value_format = v;
        else if (starts_with(argv[i], "--word=", &v)) s.word_order = v;
        else if (starts_with(argv[i], "--scale=", &v)) s.scale = std::atof(v);
        else if (starts_with(argv[i], "--stop=", &v)) s.stop_bits = std::atoi(v);
        else if (starts_with(argv[i], "--timeout=", &v)) s.timeout_ms = std::atoi(v);
        else if (starts_with(argv[i], "--count=", &v)) count = std::atoi(v);
        else if (starts_with(argv[i], "--hz=", &v)) hz = std::atof(v);
        else if (!std::strcmp(argv[i], "--tare")) do_tare = true;
        else if (!std::strcmp(argv[i], "--scan")) scan = true;
        else { usage(argv[0]); return std::strcmp(argv[i], "--help") == 0 ? 0 : 2; }
    }
    if (hz <= 0.0) hz = 5.0;

    if (scan) return do_scan(s);

    std::signal(SIGINT, on_sigint);
    ModbusTorque t(s, false);   // false = just open the port; we do our own reads below so every error is visible
    if (!t.opened()) { std::printf("FAIL: %s\n", t.last_error().c_str()); return 2; }
    std::printf("Port %s open: %d baud 8N%d, slave %d, reg %u x%u, %s/%s-word, scale %g\n",
                s.port.c_str(), s.baud, s.stop_bits, s.slave_id, s.reg_addr, s.reg_count, s.value_format.c_str(), s.word_order.c_str(), s.scale);

    if (do_tare) {
        std::printf("Sending zero command ... ");
        std::fflush(stdout);
        if (t.tare()) std::printf("acknowledged. Waiting 2 s for the filter.\n");
        else std::printf("FAILED: %s\n", t.last_error().c_str());
        usleep(2000000);
    }

    int ok = 0, bad = 0;
    double sum = 0.0, mn = 1e300, mx = -1e300;
    const auto period = std::chrono::microseconds(static_cast<long>(1e6 / hz));
    auto next = std::chrono::steady_clock::now();
    std::printf("%5s  %-12s %12s %12s\n", "#", "raw regs", "counts", "torque N.m");

    for (int n = 0; (count == 0 || n < count) && !g_stop; ++n) {
        std::vector<uint16_t> regs;
        if (t.read_regs(regs)) {
            const double counts = ModbusTorque::decode(regs, s.value_format, s.word_order);
            const double nm = counts * s.scale + s.offset;
            std::printf("%5d  %-12s %12.0f %12.4f\n", n + 1, regs_hex(regs).c_str(), counts, nm);
            ++ok; sum += nm; mn = std::min(mn, nm); mx = std::max(mx, nm);
        } else {
            std::printf("%5d  READ FAILED: %s\n", n + 1, t.last_error().c_str());
            ++bad;
        }
        std::fflush(stdout);
        next += period;
        {
            const auto now = std::chrono::steady_clock::now();
            if (next > now) usleep(static_cast<useconds_t>(std::chrono::duration_cast<std::chrono::microseconds>(next - now).count()));
            else next = now;
        }
    }

    std::printf("\nDone: %d good, %d failed", ok, bad);
    if (ok) std::printf(" | mean %.4f  min %.4f  max %.4f N.m", sum / ok, mn, mx);
    std::printf("\n");
    if (!ok) std::printf("Nothing readable. Try:  %s --scan   (also check TX/RX swap, A/B swap, 3V3 supply, serial console off)\n", argv[0]);
    return ok ? 0 : 1;
}