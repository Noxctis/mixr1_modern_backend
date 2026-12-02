// tools/test_max485.cpp
// Standalone Modbus-RTU torque read for a MAX485 module with MANUAL direction control (DE and RE tied together to one GPIO).
// No pigpio, no project headers: GPIO is driven through /dev/gpiomem (Raspberry Pi 4B, user in the "gpio" group, no sudo needed).
// Stop the mixr1 daemon first (systemctl stop mixr1): only one program may use the serial port and the GPIO.
//
// Build:   g++ -std=c++17 -O2 -Wall tools/test_max485.cpp -o test_max485
// Run:     ./test_max485 --de-gpio=18 --baud=9600 --count=5
//          ./test_max485 --de-gpio=18 --listen=5        # listen only: does the amplifier send by itself (active-upload mode)?
//          ./test_max485 --de-gpio=18 --tare --count=5   # send the zero command (no load!), then read the value back
//
// Wiring (Pi 4B):
//   MAX485 VCC -> Pi 5V (pin 2)     MAX485 GND -> Pi GND (and amplifier P-)
//   MAX485 DI  -> Pi TXD GPIO 14 (pin 8)
//   MAX485 RO  -> divider -> Pi RXD GPIO 15 (pin 10):   RO -- 1k -- GPIO15 -- 2k -- GND   (RO is 5 V, the Pi pin is 3.3 V only!)
//   MAX485 DE + RE joined together -> GPIO given by --de-gpio (default 18)
//   MAX485 A -> amplifier A      MAX485 B -> amplifier B
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/time.h>
#include <sched.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static volatile std::sig_atomic_t g_stop = 0;
static void on_sigint(int) { g_stop = 1; }

// ---------- GPIO through /dev/gpiomem (BCM2711: GPFSEL at word 0, GPSET0 at word 7, GPCLR0 at word 10) ----------
static volatile uint32_t* g_gpio = nullptr;
static bool gpio_init() {
    const int fd = ::open("/dev/gpiomem", O_RDWR | O_SYNC);
    if (fd < 0) return false;
    void* m = mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (m == MAP_FAILED) return false;
    g_gpio = static_cast<volatile uint32_t*>(m);
    return true;
}
static void gpio_make_output(int pin) {
    const int reg = pin / 10, sh = (pin % 10) * 3;
    uint32_t v = g_gpio[reg];
    v &= ~(7u << sh);
    v |= (1u << sh);
    g_gpio[reg] = v;
}
static void gpio_write(int pin, bool hi) {
    if (hi) g_gpio[7] = 1u << pin;
    else g_gpio[10] = 1u << pin;
}

// ---------- Modbus ----------
static uint16_t crc16(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= d[i];
        for (int b = 0; b < 8; ++b) crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001) : static_cast<uint16_t>(crc >> 1);
    }
    return crc;
}
static speed_t baud_const(int b) {
    switch (b) {
        case 2400: return B2400;
        case 4800: return B4800;
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        default: return B9600;
    }
}
static int open_port(const std::string& port, int baud, int stop_bits) {
    const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { std::printf("cannot open %s: %s\n", port.c_str(), std::strerror(errno)); return -1; }
    termios tio;
    if (tcgetattr(fd, &tio) != 0) { std::printf("tcgetattr: %s\n", std::strerror(errno)); ::close(fd); return -1; }
    cfmakeraw(&tio);
    cfsetispeed(&tio, baud_const(baud));
    cfsetospeed(&tio, baud_const(baud));
    tio.c_cflag &= ~(PARENB | CSIZE | CSTOPB | CRTSCTS);
    tio.c_cflag |= CS8 | CLOCAL | CREAD;
    if (stop_bits == 2) tio.c_cflag |= CSTOPB;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tio) != 0) { std::printf("tcsetattr: %s\n", std::strerror(errno)); ::close(fd); return -1; }
    tcflush(fd, TCIOFLUSH);
    return fd;
}
static std::string hex(const uint8_t* d, size_t n) {
    std::string s;
    char t[4];
    for (size_t i = 0; i < n; ++i) { std::snprintf(t, sizeof(t), "%02x ", d[i]); s += t; }
    return s;
}
// Collect bytes until `want` bytes are in buf or the time is up. Returns the count.
static size_t collect(int fd, uint8_t* buf, size_t cap, size_t want, int timeout_ms) {
    size_t got = 0;
    timeval t0;
    gettimeofday(&t0, nullptr);
    const long limit_us = static_cast<long>(timeout_ms) * 1000L;
    while (got < want && got < cap) {
        timeval now;
        gettimeofday(&now, nullptr);
        const long used = (now.tv_sec - t0.tv_sec) * 1000000L + (now.tv_usec - t0.tv_usec);
        if (used >= limit_us) break;
        fd_set rf;
        FD_ZERO(&rf);
        FD_SET(fd, &rf);
        const long left = limit_us - used;
        timeval tv{left / 1000000L, static_cast<suseconds_t>(left % 1000000L)};
        if (select(fd + 1, &rf, nullptr, nullptr, &tv) <= 0) break;
        const ssize_t r = ::read(fd, buf + got, cap - got);
        if (r <= 0) break;
        got += static_cast<size_t>(r);
    }
    return got;
}


// ---------- timed transmit: release DE exactly when the last stop bit has left, without waiting for tcdrain() ----------
// tcdrain() can return several ms late on Linux. The amplifier answers within about 1-2 ms, and while DE is still high the receiver
// (RE is tied to DE) is switched off, so the first bytes of the reply were lost. Here the frame time is computed instead.
static int g_baud = 9600, g_stopbits = 1, g_hold_us = 200;
static bool g_use_drain = false;
static long now_us() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000L + ts.tv_nsec / 1000;
}
static bool tx_frame(int fd, int de_pin, const uint8_t* req, size_t n) {
    gpio_write(de_pin, true);
    const long t0 = now_us();
    const ssize_t w = ::write(fd, req, n);
    if (g_use_drain) {
        tcdrain(fd);
        usleep(static_cast<useconds_t>(g_hold_us));
    } else {
        const long bits = static_cast<long>(n) * (1 + 8 + g_stopbits);
        const long end = t0 + bits * 1000000L / g_baud + g_hold_us;
        while (now_us() < end) {}
    }
    gpio_write(de_pin, false);
    return w == static_cast<ssize_t>(n);
}

// One request/reply exchange with manual direction control. Drops an echo of our own request if the module gives one.
static bool exchange(int fd, int de_pin, int hold_us, const uint8_t* req, size_t rlen, uint8_t* resp, size_t resp_len, int timeout_ms) {
    usleep(30000);                                         // bus silence before a Modbus frame
    (void)hold_us;
    tcflush(fd, TCIOFLUSH);
    if (!tx_frame(fd, de_pin, req, rlen)) return false;
    uint8_t buf[64];
    size_t got = collect(fd, buf, sizeof(buf), rlen + resp_len, timeout_ms);
    if (got >= rlen && std::memcmp(buf, req, rlen) == 0 && got >= rlen + resp_len) { std::memmove(buf, buf + rlen, got - rlen); got -= rlen; }
    if (got < resp_len) return false;
    std::memcpy(resp, buf, resp_len);
    return true;
}

// Zero (tare) the amplifier, exactly as in your manual: 01 10 00 00 00 02 04 00 00 00 00 F3 AF  ->  01 10 00 00 00 02 41 C8
// Fallback: 01 05 00 00 FF 00 8C 3A (clear), reply = the same 8 bytes.
static bool send_tare(int fd, int de_pin, int hold_us, int slave, int timeout_ms) {
    const uint8_t id = static_cast<uint8_t>(slave);
    uint8_t w[13] = {id, 0x10, 0x00, 0x00, 0x00, 0x02, 0x04, 0x00, 0x00, 0x00, 0x00, 0, 0};
    uint16_t c = crc16(w, 11);
    w[11] = static_cast<uint8_t>(c & 0xFF);
    w[12] = static_cast<uint8_t>(c >> 8);
    uint8_t expect[8] = {id, 0x10, 0x00, 0x00, 0x00, 0x02, 0, 0};
    c = crc16(expect, 6);
    expect[6] = static_cast<uint8_t>(c & 0xFF);
    expect[7] = static_cast<uint8_t>(c >> 8);
    uint8_t r[8];
    std::printf("tare: sending %s\n", hex(w, sizeof(w)).c_str());
    if (exchange(fd, de_pin, hold_us, w, sizeof(w), r, sizeof(r), timeout_ms)) {
        std::printf("tare: reply   %s\n", hex(r, sizeof(r)).c_str());
        if (std::memcmp(r, expect, sizeof(r)) == 0) return true;
    } else std::printf("tare: no reply to function 0x10\n");
    uint8_t k[8] = {id, 0x05, 0x00, 0x00, 0xFF, 0x00, 0, 0};
    c = crc16(k, 6);
    k[6] = static_cast<uint8_t>(c & 0xFF);
    k[7] = static_cast<uint8_t>(c >> 8);
    std::printf("tare: trying function 0x05: %s\n", hex(k, sizeof(k)).c_str());
    if (exchange(fd, de_pin, hold_us, k, sizeof(k), r, sizeof(r), timeout_ms)) {
        std::printf("tare: reply   %s\n", hex(r, sizeof(r)).c_str());
        if (std::memcmp(r, k, sizeof(r)) == 0) return true;
    } else std::printf("tare: no reply to function 0x05\n");
    return false;
}

static bool starts_with(const char* s, const char* p, const char** v) {
    const size_t n = std::strlen(p);
    if (std::strncmp(s, p, n) != 0) return false;
    *v = s + n;
    return true;
}

int main(int argc, char** argv) {
    std::string port = "/dev/serial0";
    int baud = 9600, slave = 1, stop = 1, de_pin = 18, count = 10, timeout_ms = 300, hold_us = 200, listen_s = 0;
    unsigned reg_addr = 0;
    bool do_tare = false;
    double hz = 5.0, scale = 0.001;
    for (int i = 1; i < argc; ++i) {
        const char* v = nullptr;
        if (starts_with(argv[i], "--port=", &v)) port = v;
        else if (starts_with(argv[i], "--baud=", &v)) baud = std::atoi(v);
        else if (starts_with(argv[i], "--slave=", &v)) slave = std::atoi(v);
        else if (starts_with(argv[i], "--stop=", &v)) stop = std::atoi(v);
        else if (starts_with(argv[i], "--de-gpio=", &v)) de_pin = std::atoi(v);
        else if (starts_with(argv[i], "--count=", &v)) count = std::atoi(v);
        else if (starts_with(argv[i], "--hz=", &v)) hz = std::atof(v);
        else if (starts_with(argv[i], "--scale=", &v)) scale = std::atof(v);
        else if (starts_with(argv[i], "--timeout=", &v)) timeout_ms = std::atoi(v);
        else if (starts_with(argv[i], "--hold-us=", &v)) hold_us = std::atoi(v);   // keep DE high this long after the last byte left
        else if (starts_with(argv[i], "--regaddr=", &v)) reg_addr = static_cast<unsigned>(std::atoi(v));
        else if (starts_with(argv[i], "--listen=", &v)) listen_s = std::atoi(v);
        else if (std::strcmp(argv[i], "--tare") == 0) do_tare = true;
        else if (std::strcmp(argv[i], "--drain") == 0) g_use_drain = true;   // old behaviour: wait with tcdrain()
        else {
            std::printf("options: --de-gpio=18 --port=/dev/serial0 --baud=9600 --slave=1 --stop=1 --count=10 (0 = until Ctrl+C) --hz=5\n"
                        "         --scale=0.001 --timeout=300 --hold-us=200 --regaddr=0 --listen=SECONDS --tare --drain\n");
            return std::strcmp(argv[i], "--help") == 0 ? 0 : 2;
        }
    }
    if (hz <= 0) hz = 5.0;
    if (de_pin < 0 || de_pin > 31) { std::printf("--de-gpio must be 0..31\n"); return 2; }

    g_baud = baud; g_stopbits = stop; g_hold_us = hold_us;
    { sched_param sp{}; sp.sched_priority = 50; sched_setscheduler(0, SCHED_FIFO, &sp); }   // fewer scheduling hiccups when run with sudo; ignored otherwise
    if (!gpio_init()) { std::printf("cannot open /dev/gpiomem (is your user in the gpio group? try: groups)\n"); return 2; }
    gpio_make_output(de_pin);
    gpio_write(de_pin, false);              // receive mode
    const int fd = open_port(port, baud, stop);
    if (fd < 0) return 2;
    std::signal(SIGINT, on_sigint);
    std::printf("%s %d baud 8N%d, slave %d, DE/RE on GPIO %d\n", port.c_str(), baud, stop, slave, de_pin);

    if (listen_s > 0) {
        std::printf("Listening for %d s with the driver off (no requests sent) ...\n", listen_s);
        uint8_t b[256];
        const size_t n = collect(fd, b, sizeof(b), sizeof(b), listen_s * 1000);
        if (n) std::printf("received %zu bytes: %s\n -> the amplifier talks by itself: set CP to Modbus (1) on its display\n", n, hex(b, n).c_str());
        else std::printf("nothing received (normal in Modbus mode)\n");
        return 0;
    }

    auto wake = [&]() {   // the first frame after a quiet gap is sometimes lost, so send one throw-away read and ignore the result
        usleep(200000);
        uint8_t d[8] = {static_cast<uint8_t>(slave), 0x03, static_cast<uint8_t>(reg_addr >> 8), static_cast<uint8_t>(reg_addr & 0xFF), 0x00, 0x02, 0, 0};
        const uint16_t dc = crc16(d, 6);
        d[6] = static_cast<uint8_t>(dc & 0xFF);
        d[7] = static_cast<uint8_t>(dc >> 8);
        uint8_t junk[9];
        exchange(fd, de_pin, hold_us, d, sizeof(d), junk, sizeof(junk), 150);
        tcflush(fd, TCIOFLUSH);
    };
    wake();

    if (do_tare) {
        std::printf("Zeroing the amplifier (NO load on the shaft!) ...\n");
        if (send_tare(fd, de_pin, hold_us, slave, timeout_ms)) std::printf("tare: ACKNOWLEDGED. Waiting 2 s for the filter, then reading:\n");
        else std::printf("tare: NOT acknowledged (check A/B, slave ID, DE/RE wiring)\n");
        usleep(2000000);
        wake();
    }

    int ok = 0, bad = 0;
    const auto period = std::chrono::microseconds(static_cast<long>(1e6 / hz));
    auto next = std::chrono::steady_clock::now();
    for (int n = 0; (count == 0 || n < count) && !g_stop; ++n) {
        uint8_t req[8] = {static_cast<uint8_t>(slave), 0x03, static_cast<uint8_t>(reg_addr >> 8), static_cast<uint8_t>(reg_addr & 0xFF), 0x00, 0x02, 0, 0};
        const uint16_t c = crc16(req, 6);
        req[6] = static_cast<uint8_t>(c & 0xFF);
        req[7] = static_cast<uint8_t>(c >> 8);

        tcflush(fd, TCIOFLUSH);
        const bool sent = tx_frame(fd, de_pin, req, sizeof(req));   // DE high, send, release DE right after the last stop bit

        uint8_t buf[32];
        size_t got = 0;
        const size_t want = 9;                            // 01 03 04 d1 d2 d3 d4 crc crc
        // read everything that arrives; if the module echoes our request (RE not tied to DE) drop the echo
        got = collect(fd, buf, sizeof(buf), want, timeout_ms);
        if (got >= 8 && std::memcmp(buf, req, 8) == 0) {
            std::memmove(buf, buf + 8, got - 8);
            got -= 8;
            if (got < want) got += collect(fd, buf + got, sizeof(buf) - got, want - got, timeout_ms);
        }
        if (!sent) { std::printf("%4d  write failed\n", n + 1); ++bad; }
        else if (got != want) { std::printf("%4d  NO REPLY (%zu of %zu bytes: %s)\n", n + 1, got, want, hex(buf, got).c_str()); ++bad; }
        else {
            const uint16_t cc = crc16(buf, want - 2);
            if (buf[0] != slave || buf[1] != 0x03 || buf[2] != 4) { std::printf("%4d  bad header: %s\n", n + 1, hex(buf, got).c_str()); ++bad; }
            else if (buf[want - 2] != (cc & 0xFF) || buf[want - 1] != (cc >> 8)) { std::printf("%4d  CRC error: %s\n", n + 1, hex(buf, got).c_str()); ++bad; }
            else {
                const uint32_t u = (static_cast<uint32_t>(buf[3]) << 24) | (static_cast<uint32_t>(buf[4]) << 16) | (static_cast<uint32_t>(buf[5]) << 8) | buf[6];
                const int32_t counts = static_cast<int32_t>(u);
                std::printf("%4d  OK  raw %s | counts %d | %.4f N.m\n", n + 1, hex(buf + 3, 4).c_str(), counts, counts * scale);
                ++ok;
            }
        }
        std::fflush(stdout);
        next += period;
        const auto now = std::chrono::steady_clock::now();
        if (next > now) usleep(static_cast<useconds_t>(std::chrono::duration_cast<std::chrono::microseconds>(next - now).count()));
        else next = now;
    }
    gpio_write(de_pin, false);
    std::printf("\nDone: %d good, %d failed\n", ok, bad);
    ::close(fd);
    return ok ? 0 : 1;
}