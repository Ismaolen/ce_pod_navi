// sensor_frame_view.cpp — C++23 Live-Viewer für sensor_min_frame_t über /dev/ttyACM*
// Kompilieren (Linux):
//   g++ -std=c++23 -O2 -Wall -Wextra -pedantic sensor_frame_view.cpp -o sensor_frame_view
// Nutzung:
//   ./sensor_frame_view [-p /dev/ttyACM0] [-b 115200] [-t 50]   # t = Timeout in ms

#include <array>
#include <cstdint>
#include <cstring>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <getopt.h>

using u8  = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using i16 = std::int16_t;

static constexpr u32 F_DISTANCE      = 1u << 0;
static constexpr u32 F_TARGET_STATUS = 1u << 1;
static constexpr u32 F_RANGE_SIGMA   = 1u << 2;
static constexpr u32 F_SIGNAL_SPAD   = 1u << 3;
static constexpr u32 F_AMBIENT_SPAD  = 1u << 4;
static constexpr u32 F_NB_SPADS      = 1u << 5;
static constexpr u32 F_REFLECTANCE   = 1u << 6;
static constexpr u32 FIELDS_MASK_ALLOWED =
    F_DISTANCE | F_TARGET_STATUS | F_RANGE_SIGMA |
    F_SIGNAL_SPAD | F_AMBIENT_SPAD | F_NB_SPADS | F_REFLECTANCE;

static constexpr int  MAX_ZONES   = 64;   // 8x8
static constexpr u32  HDR_SIZE    = 12;   // <I H B B I>  => 4+2+1+1+4
static constexpr u32  PAYLOAD_SIZE =
      64*2   // distance_mm:      int16_t
    + 64*1   // target_status:    uint8_t
    + 64*2   // range_sigma_mm:   uint16_t
    + 64*4   // signal_per_spad:  uint32_t
    + 64*4   // ambient_per_spad: uint32_t
    + 64*4   // nb_spads_enabled: uint32_t
    + 64*1;  // reflectance:      uint8_t
static constexpr u32  FRAME_SIZE  = HDR_SIZE + PAYLOAD_SIZE; // 12 + 1152 = 1164

struct HeaderLE {
    u32 t_int_us;     // little-endian
    u16 angle_x100;   // little-endian (0..35999)
    u8  res_w;        // 4 oder 8
    u8  res_h;        // 4 oder 8
    u32 mask;         // bitmask
};
static_assert(sizeof(HeaderLE) == HDR_SIZE);

struct Frame {
    HeaderLE h{};
    std::array<i16, MAX_ZONES> distance_mm{};
    std::array<u8,  MAX_ZONES> target_status{};
    std::array<u16, MAX_ZONES> range_sigma_mm{};
    std::array<u32, MAX_ZONES> signal_per_spad{};
    std::array<u32, MAX_ZONES> ambient_per_spad{};
    std::array<u32, MAX_ZONES> nb_spads_enabled{};
    std::array<u8,  MAX_ZONES> reflectance{};
};

static volatile sig_atomic_t g_stop = 0;
static void on_sigint(int){ g_stop = 1; }

static inline void clear_screen() {
    // ANSI: Clear + Cursor Home
    std::fputs("\x1b[2J\x1b[H", stdout);
}

static speed_t to_speed(int baud) {
    switch (baud) {
        case 9600: return B9600; case 19200: return B19200; case 38400: return B38400;
        case 57600: return B57600; case 115200: return B115200; case 230400: return B230400;
        default: return B115200; // fallback
    }
}

static int open_serial(const std::string& dev, int baud, int timeout_ms) {
    int fd = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        std::perror("open");
        return -1;
    }
    termios tio{};
    if (tcgetattr(fd, &tio) < 0) {
        std::perror("tcgetattr");
        ::close(fd); return -1;
    }
    cfmakeraw(&tio);
    const speed_t spd = to_speed(baud);
    cfsetispeed(&tio, spd);
    cfsetospeed(&tio, spd);
    // Non-blocking mit Timeout: VMIN=0, VTIME=timeout(deciseconds)
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = static_cast<cc_t>(std::clamp(timeout_ms/100, 0, 255));
    tio.c_cflag |= (CLOCAL | CREAD);
    if (tcsetattr(fd, TCSANOW, &tio) < 0) {
        std::perror("tcsetattr");
        ::close(fd); return -1;
    }
    // zurück auf blocking (read wartet max. VTIME)
    int flags = fcntl(fd, F_GETFL);
    fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);
    return fd;
}

static bool plausible_header(const u8* p) {
    // Unpack little-endian header fields
    HeaderLE h{};
    std::memcpy(&h, p, sizeof(h));
    if (!(h.res_w == 4 || h.res_w == 8)) return false;
    if (!(h.res_h == 4 || h.res_h == 8)) return false;
    if ( (h.mask & ~FIELDS_MASK_ALLOWED) != 0u ) return false;
    if (!(h.angle_x100 < 36000)) return false;
    return true;
}

static void parse_frame(const u8* src, Frame& out) {
    std::memcpy(&out.h, src, HDR_SIZE);
    const u8* q = src + HDR_SIZE;

    std::memcpy(out.distance_mm.data(),      q, 64*2); q += 64*2;
    std::memcpy(out.target_status.data(),    q, 64*1); q += 64*1;
    std::memcpy(out.range_sigma_mm.data(),   q, 64*2); q += 64*2;
    std::memcpy(out.signal_per_spad.data(),  q, 64*4); q += 64*4;
    std::memcpy(out.ambient_per_spad.data(), q, 64*4); q += 64*4;
    std::memcpy(out.nb_spads_enabled.data(), q, 64*4); q += 64*4;
    std::memcpy(out.reflectance.data(),      q, 64*1); // q += 64*1;
}

static std::string fmt_grid(const auto& vec, int rw, int rh, int width) {
    std::string s;
    s.reserve(rh * rw * (width+1));
    for (int r = 0; r < rh; ++r) {
        for (int c = 0; c < rw; ++c) {
            const auto v = vec[r*rw + c];
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%*d", width, static_cast<int>(v));
            s += buf;
            if (c+1 < rw) s.push_back(' ');
        }
        if (r+1 < rh) s.push_back('\n');
    }
    return s;
}

static void print_frame_live(const Frame& f, double fps) {
    const int rw = f.h.res_w, rh = f.h.res_h, count = rw * rh;
    const double angle = static_cast<double>(f.h.angle_x100) / 100.0;

    clear_screen();
    std::printf("sensor_min_frame_t  |  t=%u µs  angle=%.2f°  res=%dx%d  mask=0x%08X\n",
                f.h.t_int_us, angle, rw, rh, f.h.mask);
    if (fps > 0.0) std::printf("FPS (host calc): %.2f\n", fps);

    // Distanz-Stats (nur >0)
    int dmin = 0, dmax = 0, dsum = 0, dcnt = 0;
    for (int i = 0; i < count; ++i) {
        int v = f.distance_mm[i];
        if (v > 0) {
            if (!dcnt) { dmin = dmax = v; }
            dmin = std::min(dmin, v);
            dmax = std::max(dmax, v);
            dsum += v; ++dcnt;
        }
    }
    if (dcnt) std::printf("distance stats: min=%d  avg=%d  max=%d  (mm)\n", dmin, dsum/dcnt, dmax);
    else      std::puts("distance stats: n/a");

    auto print_section = [&](std::string_view name, u32 bit, auto& vec, int width) {
        if ( (f.h.mask & bit) == 0 ) return;
        std::puts(("\n" + std::string(name) + ":").c_str());
        // nur rw*rh Werte zeigen
        std::vector<typename std::remove_cvref_t<decltype(vec)>::value_type> tmp(vec.begin(), vec.begin()+count);
        std::puts(fmt_grid(tmp, rw, rh, width).c_str());
    };

    print_section("distance_mm",      F_DISTANCE,      (f.distance_mm),      5);
    print_section("target_status",    F_TARGET_STATUS, (f.target_status),    3);
    print_section("range_sigma_mm",   F_RANGE_SIGMA,   (f.range_sigma_mm),   5);
    print_section("signal_per_spad",  F_SIGNAL_SPAD,   (f.signal_per_spad),  5);
    print_section("ambient_per_spad", F_AMBIENT_SPAD,  (f.ambient_per_spad), 5);
    print_section("nb_spads_enabled", F_NB_SPADS,      (f.nb_spads_enabled), 5);
    print_section("reflectance",      F_REFLECTANCE,   (f.reflectance),      3);

    std::fflush(stdout);
}

int main(int argc, char** argv) {
    std::string port   = "/dev/ttyACM0";
    int         baud   = 115200;
    int         to_ms  = 50;

    int opt;
    while ((opt = ::getopt(argc, argv, "p:b:t:")) != -1) {
        switch (opt) {
            case 'p': port = optarg; break;
            case 'b': baud = std::atoi(optarg); break;
            case 't': to_ms = std::atoi(optarg); break;
            default:
                std::fprintf(stderr, "Usage: %s [-p /dev/ttyACM0] [-b 115200] [-t timeout_ms]\n", argv[0]);
                return 2;
        }
    }

    std::signal(SIGINT, on_sigint);

    int fd = open_serial(port, baud, to_ms);
    if (fd < 0) {
        std::fprintf(stderr, "Failed to open %s\n", port.c_str());
        return 1;
    }
    std::printf("Opened %s @ %d baud. Warte auf Frames (%u Bytes pro Frame)...\n",
                port.c_str(), baud, FRAME_SIZE);

    std::vector<u8> buf;
    buf.reserve(1<<20); // 1 MB Puffer
    std::array<u8, 4096> rx{};

    std::size_t start = 0; // Lese-Offset im Buffer
    auto last_t = std::chrono::steady_clock::now();

    while (!g_stop) {
        ssize_t n = ::read(fd, rx.data(), rx.size());
        if (n > 0) {
            buf.insert(buf.end(), rx.begin(), rx.begin()+n);
        } else {
            // kurze Pause
            ::usleep(5'000);
        }

        // Parsing-Schleife
        for (;;) {
            if (buf.size() < start + HDR_SIZE) break;

            const u8* p = buf.data() + start;
            if (!plausible_header(p)) {
                // Ein Byte verwerfen (ohne O(N)-erase): einfach Offset erhöhen
                ++start;
                // gelegentlich compacten
                if (start > 1<<16) {
                    buf.erase(buf.begin(), buf.begin()+static_cast<std::ptrdiff_t>(start));
                    start = 0;
                }
                continue;
            }

            if (buf.size() < start + FRAME_SIZE) break; // noch nicht komplett

            Frame f{};
            parse_frame(p, f);

            start += FRAME_SIZE;
            if (start > 1<<16) {
                buf.erase(buf.begin(), buf.begin()+static_cast<std::ptrdiff_t>(start));
                start = 0;
            }

            // FPS berechnen
            const auto now = std::chrono::steady_clock::now();
            const double dt = std::chrono::duration<double>(now - last_t).count();
            last_t = now;
            const double fps = (dt > 0.0) ? (1.0/dt) : 0.0;

            print_frame_live(f, fps);
        }
    }

    ::close(fd);
    clear_screen();
    std::puts("Abbruch.");
    return 0;
}
