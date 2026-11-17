// transmitter_pi3.cpp - LoRa release transmitter for the Raspberry Pi 3.
//
// Sends release commands to the Pico receiver (../receiver_pico.c) through the E32
// and shows whether the receiver is reachable, using a heartbeat:
//
//   l  -> RELEASE LEFT   (receiver turns its servo 45 deg clockwise)
//   r  -> RELEASE RIGHT  (45 deg counter-clockwise)
//   q  -> quit
//
// Every heartbeat period it sends a PING; the receiver answers with the servo position.
// The screen shows the link state (OK / UNSTABLE / LOST), the time since the last
// answer, the round-trip time and the servo position. Protocol: ../common/release_protocol.h
//
// Wiring (same as test_pi3):
//   E32 RXD <- GPIO14 / TXD (pin 8)      E32 M0  <- GPIO23 (pin 16)
//   E32 TXD -> GPIO15 / RXD (pin 10)     E32 M1  <- GPIO24 (pin 18)
//                                        E32 AUX -> GPIO25 (pin 22)
//
// In a terminal it runs a full-screen dashboard. With --plain, or when stdin/stdout
// aren't a terminal, it prints one log line per event and reads commands as lines
// (l/left, r/right, s/status, q/quit), which is handy for scripts and logs.

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <linux/gpio.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

#include "e32_settings.h"
#include "link_master.hpp"
#include "release_protocol.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr const char* GPIO_CHIP_PATH = "/dev/gpiochip0";
constexpr const char* DEFAULT_PORT   = "/dev/serial0";

// BCM GPIO numbers (physical pins 16, 18, 22)
constexpr uint32_t PIN_M0  = 23;
constexpr uint32_t PIN_M1  = 24;
constexpr uint32_t PIN_AUX = 25;
constexpr int IDX_M0  = 0;  // position of each pin in the GPIO line request
constexpr int IDX_M1  = 1;
constexpr int IDX_AUX = 2;

constexpr int AUX_TIMEOUT_MS = 1000;
constexpr int UI_REFRESH_MS  = 200;
constexpr size_t LOG_KEEP    = 200;

volatile sig_atomic_t g_quit = 0;
void on_signal(int) { g_quit = 1; }

const Clock::time_point g_start = Clock::now();
int64_t now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - g_start).count();
}

void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

std::string strprintf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
std::string strprintf(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    return buf;
}

// Wall-clock time of day, "HH:MM:SS.d".
std::string clock_text() {
    timeval tv{};
    gettimeofday(&tv, nullptr);
    tm t{};
    localtime_r(&tv.tv_sec, &t);
    return strprintf("%02d:%02d:%02d.%ld", t.tm_hour, t.tm_min, t.tm_sec, (long)(tv.tv_usec / 100000));
}

// ------------------------------------------------------------------ options

struct Options {
    std::string        port = DEFAULT_PORT;
    bool               use_gpio = true;
    bool               plain = false;
    bool               verbose = false;
    LinkMaster::Config link;
};

void usage(const char* prog) {
    const LinkMaster::Config d;
    printf("Usage: %s [options]\n"
           "  -p, --port DEVICE   serial port wired to the E32 (default %s)\n"
           "  -P, --period MS     heartbeat period (default %lld)\n"
           "  -t, --timeout MS    how long to wait for an answer (default %lld)\n"
           "  -n, --lost-after N  unanswered requests in a row before LINK LOST (default %d)\n"
           "      --no-gpio       don't touch M0/M1/AUX: for M0/M1 wired to GND, or for a test\n"
           "                      against tests/sim_receiver (skips the local E32 check)\n"
           "      --plain         one log line per event instead of the dashboard\n"
           "  -v, --verbose       also log every heartbeat\n"
           "  -h, --help\n",
           prog, DEFAULT_PORT, (long long)d.heartbeat_period_ms, (long long)d.reply_timeout_ms, d.lost_after);
}

bool parse_int(const char* s, long long min, long long max, long long* out) {
    char* end = nullptr;
    errno = 0;
    const long long v = strtoll(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < min || v > max) return false;
    *out = v;
    return true;
}

// Returns -1 to go on, otherwise the exit code.
int parse_args(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto value = [&](long long min, long long max, long long* out) {
            if (i + 1 >= argc || !parse_int(argv[i + 1], min, max, out)) {
                fprintf(stderr, "%s needs a number between %lld and %lld\n", a.c_str(), min, max);
                return false;
            }
            i++;
            return true;
        };
        long long v = 0;
        if (a == "-h" || a == "--help") {
            usage(argv[0]);
            return 0;
        } else if ((a == "-p" || a == "--port") && i + 1 < argc) {
            o.port = argv[++i];
        } else if (a == "-P" || a == "--period") {
            if (!value(200, 600000, &v)) return 2;
            o.link.heartbeat_period_ms = v;
        } else if (a == "-t" || a == "--timeout") {
            if (!value(100, 60000, &v)) return 2;
            o.link.reply_timeout_ms = v;
        } else if (a == "-n" || a == "--lost-after") {
            if (!value(1, 100, &v)) return 2;
            o.link.lost_after = int(v);
        } else if (a == "--no-gpio") {
            o.use_gpio = false;
        } else if (a == "--plain") {
            o.plain = true;
        } else if (a == "-v" || a == "--verbose") {
            o.verbose = true;
        } else {
            usage(argv[0]);
            return 2;
        }
    }
    return -1;
}

// ------------------------------------------------------------------ E32 (GPIO + UART)

class E32 {
public:
    ~E32() {
        if (uart_fd_ >= 0) {
            ioctl(uart_fd_, TIOCNXCL);  // undo TIOCEXCL, in case something else keeps the port open
            close(uart_fd_);
        }
        if (line_fd_ >= 0) close(line_fd_);
    }

    bool has_gpio() const { return line_fd_ >= 0; }
    int  uart_fd() const { return uart_fd_; }

    // M0/M1 as outputs (low = mode 0), AUX as an input with pull-up.
    bool open_gpio(std::string& err) {
        const int chip = open(GPIO_CHIP_PATH, O_RDONLY | O_CLOEXEC);
        if (chip < 0) {
            err = strprintf("Can't open %s: %s", GPIO_CHIP_PATH, strerror(errno));
            if (errno == EACCES) err += "\n  Add yourself to the gpio group: sudo usermod -aG gpio $USER, then log in again.";
            return false;
        }
        gpio_v2_line_request req{};
        std::strncpy(req.consumer, "e32_transmitter", sizeof req.consumer - 1);
        req.offsets[IDX_M0]  = PIN_M0;
        req.offsets[IDX_M1]  = PIN_M1;
        req.offsets[IDX_AUX] = PIN_AUX;
        req.num_lines = 3;
        req.config    = gpio_config(false, false);

        const int rc = ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &req);
        const int e  = errno;
        close(chip);  // the line request fd stays valid
        if (rc < 0) {
            err = strprintf("Can't get GPIO%u/%u/%u: %s", PIN_M0, PIN_M1, PIN_AUX, strerror(e));
            if (e == EBUSY) err += "\n  Another program has these pins (test_pi3, test_connection, another transmitter_pi3?).";
            return false;
        }
        line_fd_ = req.fd;
        return true;
    }

    // Raw 9600 8N1, no flow control. Reads return at once; poll() does the waiting.
    bool open_uart(const std::string& port, std::string& err) {
        const int fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
        if (fd < 0) {
            err = strprintf("Can't open %s: %s", port.c_str(), strerror(errno));
            if (errno == EACCES) err += "\n  Add yourself to the dialout group: sudo usermod -aG dialout $USER, then log in again.";
            return false;
        }
        termios tty{};
        if (tcgetattr(fd, &tty) != 0) {
            err = strprintf("%s isn't a serial port: %s", port.c_str(), strerror(errno));
            close(fd);
            return false;
        }
        cfmakeraw(&tty);
        tty.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
        tty.c_cflag |= CS8 | CLOCAL | CREAD;
        cfsetispeed(&tty, B9600);
        cfsetospeed(&tty, B9600);
        tty.c_cc[VMIN]  = 0;
        tty.c_cc[VTIME] = 0;
        if (tcsetattr(fd, TCSANOW, &tty) != 0) {
            err = strprintf("Can't configure %s: %s", port.c_str(), strerror(errno));
            close(fd);
            return false;
        }
        ioctl(fd, TIOCEXCL);  // no second program on the same port (root can still open it)
        tcflush(fd, TCIOFLUSH);
        uart_fd_ = fd;
        return true;
    }

    bool read_aux() const {
        if (line_fd_ < 0) return true;
        gpio_v2_line_values v{};
        v.mask = 1ULL << IDX_AUX;
        if (ioctl(line_fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) < 0) return true;
        return v.bits & (1ULL << IDX_AUX);
    }

    // Waits until AUX is high (module idle). Returns false on timeout.
    bool wait_aux(int timeout_ms) const {
        const int64_t deadline = now_ms() + timeout_ms;
        while (!read_aux()) {
            if (now_ms() >= deadline) return false;
            sleep_ms(1);
        }
        return true;
    }

    // Sets M0/M1 and waits for the module to finish switching mode.
    bool set_mode(bool m0, bool m1) {
        if (line_fd_ < 0) return false;
        gpio_v2_line_values v{};
        v.mask = (1ULL << IDX_M0) | (1ULL << IDX_M1);
        v.bits = (uint64_t(m0) << IDX_M0) | (uint64_t(m1) << IDX_M1);
        if (ioctl(line_fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) < 0) return false;
        sleep_ms(50);  // let the module see the change and pull AUX low
        const bool ok = wait_aux(AUX_TIMEOUT_MS);
        tcflush(uart_fd_, TCIFLUSH);
        return ok;
    }

    bool write_all(const uint8_t* data, size_t len) {
        while (len > 0) {
            const ssize_t n = write(uart_fd_, data, len);
            if (n < 0) {
                if (errno == EINTR) continue;
                return false;
            }
            data += n;
            len  -= size_t(n);
        }
        return tcdrain(uart_fd_) == 0;
    }

    // Reads until max_len bytes, or until the line is quiet for 100 ms.
    int read_reply(uint8_t* buf, int max_len, int first_byte_timeout_ms) {
        int n = 0;
        int timeout = first_byte_timeout_ms;
        pollfd pfd{uart_fd_, POLLIN, 0};
        while (n < max_len && poll(&pfd, 1, timeout) > 0) {
            const ssize_t got = read(uart_fd_, buf + n, size_t(max_len - n));
            if (got <= 0) break;
            n += int(got);
            timeout = 100;
        }
        return n;
    }

private:
    static gpio_v2_line_config gpio_config(bool m0, bool m1) {
        gpio_v2_line_config cfg{};
        cfg.flags     = GPIO_V2_LINE_FLAG_OUTPUT;
        cfg.num_attrs = 2;
        cfg.attrs[0].mask        = (1ULL << IDX_M0) | (1ULL << IDX_M1);
        cfg.attrs[0].attr.id     = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        cfg.attrs[0].attr.values = (uint64_t(m0) << IDX_M0) | (uint64_t(m1) << IDX_M1);
        // Pull-up: a missing AUX wire reads "idle", so we just don't wait.
        cfg.attrs[1].mask       = 1ULL << IDX_AUX;
        cfg.attrs[1].attr.id    = GPIO_V2_LINE_ATTR_ID_FLAGS;
        cfg.attrs[1].attr.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_UP;
        return cfg;
    }

    int line_fd_ = -1;
    int uart_fd_ = -1;
};

// Result of reading our own E32's settings at startup.
struct LocalCheck {
    enum class Result { NotChecked, Ok, BadSettings, NoAnswer } result = Result::NotChecked;
    std::string text;
};

// Mode 3 for a moment: reads the module settings, which proves the Pi <-> E32 wiring.
LocalCheck check_local_e32(E32& e32) {
    LocalCheck c;
    if (!e32.has_gpio()) {
        c.text = "not checked (--no-gpio)";
        return c;
    }
    e32.set_mode(true, true);
    const uint8_t cmd[3] = {0xC1, 0xC1, 0xC1};
    uint8_t r[16] = {};
    int n = 0;
    if (e32.write_all(cmd, sizeof cmd)) n = e32.read_reply(r, E32_SETTINGS_LEN, 1000);
    e32.set_mode(false, false);

    if (!e32_settings_valid(r, n)) {
        c.result = LocalCheck::Result::NoAnswer;
        c.text = strprintf("NO ANSWER in mode 3 (%d bytes) - check the wiring, run test_pi3", n);
        return c;
    }
    char desc[128];
    e32_describe(r, desc, sizeof desc);
    c.result = e32_settings_ok(r) ? LocalCheck::Result::Ok : LocalCheck::Result::BadSettings;
    c.text = desc;
    if (c.result == LocalCheck::Result::BadSettings) c.text += "  <-- needs 9600 8N1, transparent";
    return c;
}

bool is_raspberry_pi() {
    std::ifstream f("/proc/device-tree/model");
    std::string model;
    std::getline(f, model, '\0');
    return model.find("Raspberry Pi") != std::string::npos;
}

// ------------------------------------------------------------------ text

const char* command_name(uint8_t cmd) {
    switch (cmd) {
    case RP_CMD_RELEASE_LEFT:  return "release LEFT";
    case RP_CMD_RELEASE_RIGHT: return "release RIGHT";
    case RP_CMD_PING:          return "heartbeat";
    default:                   return "?";
    }
}

std::string position_text(int pos) {
    const int off = pos - RP_POS_CENTER;
    if (off == 0) return strprintf("%d deg (center)", pos);
    return strprintf("%d deg (%d deg %s of center)", pos, std::abs(off), off > 0 ? "CW" : "CCW");
}

// One log line for an event, or "" if it isn't worth a line.
std::string describe(const LinkEvent& ev, const LinkMaster& m, bool verbose) {
    using K = LinkEvent::Kind;
    switch (ev.kind) {
    case K::StateChanged:
        switch (ev.state) {
        case LinkState::Ok:       return "LINK OK: the receiver answers";
        case LinkState::Unstable: return strprintf("LINK UNSTABLE: %d request(s) in a row unanswered", m.consecutive_misses());
        case LinkState::Lost:     return strprintf("LINK LOST: no answer to the last %d requests", m.consecutive_misses());
        case LinkState::Waiting:  return "";
        }
        return "";
    case K::HeartbeatOk:
        return verbose ? strprintf("heartbeat OK, RTT %lld ms, servo at %s", (long long)ev.rtt_ms,
                                   position_text(ev.position).c_str())
                       : "";
    case K::HeartbeatMissed:
        return verbose ? strprintf("heartbeat not answered (%d in a row)", m.consecutive_misses()) : "";
    case K::CommandSent:
        return strprintf("Sent %s (0x%02X)", command_name(ev.command), ev.command);
    case K::CommandDone:
        return strprintf("%s DONE: servo at %s, RTT %lld ms", command_name(ev.command),
                         position_text(ev.position).c_str(), (long long)ev.rtt_ms);
    case K::CommandAtLimit:
        return strprintf("%s received, but the servo is already at the end of its travel: %s. Not moved.",
                         command_name(ev.command), position_text(ev.position).c_str());
    case K::CommandNoAck:
        return strprintf("%s: NO ANSWER after %lld ms. It may or may not have run, and it is NOT "
                         "repeated: check the servo position on the next heartbeat.",
                         command_name(ev.command), (long long)m.config().reply_timeout_ms);
    case K::LateReply:
        if (ev.command == RP_CMD_PING) {
            return verbose ? strprintf("late heartbeat answer, servo at %s (try a longer --timeout)",
                                       position_text(ev.position).c_str())
                           : "";
        }
        if (ev.code == RP_RSP_LEFT_LIMIT || ev.code == RP_RSP_RIGHT_LIMIT) {
            return strprintf("Late answer: %s arrived, servo was already at its end: %s",
                             command_name(ev.command), position_text(ev.position).c_str());
        }
        return strprintf("Late answer: %s DID run, servo at %s", command_name(ev.command),
                         position_text(ev.position).c_str());
    }
    return "";
}

// ------------------------------------------------------------------ user interface

struct UiContext {
    const Options&    opt;
    const LinkMaster& link;
    const LocalCheck& local;
};

class Ui {
public:
    virtual ~Ui() = default;
    virtual void log(const std::string& line) = 0;
    virtual void render(const UiContext&) {}
    virtual void print_status(const UiContext&) {}
};

// One line per event on stdout.
class PlainUi : public Ui {
public:
    void log(const std::string& line) override {
        printf("[%s] %s\n", clock_text().c_str(), line.c_str());
        fflush(stdout);
    }

    void print_status(const UiContext& c) override {
        const LinkMaster& m = c.link;
        std::string s = strprintf("STATUS link %s", link_state_name(m.state()));
        if (m.last_reply_ms() >= 0) s += strprintf(", last answer %.1f s ago", (now_ms() - m.last_reply_ms()) / 1000.0);
        if (m.last_rtt_ms() >= 0) s += strprintf(", RTT %lld ms", (long long)m.last_rtt_ms());
        s += strprintf(", answered %u/%u", m.requests_answered(), m.requests_sent());
        s += ", servo " + (m.position() ? position_text(*m.position()) : std::string("unknown"));
        log(s);
    }
};

// Full-screen dashboard on the terminal's alternate screen.
class DashboardUi : public Ui {
public:
    DashboardUi() {
        if (tcgetattr(STDIN_FILENO, &saved_) == 0) {
            termios raw = saved_;
            raw.c_lflag &= ~(ICANON | ECHO);  // keys arrive at once, without Enter; Ctrl+C still works
            raw.c_cc[VMIN]  = 0;
            raw.c_cc[VTIME] = 0;
            tcsetattr(STDIN_FILENO, TCSANOW, &raw);
            restore_tty_ = true;
        }
        const char* term = getenv("TERM");
        color_ = !getenv("NO_COLOR") && term && std::string(term) != "dumb";
        out("\x1b[?1049h\x1b[?25l\x1b[?7l");  // alternate screen, hide cursor, no line wrap
    }

    ~DashboardUi() override {
        out("\x1b[?7h\x1b[?25h\x1b[?1049l");
        if (restore_tty_) tcsetattr(STDIN_FILENO, TCSANOW, &saved_);
        // Leave the last few log lines on the normal screen.
        const size_t from = log_.size() > 15 ? log_.size() - 15 : 0;
        for (size_t i = from; i < log_.size(); i++) printf("%s\n", log_[i].c_str());
        fflush(stdout);
    }

    void log(const std::string& line) override {
        log_.push_back(clock_text().substr(0, 8) + "  " + line);
        if (log_.size() > LOG_KEEP) log_.pop_front();
    }

    void render(const UiContext& c) override {
        winsize ws{};
        int rows = 24, cols = 80;
        if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_row > 0) {
            rows = ws.ws_row;
            cols = ws.ws_col;
        }
        const LinkMaster& m = c.link;
        const int64_t now = now_ms();
        std::string s = "\x1b[H";
        auto line = [&](const std::string& text) { s += text + "\x1b[K\r\n"; };

        line(bold("LoRa release transmitter") + strprintf("   port %s   %s", c.opt.port.c_str(),
                                                           clock_text().substr(0, 8).c_str()));
        line(std::string(std::min(cols, 78), '-'));

        // Local E32
        std::string local;
        switch (c.local.result) {
        case LocalCheck::Result::Ok:          local = paint("32", "OK") + "  "; break;
        case LocalCheck::Result::BadSettings: local = paint("31", "BAD SETTINGS") + "  "; break;
        case LocalCheck::Result::NoAnswer:    local = paint("31", "FAIL") + "  "; break;
        case LocalCheck::Result::NotChecked:  break;
        }
        line(" Local E32   " + local + c.local.text);

        // Receiver link
        std::string link;
        switch (m.state()) {
        case LinkState::Waiting:  link = paint("33", "* WAITING for the first answer"); break;
        case LinkState::Ok:       link = paint("1;32", "* LINK OK"); break;
        case LinkState::Unstable: link = paint("1;33", "* LINK UNSTABLE"); break;
        case LinkState::Lost:     link = paint("1;31", "* LINK LOST"); break;
        }
        if (m.last_reply_ms() >= 0) {
            link += strprintf("   last answer %.1f s ago", (now - m.last_reply_ms()) / 1000.0);
        } else {
            link += "   no answer yet";
        }
        if (m.last_rtt_ms() >= 0) link += strprintf(", RTT %lld ms", (long long)m.last_rtt_ms());
        line(" Receiver    " + link);

        const uint32_t sent = m.requests_sent(), ok = m.requests_answered();
        line(strprintf(" Heartbeat   every %.1f s, timeout %.1f s, %u/%u answered (%u%%), %d missed in a row",
                       m.config().heartbeat_period_ms / 1000.0, m.config().reply_timeout_ms / 1000.0, ok, sent,
                       sent ? unsigned(100.0 * ok / sent + 0.5) : 0u, m.consecutive_misses()));
        line(" Servo       " + (m.position() ? position_text(*m.position()) : std::string("unknown (no answer yet)")) +
             (m.state() == LinkState::Lost ? "  (last known)" : ""));

        std::string cmd = "ready";
        if (const uint8_t p = m.pending_command()) {
            cmd = paint("33", strprintf("%s %s", command_name(p),
                                        m.command_in_flight() ? "sent, waiting for the answer..." : "queued..."));
        }
        line(" Command     " + cmd);
        line("");
        line(" " + bold("[L]") + " release LEFT (45 deg CW)   " + bold("[R]") + " release RIGHT (45 deg CCW)   " +
             bold("[Q]") + " quit");
        line("");
        line(bold(" Log"));

        const int header = 11;
        const int room = std::max(rows - header - 1, 1);
        const size_t from = log_.size() > size_t(room) ? log_.size() - size_t(room) : 0;
        for (size_t i = from; i < log_.size(); i++) line(" " + log_[i].substr(0, size_t(std::max(cols - 2, 10))));
        s += "\x1b[J";
        out(s);
    }

private:
    std::string paint(const char* sgr, const std::string& text) const {
        return color_ ? std::string("\x1b[") + sgr + "m" + text + "\x1b[0m" : text;
    }
    std::string bold(const std::string& text) const { return paint("1", text); }

    static void out(const std::string& s) {
        size_t off = 0;
        while (off < s.size()) {
            const ssize_t n = write(STDOUT_FILENO, s.data() + off, s.size() - off);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) return;
            off += size_t(n);
        }
    }

    termios                 saved_{};
    bool                    restore_tty_ = false;
    bool                    color_ = true;
    std::deque<std::string> log_;
};

// ------------------------------------------------------------------ main

enum class Input { None, Left, Right, Status, Quit, Unknown };

Input parse_word(std::string w) {
    w.erase(0, w.find_first_not_of(" \t\r"));
    w.erase(w.find_last_not_of(" \t\r") + 1);
    std::transform(w.begin(), w.end(), w.begin(), [](unsigned char ch) { return char(std::tolower(ch)); });
    if (w.empty()) return Input::None;
    if (w == "l" || w == "left")   return Input::Left;
    if (w == "r" || w == "right")  return Input::Right;
    if (w == "s" || w == "status") return Input::Status;
    if (w == "q" || w == "quit" || w == "exit") return Input::Quit;
    return Input::Unknown;
}

// Asks the link for a release, and says why if it can't.
void request_release(uint8_t cmd, LinkMaster& link, Ui& ui) {
    if (link.command_busy()) {
        ui.log(strprintf("Busy: %s is still waiting for its answer. Try again in a moment.",
                         command_name(link.pending_command())));
        return;
    }
    if (link.state() == LinkState::Lost) ui.log("Warning: link LOST, sending anyway.");
    link.request(cmd);
}

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    if (const int rc = parse_args(argc, argv, opt); rc >= 0) return rc;

    const bool interactive = !opt.plain && isatty(STDIN_FILENO) && isatty(STDOUT_FILENO);
    setvbuf(stdout, nullptr, _IOLBF, 0);

    struct sigaction sa{};
    sa.sa_handler = on_signal;  // no SA_RESTART: poll() returns EINTR and the loop sees g_quit
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGHUP, &sa, nullptr);

    E32 e32;
    std::string err;
    if (opt.use_gpio) {
        if (!is_raspberry_pi()) {
            fprintf(stderr, "This doesn't look like a Raspberry Pi (/proc/device-tree/model), so the\n"
                            "GPIO pins aren't touched. Use --no-gpio to run without M0/M1/AUX\n"
                            "(e.g. against tests/sim_receiver).\n");
            return 1;
        }
        if (!e32.open_gpio(err)) {
            fprintf(stderr, "%s\n", err.c_str());
            return 1;
        }
    }
    if (!e32.open_uart(opt.port, err)) {
        fprintf(stderr, "%s\n", err.c_str());
        return 1;
    }

    if (e32.has_gpio()) {
        sleep_ms(100);  // E32 power-up / mode 0
        e32.wait_aux(AUX_TIMEOUT_MS);
    }
    if (!interactive) printf("--- LoRa release transmitter (Pi 3) on %s ---\n", opt.port.c_str());
    const LocalCheck local = check_local_e32(e32);

    LinkMaster link(opt.link);
    std::unique_ptr<Ui> ui;
    if (interactive) {
        ui = std::make_unique<DashboardUi>();
    } else {
        ui = std::make_unique<PlainUi>();
    }
    const UiContext ctx{opt, link, local};
    ui->log("Local E32: " + local.text);
    ui->log(strprintf("Heartbeat every %lld ms, answer timeout %lld ms, LOST after %d misses",
                      (long long)opt.link.heartbeat_period_ms, (long long)opt.link.reply_timeout_ms,
                      opt.link.lost_after));
    if (!interactive) ui->log("Commands: l = release left, r = release right, s = status, q = quit");

    pollfd fds[2] = {{e32.uart_fd(), POLLIN, 0}, {STDIN_FILENO, POLLIN, 0}};
    nfds_t nfds = 2;
    std::string line_buf;  // plain mode: partial input line
    int64_t next_render = 0;
    int exit_code = 0;

    while (!g_quit) {
        // Send the next request (release command or heartbeat), if one is due.
        if (const auto b = link.next_tx(now_ms())) {
            if (!e32.wait_aux(AUX_TIMEOUT_MS)) ui->log("Warning: E32 busy (AUX low) for 1 s, sending anyway.");
            const uint8_t byte = *b;
            if (!e32.write_all(&byte, 1)) ui->log(strprintf("Write to %s failed: %s", opt.port.c_str(), strerror(errno)));
        }

        const int rc = poll(fds, nfds, 50);
        if (rc < 0 && errno != EINTR) {
            ui->log(strprintf("poll: %s", strerror(errno)));
            exit_code = 1;
            break;
        }
        const int64_t now = now_ms();

        if (rc > 0 && (fds[0].revents & POLLIN)) {
            uint8_t buf[64];
            const ssize_t n = read(e32.uart_fd(), buf, sizeof buf);
            for (ssize_t i = 0; i < n; i++) link.on_rx(buf[i], now);
        } else if (rc > 0 && (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL))) {
            ui->log("The serial port closed or reported an error. Stopping.");
            exit_code = 1;
            break;
        }

        if (rc > 0 && nfds == 2 && fds[1].revents) {
            char in[128];
            const ssize_t n = read(STDIN_FILENO, in, sizeof in);
            if (n <= 0) {
                nfds = 1;  // stdin closed (e.g. started from a script): keep running, stop reading it
            } else {
                // Dashboard: every key is a command. Plain: one command per line.
                std::vector<Input> inputs;
                if (interactive) {
                    for (ssize_t i = 0; i < n; i++) {
                        const Input k = parse_word(std::string(1, in[i]));
                        if (k != Input::Unknown) inputs.push_back(k);
                    }
                } else {
                    line_buf.append(in, size_t(n));
                    size_t nl;
                    while ((nl = line_buf.find('\n')) != std::string::npos) {
                        const std::string word = line_buf.substr(0, nl);
                        line_buf.erase(0, nl + 1);
                        const Input k = parse_word(word);
                        if (k == Input::Unknown) ui->log("Unknown command '" + word + "' (l, r, s, q)");
                        inputs.push_back(k);
                    }
                }
                for (const Input k : inputs) {
                    if (k == Input::Left)   request_release(RP_CMD_RELEASE_LEFT, link, *ui);
                    if (k == Input::Right)  request_release(RP_CMD_RELEASE_RIGHT, link, *ui);
                    if (k == Input::Status) ui->print_status(ctx);
                    if (k == Input::Quit)   g_quit = 1;
                }
            }
        }

        link.tick(now);
        bool changed = false;
        for (const LinkEvent& ev : link.take_events()) {
            const std::string text = describe(ev, link, opt.verbose);
            if (!text.empty()) ui->log(text);
            changed = true;
        }
        if (changed || now >= next_render) {
            ui->render(ctx);
            next_render = now + UI_REFRESH_MS;
        }
    }

    ui->log("Stopped.");
    ui.reset();  // restores the terminal
    return exit_code;
}
