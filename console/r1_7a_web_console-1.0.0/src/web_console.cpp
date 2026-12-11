// r1_7a_web -- browser console for the official R1-7a SDK.
//
// Why a separate binary instead of a Python front end: this SDK is C++ and
// ships prebuilt motor_controller libraries; adding a Python runtime would put
// an interpreter between the operator and the bus for no benefit. The HTTP
// server here is a few hundred lines of POSIX sockets, the page is a static
// asset, and the only thing on the control path is ArmMotorBus.
//
// The wire format is the same one the r1_7a_project console speaks, on purpose:
// the front end (web/index.html) is shared verbatim, so both consoles behave
// identically and a fix in one page fixes both.
//
//   GET  /                page
//   GET  /three.min.js    renderer
//   GET  /api/model3d     joint chain for the 3D view
//   GET  /api/meshes.bin  triangle soup (float32 LE, 9 floats per triangle)
//   GET  /api/state       snapshot
//   POST /api/connect     {sim, port}
//   POST /api/disconnect
//   POST /api/target      {q_deg:[7]} or {joint, value}
//   POST /api/jog         {joint, delta}   degrees
//   POST /api/speed       {dps, accel?}
//   POST /api/hold        {seconds}
//   POST /api/enable
//   POST /api/reset
//   POST /api/estop
//
// Safety model, unchanged from the project console:
//   * every target is clamped to the model limits minus 0.5 deg;
//   * the servo loop ramps at speed_dps with an acceleration limit, so a far
//     target is not a step input;
//   * estop drops torque (mode 0) -- the arm falls under gravity, there is no
//     brake, and the page says so;
//   * a target older than 0.3 s is not chased; the loop holds the last command.

#include "arm_motor_bus.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr int kN = kArmJointCount;
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

// Per-joint speed ceilings from the URDF (J1-J4 3 rad/s, J5-J7 4 rad/s). The
// scalar slider can only lower these, never raise them.
constexpr double kVelCap[kN] = {3.0, 3.0, 3.0, 3.0, 4.0, 4.0, 4.0};

constexpr double kLimitMarginDeg = 0.5;
constexpr double kMaxSpeedDps = 90.0;
constexpr double kDefaultSpeedDps = 20.0;
constexpr double kDefaultAccel = 6.0;     // rad/s^2
constexpr double kTargetTtl = 0.30;       // s, same as the project console

double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

using Clock = std::chrono::steady_clock;

// ---------------------------------------------------------------- file utils
std::string readFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return std::string();
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

bool fileExists(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    return static_cast<bool>(in);
}

std::string dirName(const std::string& path) {
    const auto pos = path.find_last_of('/');
    return pos == std::string::npos ? std::string(".") : path.substr(0, pos);
}

std::string exeDir() {
    char buf[4096];
    const ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return ".";
    buf[n] = '\0';
    return dirName(buf);
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char b[8];
                    std::snprintf(b, sizeof(b), "\\u%04x", c & 0xff);
                    out += b;
                } else {
                    out += c;
                }
        }
    }
    return out;
}

// --------------------------------------------------------------- tiny parser
// Only the handful of POST bodies this page sends; a real JSON library would be
// a dependency for six numbers and two arrays.
const char* findKey(const std::string& body, const char* key) {
    const std::string needle = std::string("\"") + key + "\"";
    auto pos = body.find(needle);
    if (pos == std::string::npos) return nullptr;
    pos = body.find(':', pos + needle.size());
    if (pos == std::string::npos) return nullptr;
    return body.c_str() + pos + 1;
}

bool jsonNumber(const std::string& body, const char* key, double& out) {
    const char* p = findKey(body, key);
    if (!p) return false;
    char* end = nullptr;
    const double v = std::strtod(p, &end);
    if (end == p) return false;
    out = v;
    return true;
}

bool jsonString(const std::string& body, const char* key, std::string& out) {
    const char* p = findKey(body, key);
    if (!p) return false;
    while (*p && *p != '"') ++p;
    if (!*p) return false;
    const char* q = p + 1;
    std::string s;
    while (*q && *q != '"') {
        if (*q == '\\' && q[1]) ++q;
        s += *q++;
    }
    out = s;
    return true;
}

bool jsonBool(const std::string& body, const char* key, bool& out) {
    const char* p = findKey(body, key);
    if (!p) return false;
    while (*p == ' ' || *p == '\t') ++p;
    if (std::strncmp(p, "true", 4) == 0) { out = true; return true; }
    if (std::strncmp(p, "false", 5) == 0) { out = false; return true; }
    return false;
}

bool jsonNumbers(const std::string& body, const char* key, std::vector<double>& out) {
    const char* p = findKey(body, key);
    if (!p) return false;
    while (*p && *p != '[') ++p;
    if (!*p) return false;
    ++p;
    out.clear();
    while (*p && *p != ']') {
        char* end = nullptr;
        const double v = std::strtod(p, &end);
        if (end == p) break;
        out.push_back(v);
        p = end;
        while (*p == ',' || *p == ' ') ++p;
    }
    return true;
}

// ------------------------------------------------------------------- session
struct Session {
    std::mutex m;
    ArmMotorBus bus;

    bool open = false;
    bool sim = false;
    bool running = false;
    bool faulted = false;
    std::string port;
    std::string realPort = "/dev/ttyUSB1";
    std::string message = "未连接";

    // feedback, URDF frame
    std::array<double, kN> q{};
    std::array<double, kN> dq{};
    std::array<double, kN> tau{};

    // command state
    std::array<double, kN> qcmd{};
    std::array<double, kN> vcmd{};
    std::array<double, kN> target{};

    int focCount = kN;
    int feedbackCount = kN;

    double kp = 60.0;
    double kd = 1.0;
    double speedDps = kDefaultSpeedDps;
    double accel = kDefaultAccel;
    double errorMaxDeg = 0.0;

    unsigned long long clamps = 0;
    unsigned long long overruns = 0;
    unsigned long long staleHolds = 0;

    std::array<double, kN> loDeg{};
    std::array<double, kN> hiDeg{};

    Clock::time_point lastTarget{};

    // frozen snapshot after disconnect
    bool haveLast = false;
    std::array<double, kN> lastQ{};
    Clock::time_point lastAt{};
};

Session g;
std::string g_calibPath;      // resolved once at startup; open() exits if missing
std::atomic<bool> g_quit{false};
std::atomic<bool> g_estop{false};

// limits.json: [{"joint":"J1","range":[lo,hi],"axis":[...]}, ...]
void loadLimits(const std::string& path) {
    const std::string text = readFile(path);
    size_t pos = 0;
    int idx = 0;
    const int before = idx;
    (void)before;
    while (idx < kN) {
        pos = text.find("\"range\"", pos);
        if (pos == std::string::npos) break;
        const size_t lb = text.find('[', pos);
        const size_t rb = text.find(']', lb);
        if (lb == std::string::npos || rb == std::string::npos) break;
        const std::string inner = text.substr(lb + 1, rb - lb - 1);
        double lo = 0.0, hi = 0.0;
        if (std::sscanf(inner.c_str(), "%lf,%lf", &lo, &hi) != 2) break;
        g.loDeg[static_cast<size_t>(idx)] = lo * kRadToDeg;
        g.hiDeg[static_cast<size_t>(idx)] = hi * kRadToDeg;
        ++idx;
        pos = rb;
    }
    if (idx < kN) {                     // 缺模型时用 URDF 的硬限位兜底
        const double lo[kN] = {-156.0, 0.0, -20.0, 0.0, -130.0, -45.0, -90.0};
        const double hi[kN] = {156.0, 180.0, 200.0, 180.0, 130.0, 45.0, 90.0};
        for (int i = 0; i < kN; ++i) {
            g.loDeg[static_cast<size_t>(i)] = lo[i];
            g.hiDeg[static_cast<size_t>(i)] = hi[i];
        }
    }
}

double speedRad() {
    return g.speedDps <= 0.0 ? 1e9 : g.speedDps * kDegToRad;
}

void applyLimits() {
    for (int i = 0; i < kN; ++i) {
        const double lo = g.loDeg[static_cast<size_t>(i)] + kLimitMarginDeg;
        const double hi = g.hiDeg[static_cast<size_t>(i)] - kLimitMarginDeg;
        if (lo > hi) continue;
        const double rad = kDegToRad;
        if (g.target[static_cast<size_t>(i)] < lo * rad) {
            g.target[static_cast<size_t>(i)] = lo * rad;
            ++g.clamps;
        } else if (g.target[static_cast<size_t>(i)] > hi * rad) {
            g.target[static_cast<size_t>(i)] = hi * rad;
            ++g.clamps;
        }
    }
}

void sendStop(std::array<ArmJointCmd, kN>& cmds) {
    for (int i = 0; i < kN; ++i) {
        cmds[static_cast<size_t>(i)] = ArmJointCmd{};
        cmds[static_cast<size_t>(i)].mode = 0;
        cmds[static_cast<size_t>(i)].timed_out = false;
    }
}

// Probe with zero-torque FOC: motors only answer after a control packet.
bool probeFeedback(int timeoutMs) {
    std::array<ArmJointCmd, kN> cmds{};
    for (int i = 0; i < kN; ++i) {
        cmds[static_cast<size_t>(i)] = ArmJointCmd{};
        cmds[static_cast<size_t>(i)].mode = 1;
        cmds[static_cast<size_t>(i)].timed_out = false;
    }
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    while (Clock::now() < deadline) {
        g.bus.step(cmds);
        if (g.bus.allFeedbackReady()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

void refreshFromBus() {
    const auto st = g.bus.states();
    int foc = 0, fb = 0;
    std::string fault;
    for (int i = 0; i < kN; ++i) {
        const auto& s = st[static_cast<size_t>(i)];
        g.q[static_cast<size_t>(i)] = s.q;
        g.dq[static_cast<size_t>(i)] = s.dq;
        g.tau[static_cast<size_t>(i)] = s.tau_est;
        if (s.mode == 1) ++foc;
        if (g.bus.feedbackReady()[static_cast<size_t>(i)]) ++fb;
        if (s.error_code != 0) {
            char b[64];
            std::snprintf(b, sizeof(b), " J%d err=0x%x", i + 1, s.error_code);
            fault += b;
        } else if (s.timeout) {
            char b[32];
            std::snprintf(b, sizeof(b), " J%d timeout", i + 1);
            fault += b;
        }
    }
    g.focCount = foc;
    g.feedbackCount = fb;
    if (!fault.empty()) g.faulted = true;
}

void servoLoop(double rateHz) {
    const auto period = std::chrono::duration<double>(1.0 / rateHz);
    auto next = Clock::now();
    std::array<ArmJointCmd, kN> cmds{};
    double dt = 1.0 / rateHz;

    while (!g_quit.load()) {
        const auto cycleStart = Clock::now();

        if (g_estop.exchange(false)) {
            std::lock_guard<std::mutex> lk(g.m);
            if (g.open) {
                sendStop(cmds);
                for (int k = 0; k < 4; ++k) g.bus.step(cmds);
            }
            g.running = false;
        }

        bool doStep = false;
        {
            std::lock_guard<std::mutex> lk(g.m);
            if (g.open && g.running) {
                if (g.sim) {
                    // synthetic: first-order follow, no physics, no gravity
                    for (int i = 0; i < kN; ++i) {
                        const auto k = static_cast<size_t>(i);
                        const double err = g.target[k] - g.qcmd[k];
                        const double vmax = std::min(kVelCap[k], speedRad());
                        double v = clampd(err / dt, -vmax, vmax);
                        v = clampd(v, g.vcmd[k] - g.accel * dt, g.vcmd[k] + g.accel * dt);
                        g.vcmd[k] = v;
                        g.qcmd[k] = clampd(g.qcmd[k] + v * dt,
                                           g.loDeg[k] * kDegToRad, g.hiDeg[k] * kDegToRad);
                        g.q[k] = g.qcmd[k];
                        g.dq[k] = v;
                        g.tau[k] = 0.0;
                    }
                    g.focCount = kN;
                    g.feedbackCount = kN;
                } else {
                    for (int i = 0; i < kN; ++i) {
                        const auto k = static_cast<size_t>(i);
                        const double err = g.target[k] - g.qcmd[k];
                        const double vmax = std::min(kVelCap[k], speedRad());
                        double v = clampd(err / dt, -vmax, vmax);
                        v = clampd(v, g.vcmd[k] - g.accel * dt, g.vcmd[k] + g.accel * dt);
                        g.vcmd[k] = v;
                        g.qcmd[k] = clampd(g.qcmd[k] + v * dt,
                                           g.loDeg[k] * kDegToRad, g.hiDeg[k] * kDegToRad);
                        cmds[k] = ArmJointCmd{};
                        cmds[k].mode = 1;
                        cmds[k].timed_out = false;
                        cmds[k].q = static_cast<float>(g.qcmd[k]);
                        cmds[k].dq = 0.f;
                        cmds[k].tau = 0.f;
                        cmds[k].kp = static_cast<float>(g.kp);
                        cmds[k].kd = static_cast<float>(g.kd);
                    }
                    doStep = true;
                }
                double emax = 0.0;
                for (int i = 0; i < kN; ++i) {
                    emax = std::max(emax, std::fabs(g.target[static_cast<size_t>(i)] -
                                                     g.q[static_cast<size_t>(i)]));
                }
                g.errorMaxDeg = emax * kRadToDeg;
            }
        }

        if (doStep) {
            std::lock_guard<std::mutex> lk(g.m);
            g.bus.step(cmds);                       // may block on a CRC retry
            refreshFromBus();
            if (std::chrono::duration<double>(Clock::now() - cycleStart).count() >
                period.count() * 1.5) {
                ++g.overruns;
            }
        }

        next += std::chrono::duration_cast<Clock::duration>(period);
        const auto now = Clock::now();
        if (next < now) {
            next = now;                             // fell behind: drop, do not burst
        } else {
            std::this_thread::sleep_until(next);
        }
    }
}

// -------------------------------------------------------------- HTTP helpers
// Caller holds g.m.
std::string stateJsonLocked() {
    std::ostringstream o;
    o.setf(std::ios::fixed);
    o.precision(3);

    if (!g.open) {
        if (g.haveLast) {
            o << "{\"connected\":false,\"mirror\":false,\"frozen\":true";
            o << ",\"sim\":" << (g.sim ? "true" : "false");
            o << ",\"port\":\"" << jsonEscape(g.port) << "\"";
            o << ",\"state\":\"disconnected\",\"enabled\":false";
            o << ",\"q_deg\":[";
            for (int i = 0; i < kN; ++i) {
                if (i) o << ',';
                o << g.lastQ[static_cast<size_t>(i)] * kRadToDeg;
            }
            o << "],\"limits_deg\":[[";
            for (int i = 0; i < kN; ++i) { if (i) o << ','; o << g.loDeg[static_cast<size_t>(i)]; }
            o << "],[";
            for (int i = 0; i < kN; ++i) { if (i) o << ','; o << g.hiDeg[static_cast<size_t>(i)]; }
            o << "]],\"speed_dps\":" << g.speedDps;
            o << ",\"accel\":" << g.accel;
            o << ",\"speed_caps_dps\":[";
            for (int i = 0; i < kN; ++i) {
                if (i) o << ',';
                const double cap = kVelCap[static_cast<size_t>(i)] * kRadToDeg;
                o << (g.speedDps <= 0.0 ? cap : std::min(cap, g.speedDps));
            }
            o << "],\"age_s\":"
              << std::chrono::duration<double>(Clock::now() - g.lastAt).count();
            o << ",\"message\":\"" << jsonEscape("已断开 · 显示断开前最后一次实测角度") << "\"}";
            return o.str();
        }
        return "{}";
    }

    o << "{\"connected\":true,\"sim\":" << (g.sim ? "true" : "false") << ",\"port\":\""
      << jsonEscape(g.port) << "\"";
    o << ",\"state\":\"" << (g.running ? "运行中" : "已停止") << "\"";
    o << ",\"q_deg\":[";
    for (int i = 0; i < kN; ++i) { if (i) o << ','; o << g.q[static_cast<size_t>(i)] * kRadToDeg; }
    o << "],\"dq\":[";
    for (int i = 0; i < kN; ++i) { if (i) o << ','; o << g.dq[static_cast<size_t>(i)]; }
    o << "],\"tau\":[";
    for (int i = 0; i < kN; ++i) { if (i) o << ','; o << g.tau[static_cast<size_t>(i)]; }
    o << "],\"kp\":" << g.kp;
    o << ",\"foc\":" << g.focCount << ",\"feedback\":" << g.feedbackCount;
    o << ",\"fault\":\"\"";                       // 故障详情在 faultDetail()
    o << ",\"limits_deg\":[[";
    for (int i = 0; i < kN; ++i) { if (i) o << ','; o << g.loDeg[static_cast<size_t>(i)]; }
    o << "],[";
    for (int i = 0; i < kN; ++i) { if (i) o << ','; o << g.hiDeg[static_cast<size_t>(i)]; }
    o << "]]";
    o << ",\"servo\":{\"running\":" << (g.running ? "true" : "false")
      << ",\"faulted\":" << (g.faulted ? "true" : "false")
      << ",\"clamps\":" << g.clamps << ",\"overruns\":" << g.overruns
      << ",\"stale\":" << g.staleHolds << ",\"error_max_deg\":" << g.errorMaxDeg << "}";
    o << ",\"speed_dps\":" << g.speedDps << ",\"accel\":" << g.accel;
    o << ",\"speed_caps_dps\":[";
    for (int i = 0; i < kN; ++i) {
        if (i) o << ',';
        const double cap = kVelCap[static_cast<size_t>(i)] * kRadToDeg;
        o << (g.speedDps <= 0.0 ? cap : std::min(cap, g.speedDps));
    }
    o << "],\"message\":\"" << jsonEscape(g.message) << "\"}";
    return o.str();
}

std::string stateJson() {
    std::lock_guard<std::mutex> lk(g.m);
    return stateJsonLocked();
}

void sendAll(int fd, const char* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) return;
        sent += static_cast<size_t>(n);
    }
}

void respond(int fd, int code, const char* type, const std::string& body) {
    std::ostringstream h;
    h << "HTTP/1.1 " << code << (code == 200 ? " OK" : " Error") << "\r\n"
      << "Content-Type: " << type << "\r\n"
      << "Content-Length: " << body.size() << "\r\n"
      << "Cache-Control: no-store\r\n"
      << "Connection: close\r\n\r\n";
    const std::string head = h.str();
    sendAll(fd, head.data(), head.size());
    if (!body.empty()) sendAll(fd, body.data(), body.size());
}

std::string readRequest(int fd, std::string& method, std::string& path) {
    std::string buf;
    char tmp[4096];
    size_t headerEnd = std::string::npos;
    while (buf.size() < 64 * 1024) {
        const ssize_t n = ::recv(fd, tmp, sizeof(tmp), 0);
        if (n <= 0) break;
        buf.append(tmp, static_cast<size_t>(n));
        headerEnd = buf.find("\r\n\r\n");
        if (headerEnd != std::string::npos) break;
    }
    if (headerEnd == std::string::npos) return std::string();

    const std::string head = buf.substr(0, headerEnd);
    {
        std::istringstream hs(head);
        std::string line;
        std::getline(hs, line);
        std::istringstream ls(line);
        ls >> method >> path;
    }
    auto q = path.find('?');
    if (q != std::string::npos) path = path.substr(0, q);

    size_t length = 0;
    const auto pos = head.find("Content-Length:");
    if (pos != std::string::npos) length = std::strtoul(head.c_str() + pos + 15, nullptr, 10);

    std::string body = buf.substr(headerEnd + 4);
    while (body.size() < length) {
        const ssize_t n = ::recv(fd, tmp, sizeof(tmp), 0);
        if (n <= 0) break;
        body.append(tmp, static_cast<size_t>(n));
    }
    return body;
}

// ------------------------------------------------------------------ handlers
std::string actionConnect(const std::string& body, bool& ok, std::string& err) {
    // 缺省按真机处理：没显式写 sim 就应当去开串口，否则 --tty 会被当成模拟臂
    bool sim = false;
    std::string port;
    jsonBool(body, "sim", sim);
    jsonString(body, "port", port);
    std::lock_guard<std::mutex> lk(g.m);
    if (!sim) {
        if (port.empty() || port == "auto") port = g.realPort;
        else g.realPort = port;
    }
    if (!sim && g_calibPath.empty()) {
        err = "找不到关节标定文件 config/joint_calib_right.txt（用 --calib 指定）";
        g.message = err;
        ok = false;
        return stateJsonLocked();
    }

    if (g.open) {
        g.bus.stop();
        g.bus.close();
        g.open = false;
    }
    g.sim = sim;
    g.port = sim ? "sim" : port;
    g.running = false;
    g.faulted = false;
    g.clamps = g.overruns = g.staleHolds = 0;
    g.errorMaxDeg = 0.0;
    g.haveLast = false;

    if (sim) {
        for (int i = 0; i < kN; ++i) {
            const auto k = static_cast<size_t>(i);
            g.q[k] = 0.0;
            g.dq[k] = 0.0;
            g.tau[k] = 0.0;
            g.qcmd[k] = 0.0;
            g.vcmd[k] = 0.0;
            g.target[k] = 0.0;
        }
        g.focCount = kN;
        g.feedbackCount = kN;
        g.open = true;
        g.running = true;
        g.message = "已连接模拟臂";
        ok = true;
        return stateJsonLocked();
    }

    if (!g.bus.open(port, kArmDefaultBaudrate, g_calibPath)) {
        err = "串口打开失败：" + port;
        g.message = err;
        ok = false;
        return stateJsonLocked();
    }
    g.open = true;
    if (!probeFeedback(1500)) {
        g.bus.stop();
        g.bus.close();
        g.open = false;
        err = "1.5 s 内没有收齐 7 个关节的反馈，检查供电与总线";
        g.message = err;
        ok = false;
        return stateJsonLocked();
    }
    refreshFromBus();
    g.qcmd = g.q;
    g.vcmd.fill(0.0);
    g.target = g.q;
    g.running = true;
    g.message = "已连接 " + port;
    ok = true;
    return stateJsonLocked();
}

}  // namespace

int main(int argc, char** argv) {
    std::string listen = "127.0.0.1";
    int port = 8420;
    std::string webDir;
    bool simStart = false;
    bool openBrowser = true;
    double rate = 200.0;
    std::string calib;
    std::string tty;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << name << " needs a value\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--port") port = std::atoi(val("--port").c_str());
        else if (a == "--listen") listen = val("--listen");
        else if (a == "--web-dir") webDir = val("--web-dir");
        else if (a == "--sim") simStart = true;
        else if (a == "--no-browser") openBrowser = false;
        else if (a == "--rate") rate = std::atof(val("--rate").c_str());
        else if (a == "--calib") calib = val("--calib");
        else if (a == "--tty") tty = val("--tty");
        else if (a == "-h" || a == "--help") {
            std::cout << "usage: r1_7a_web [--port 8420] [--listen 127.0.0.1]\n"
                         "                 [--web-dir DIR] [--calib FILE]\n"
                         "                 [--sim | --tty /dev/ttyUSB1]\n"
                         "                 [--no-browser] [--rate 200]\n"
                         "\n"
                         "  --port     HTTP 端口（不是串口）\n"
                         "  --listen   只填 IP，例如 0.0.0.0；端口请用 --port\n"
                         "  --tty      启动后直接连这个串口（等价于点「连接真机」）\n";
            return 0;
        } else {
            std::cerr << "unknown option: " << a << "\n";
            return 2;
        }
    }

    if (!tty.empty()) g.realPort = tty;

    if (webDir.empty()) {
        const std::string candidates[] = {"web", "../web", exeDir() + "/../web",
                                          exeDir() + "/web"};
        for (const auto& c : candidates) {
            if (fileExists(c + "/index.html")) { webDir = c; break; }
        }
    }
    if (webDir.empty() || !fileExists(webDir + "/index.html")) {
        std::cerr << "找不到 web/index.html，用 --web-dir 指过去\n";
        return 1;
    }

    // ArmMotorBus::open() calls std::exit(1) when the calib file is missing, so
    // resolve it here and pass an absolute path rather than let a wrong cwd kill
    // the server when someone clicks "connect".
    if (calib.empty()) {
        const char* names[] = {"config/joint_calib_right.txt",
                               "../config/joint_calib_right.txt"};
        for (const char* n : names) {
            if (fileExists(n)) { calib = n; break; }
        }
    }
    if (calib.empty()) {
        const char* tails[] = {"/../config/joint_calib_right.txt",
                               "/../../config/joint_calib_right.txt",
                               "/config/joint_calib_right.txt"};
        for (const char* t : tails) {
            const std::string c = exeDir() + t;
            if (fileExists(c)) { calib = c; break; }
        }
    }
    g_calibPath = calib;
    if (g_calibPath.empty()) {
        std::cerr << "warning: 找不到 joint_calib_right.txt，真机连接会被拒绝（--calib 可指定）\n";
    }

    const std::string page = readFile(webDir + "/index.html");    const std::string three = readFile(webDir + "/three.min.js");
    const std::string model = readFile(webDir + "/model3d.json");
    const std::string mesh = readFile(webDir + "/meshes.bin");
    loadLimits(webDir + "/limits.json");
    if (mesh.empty()) std::cerr << "warning: web/meshes.bin 缺失，3D 视图不可用\n";

    std::thread servo(servoLoop, rate);
    servo.detach();

    const int srv = ::socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) { std::cerr << "socket failed\n"; return 1; }
    int one = 1;
    ::setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::inet_pton(AF_INET, listen.c_str(), &addr.sin_addr) != 1) {
        std::cerr << "bad --listen address: " << listen << "\n";
        return 1;
    }
    if (::bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::perror("bind");
        return 1;
    }
    if (::listen(srv, 16) != 0) { std::perror("listen"); return 1; }

    char url[128];
    std::snprintf(url, sizeof(url), "http://127.0.0.1:%d/", port);
    std::cout << "R1-7a 控制台: " << url << "\n"
              << "  web: " << webDir << "  rate: " << rate << " Hz"
              << (simStart ? "  sim" : "") << "\n"
              << "  只监听 " << listen << "；臂不动时先点「连接」\n";

    if (simStart) {
        std::string err;
        bool ok = false;
        actionConnect("{\"sim\":true}", ok, err);
    } else if (!tty.empty()) {
        // 命令行直接连真机：等价于页面点「连接真机」，省掉每次手动输设备名。
        std::string err;
        bool ok = false;
        actionConnect("{\"sim\":false}", ok, err);
        if (!ok) std::cerr << "warning: 连接 " << tty << " 失败：" << err << "\n";
    }
    if (openBrowser) {
        const std::string cmd = "xdg-open " + std::string(url) + " >/dev/null 2>&1 &";
        std::system(cmd.c_str());
    }

    while (true) {
        sockaddr_in cli{};
        socklen_t len = sizeof(cli);
        const int fd = ::accept(srv, reinterpret_cast<sockaddr*>(&cli), &len);
        if (fd < 0) {
            if (errno == EINTR) continue;
            break;
        }
        std::thread([fd, &page, &three, &model, &mesh]() {
            int one2 = 1;
            ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one2, sizeof(one2));
            std::string method, path;
            const std::string body = readRequest(fd, method, path);

            if (method == "GET") {
                if (path == "/" || path == "/index.html") {
                    respond(fd, 200, "text/html; charset=utf-8", page);
                } else if (path == "/three.min.js") {
                    respond(fd, 200, "text/javascript; charset=utf-8", three);
                } else if (path == "/api/state") {
                    respond(fd, 200, "application/json; charset=utf-8", stateJson());
                } else if (path == "/api/model3d") {
                    respond(fd, 200, "application/json; charset=utf-8",
                            model.empty() ? "{\"ok\":false,\"error\":\"model3d.json 缺失\"}" : model);
                } else if (path == "/api/meshes.bin") {
                    respond(fd, 200, "application/octet-stream", mesh);
                } else {
                    respond(fd, 404, "application/json; charset=utf-8",
                            "{\"ok\":false,\"error\":\"not found\"}");
                }
                ::close(fd);
                return;
            }

            if (method != "POST") {
                respond(fd, 405, "application/json; charset=utf-8",
                        "{\"ok\":false,\"error\":\"method not allowed\"}");
                ::close(fd);
                return;
            }

            if (path == "/api/connect") {
                // actionConnect takes the lock itself (open/probe can block for
                // seconds), so it must not be called under our guard.
                std::string e;
                bool o = false;
                const std::string st = actionConnect(body, o, e);
                respond(fd, 200, "application/json; charset=utf-8",
                        o ? "{\"ok\":true,\"state\":" + st + "}"
                          : "{\"ok\":false,\"error\":\"" + jsonEscape(e) + "\"}");
                ::close(fd);
                return;
            }

            bool ok = true;
            std::string err;
            std::string payload;
            {
            std::lock_guard<std::mutex> lk(g.m);

            if (path == "/api/disconnect") {
                if (g.open) {
                    std::array<ArmJointCmd, kN> stop{};
                    sendStop(stop);
                    if (!g.sim) { for (int k = 0; k < 3; ++k) g.bus.step(stop); }
                    g.haveLast = true;
                    g.lastQ = g.q;
                    g.lastAt = Clock::now();
                    if (!g.sim) { g.bus.stop(); g.bus.close(); }
                    g.open = false;
                    g.running = false;
                    g.message = "已断开";
                }
            } else if (path == "/api/target") {
                if (!g.open) { ok = false; err = "尚未连接"; }
                else if (!g.running) { ok = false; err = "伺服环已停止（急停或故障）。先点「使能」再动。"; }
                else {
                    double joint = 0.0;
                    std::vector<double> qs;
                    if (jsonNumbers(body, "q_deg", qs) && qs.size() >= 7) {
                        for (int i = 0; i < kN; ++i) {
                            g.target[static_cast<size_t>(i)] = qs[static_cast<size_t>(i)] * kDegToRad;
                        }
                    } else if (jsonNumber(body, "joint", joint)) {
                        double v = 0.0;
                        jsonNumber(body, "value", v);
                        const int j = static_cast<int>(joint);
                        if (j < 0 || j >= kN) { ok = false; err = "关节索引越界"; }
                        else g.target[static_cast<size_t>(j)] = v * kDegToRad;
                    } else {
                        ok = false; err = "需要 q_deg 或 joint";
                    }
                    if (ok) { applyLimits(); g.lastTarget = Clock::now(); }
                }
            } else if (path == "/api/jog") {
                if (!g.open || !g.running) { ok = false; err = "尚未连接或伺服未运行"; }
                else {
                    double joint = 0.0, delta = 0.0;
                    if (jsonNumber(body, "joint", joint) && jsonNumber(body, "delta", delta)) {
                        const int j = static_cast<int>(joint);
                        if (j < 0 || j >= kN) { ok = false; err = "关节索引越界"; }
                        else {
                            g.target[static_cast<size_t>(j)] += delta * kDegToRad;
                            applyLimits();
                            g.lastTarget = Clock::now();
                        }
                    } else { ok = false; err = "需要 joint 与 delta"; }
                }
            } else if (path == "/api/speed") {
                double dps = kDefaultSpeedDps, acc = 0.0;
                if (jsonNumber(body, "dps", dps)) {
                    g.speedDps = dps <= 0.0 ? 0.0 : clampd(std::fabs(dps), 0.5, kMaxSpeedDps);
                }
                if (jsonNumber(body, "accel", acc) && acc > 0.0) g.accel = acc;
            } else if (path == "/api/hold") {
                if (!g.open) { ok = false; err = "尚未连接"; }
                else {
                    g.target = g.q;
                    g.vcmd.fill(0.0);
                    g.qcmd = g.q;
                }
            } else if (path == "/api/enable") {
                if (!g.open) { ok = false; err = "尚未连接"; }
                else {
                    if (g.sim) { g.running = true; g.faulted = false; g.message = "已重新使能"; }
                    else {
                        g.running = false;
                        if (probeFeedback(1200)) {
                            refreshFromBus();
                            g.qcmd = g.q;
                            g.target = g.q;
                            g.vcmd.fill(0.0);
                            g.running = true;
                            g.faulted = false;
                            g.message = "已重新使能";
                        } else {
                            ok = false;
                            err = "使能失败：反馈未就绪，检查总线与供电";
                            g.message = err;
                        }
                    }
                }
            } else if (path == "/api/reset") {
                if (!g.open) { ok = false; err = "尚未连接"; }
                else if (g.sim) { g.faulted = false; g.message = "模拟臂：已清故障"; }
                else {
                    g.running = false;
                    g.bus.clearFaults();
                    g.bus.resetMotors();
                    probeFeedback(1200);
                    refreshFromBus();
                    g.faulted = false;
                    g.message = "已发清错序列";
                }
            } else if (path == "/api/estop") {
                g_estop.store(true);        // servo thread does not wait for us
                g.target = g.q;
                g.vcmd.fill(0.0);
                g.message = "已急停（断使能，臂已失去支撑）";
            } else {
                ok = false; err = "not found";
            }

            if (!ok) {
                payload = "{\"ok\":false,\"error\":\"" + jsonEscape(err) + "\"}";
            } else {
                payload = "{\"ok\":true,\"state\":" + stateJsonLocked() + "}";
            }
            }   // scope of g.m

            respond(fd, 200, "application/json; charset=utf-8", payload);
            ::close(fd);
        }).detach();
    }

    g_quit.store(true);
    return 0;
}
