#include "controller_arm/feetech.hpp"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

namespace {
using namespace controller_arm;
using namespace std::chrono;
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

struct Options {
  std::string port;
  std::optional<Ids> ids;
  Mode mode = Mode::Auto;
  bool stream = false;
  int baud = 1000000, rate = 200, print_hz = 10, timeout_ms = 8, count = 0;
};

int number(std::string_view s, int low, int high) {
  int value{};
  const auto result = std::from_chars(s.data(), s.data() + s.size(), value);
  if (result.ec != std::errc{} || result.ptr != s.data() + s.size() || value < low || value > high)
    throw std::invalid_argument("参数超出范围或格式错误: " + std::string(s));
  return value;
}

Ids parse_ids(std::string_view text) {
  Ids ids{};
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto comma = text.find(',');
    if ((i == ids.size() - 1) != (comma == text.npos))
      throw std::invalid_argument("--ids 需要 7 个用逗号分隔的 ID");
    ids[i] = static_cast<std::uint8_t>(number(text.substr(0, comma), 0, 253));
    if (comma != text.npos) text.remove_prefix(comma + 1);
  }
  return ids;
}

Options parse(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout << R"(飞特 STS 七轴只读监视器，Ctrl+C 退出
  --port PATH           必填，飞特主动臂的串口，推荐 /dev/serial/by-id/ 下的路径
  --ids 1,2,3,4,5,6,7   按指定顺序读取，默认从 0..7 识别七个 ID
  --baud N              默认 1000000，支持 500000、115200、57600、38400
  --mode auto|sync|read 默认优先同步读，不支持时回退逐个读取
  --rate HZ             总线采集目标频率，默认 200
  --print-hz HZ         终端刷新频率，默认 10，最多每帧一行
  --timeout-ms N        每个请求的等待上限，默认 8 ms
  --count N             打印 N 行后退出，默认 0 表示持续运行
  --stream              每帧输出 CSV，含单调时间戳和 ID 表头，无效值留空
)";
      std::exit(0);
    }
    if (arg == "--stream") {
      opt.stream = true;
      continue;
    }
    if (++i == argc) throw std::invalid_argument(arg + " 缺少参数");
    const std::string value = argv[i];
    if (arg == "--port") opt.port = value;
    else if (arg == "--ids") opt.ids = parse_ids(value);
    else if (arg == "--baud") opt.baud = number(value, 1, 1000000);
    else if (arg == "--rate") opt.rate = number(value, 1, 1000);
    else if (arg == "--print-hz") opt.print_hz = number(value, 1, 1000);
    else if (arg == "--timeout-ms") opt.timeout_ms = number(value, 1, 1000);
    else if (arg == "--count") opt.count = number(value, 0, 1000000000);
    else if (arg == "--mode") {
      if (value == "auto") opt.mode = Mode::Auto;
      else if (value == "sync") opt.mode = Mode::Sync;
      else if (value == "read") opt.mode = Mode::Read;
      else throw std::invalid_argument("未知模式 " + value);
    } else throw std::invalid_argument("未知参数 " + arg);
  }
  if (opt.port.empty()) throw std::invalid_argument("请用 --port 指定主动臂串口");
  return opt;
}

void stream_frame(const Frame& frame) {
  std::cout << duration_cast<nanoseconds>(frame.end.time_since_epoch()).count();
  for (const auto& p : frame.positions) {
    std::cout << ',';
    if (p.valid()) std::cout << p.ticks();
  }
  std::cout << '\n' << std::flush;
}

void display(const Frame& frame, const Frame& previous, std::uint64_t sequence,
             std::uint64_t bad, std::uint64_t checksums) {
  static const bool color = ::isatty(STDOUT_FILENO) && !std::getenv("NO_COLOR");
  std::cout << '#' << std::setw(7) << sequence;
  for (std::size_t i = 0; i < frame.ids.size(); ++i) {
    const auto& p = frame.positions[i];
    const auto& last = previous.positions[i];
    const bool changed = last.valid() && last.raw != p.raw;
    if (color && (changed || !p.valid()))
      std::cout << (p.valid() ? "\033[1;36m" : "\033[1;31m");
    std::cout << "  ID" << int(frame.ids[i]) << '=';
    if (p.valid()) {
      std::cout << std::left << std::setw(4) << p.ticks() << std::right;
    } else {
      std::cout << "ERR";
      if (p.received) std::cout << "(0x" << std::hex << int(p.status) << std::dec
                                << ',' << p.ticks() << ')';
    }
    if (color && (changed || !p.valid())) std::cout << "\033[0m";
  }
  std::cout << "  bad=" << bad << " checksum=" << checksums << '\n' << std::flush;
}

bool same_device(const struct stat& port, const struct stat& other) {
  return S_ISCHR(port.st_mode) && S_ISCHR(other.st_mode) && port.st_rdev == other.st_rdev;
}

bool is_follower_port(const std::string& port) {
  struct stat selected{}, candidate{};
  if (::stat(port.c_str(), &selected) != 0) return false;
  const char* follower = std::getenv("R1_FOLLOWER_PORT");
  if (follower && *follower && ::stat(follower, &candidate) == 0 && S_ISCHR(candidate.st_mode))
    return same_device(selected, candidate);
  // The supplied wiring uses a CH340 for the leader and an FTDI converter for
  // the follower. Match aliases as well as ttyUSB numbers, without opening a device.
  std::error_code ec;
  for (const auto& link : std::filesystem::directory_iterator("/dev/serial/by-id", ec)) {
    if (link.path().filename().string().find("usb-FTDI_USB__-__Serial_Converter_") == 0 &&
        ::stat(link.path().c_str(), &candidate) == 0 && same_device(selected, candidate)) return true;
  }
  return false;
}

int run(const Options& opt) {
  if (is_follower_port(opt.port))
    throw std::runtime_error("选中了从动臂串口或其型号的 FTDI 转换器，请核对接线；"
                             "两侧均用 FTDI 时可用 R1_FOLLOWER_PORT 标明从动臂");
  if (::access(opt.port.c_str(), R_OK | W_OK) != 0 && errno == EACCES)
    throw std::runtime_error("当前账户缺少串口读写权限，请检查 dialout 组或设备 ACL: " + opt.port);
  FeetechBus bus(opt.port, opt.baud, milliseconds(opt.timeout_ms));
  const auto ids = opt.ids ? *opt.ids : bus.discover();
  bus.configure(ids, opt.mode);
  std::cerr << "主动臂 " << opt.port << "  " << opt.baud << " 8N1  "
            << (bus.mode() == Mode::Sync ? "SYNC READ" : "READ")
            << "  采集目标 " << opt.rate << " Hz  输出 "
            << (opt.stream ? opt.rate : std::min(opt.rate, opt.print_hz))
            << " Hz  单位 ticks  Ctrl+C 退出\n";
  if (opt.stream) {
    std::cout << "monotonic_ns";
    for (auto id : ids) std::cout << ",ID" << int(id);
    std::cout << '\n' << std::flush;
  }

  const auto period = nanoseconds(1000000000 / opt.rate);
  const auto print_period = nanoseconds(1000000000 / opt.print_hz);
  const auto start = Clock::now();
  auto next = start, next_print = start;
  auto first_sample = start, last_sample = start;
  Frame previous;
  std::uint64_t frames = 0, bad = 0, checksums = 0;
  int printed = 0;
  while (!stopped) {
    const auto frame = bus.poll();
    if (frames == 0) first_sample = frame.end;
    last_sample = frame.end;
    ++frames;
    bad += !frame.complete();
    checksums += frame.checksum_errors;
    if (opt.stream) {
      stream_frame(frame);
      if (opt.count && ++printed == opt.count) break;
    } else if (opt.print_hz >= opt.rate || frame.end >= next_print) {
      display(frame, previous, frames, bad, checksums);
      previous = frame;
      if (opt.count && ++printed == opt.count) break;
      do { next_print += print_period; } while (next_print <= frame.end);
    }
    next += period;
    const auto now = Clock::now();
    if (next < now) next = now;  // Drop scheduling debt instead of bursting.
    if (!stopped) std::this_thread::sleep_until(next);
  }
  const auto elapsed = duration<double>(last_sample - first_sample).count();
  std::cerr << "采集 " << frames << " 帧，完整 " << (frames - bad) << " 帧，异常 "
            << bad << " 帧，校验错误 " << checksums;
  if (frames > 1 && elapsed > 0)
    std::cerr << "，平均 " << std::fixed << std::setprecision(1)
              << (frames - 1) / elapsed << " Hz";
  std::cerr << '\n';
  return frames > bad ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);
  try {
    return run(parse(argc, argv));
  } catch (const std::exception& e) {
    std::cerr << "主动臂读取失败: " << e.what() << '\n';
    return 1;
  }
}
