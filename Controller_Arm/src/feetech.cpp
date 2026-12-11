#include "controller_arm/feetech.hpp"

#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <sys/file.h>
#include <unistd.h>

namespace controller_arm {
namespace {
using Byte = std::uint8_t;
constexpr Byte kRead = 0x02, kSyncRead = 0x82, kBroadcast = 0xfe;
constexpr Byte kPosition = 0x38, kSize = 2;

[[noreturn]] void fail(const std::string& what) {
  throw std::system_error(errno, std::generic_category(), what);
}

speed_t speed(int baud) {
  switch (baud) {
    case 1000000: return B1000000;
    case 500000: return B500000;
    case 115200: return B115200;
    case 57600: return B57600;
    case 38400: return B38400;
    default: throw std::invalid_argument("不支持的串口波特率");
  }
}

bool ready(int fd, short events, Clock::time_point deadline) {
  for (;;) {
    const auto left = std::chrono::duration_cast<std::chrono::nanoseconds>(
        deadline - Clock::now()).count();
    if (left <= 0) return false;
    const timespec wait{left / 1000000000, left % 1000000000};
    pollfd p{fd, events, 0};
    const int n = ::ppoll(&p, 1, &wait, nullptr);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) fail("等待串口");
    if (p.revents & (POLLHUP | POLLERR | POLLNVAL))
      throw std::runtime_error("主动臂串口已断开或发生 I/O 错误");
    return n > 0;
  }
}

Byte checksum(const Byte* packet, std::size_t size_without_checksum) {
  Byte sum = 0;
  for (std::size_t i = 2; i < size_without_checksum; ++i) sum += packet[i];
  return static_cast<Byte>(~sum);
}
}  // namespace

bool Frame::complete() const {
  return std::all_of(positions.begin(), positions.end(),
                     [](const Position& p) { return p.valid(); });
}

FeetechBus::FeetechBus(const std::string& port, int baud, std::chrono::milliseconds timeout)
    : timeout_(timeout) {
  const auto rate = speed(baud);
  if (timeout.count() <= 0) throw std::invalid_argument("超时应大于零");
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) fail("打开 " + port);
  try {
    if (::flock(fd_, LOCK_EX | LOCK_NB) < 0) fail("主动臂串口已被占用");
    if (::tcgetattr(fd_, &saved_) < 0) fail("读取串口配置");
    termios config = saved_;
    ::cfmakeraw(&config);
    config.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS | CSIZE);
    config.c_cflag |= CLOCAL | CREAD | CS8;
    config.c_cc[VMIN] = 0;
    config.c_cc[VTIME] = 0;
    if (::cfsetspeed(&config, rate) < 0 || ::tcsetattr(fd_, TCSANOW, &config) < 0)
      fail("配置串口 8N1");
  } catch (...) {
    ::close(fd_);
    throw;
  }
}

FeetechBus::~FeetechBus() {
  ::tcsetattr(fd_, TCSANOW, &saved_);
  ::close(fd_);
}

Ids FeetechBus::discover() {
  Ids result{};
  std::size_t found = 0;
  std::string names;
  for (Byte id = 0; id <= 7; ++id) {
    Frame probe;
    probe.ids[0] = id;
    for (int retry = 0; retry < 2 && !probe.positions[0].received; ++retry)
      query(probe, 0, 1);
    if (!probe.positions[0].received) continue;
    if (found < result.size()) result[found] = id;
    ++found;
    names += " " + std::to_string(id);
  }
  if (found != result.size())
    throw std::runtime_error("在 0..7 发现 " + std::to_string(found) +
        " 路，预期 7 路。收到应答的 ID [" + names +
        " ]。检查供电、接线、波特率，或用 --ids 指定七个 ID");
  return result;
}

void FeetechBus::configure(const Ids& ids, Mode mode) {
  std::array<bool, 256> seen{};
  for (const Byte id : ids) {
    if (id >= kBroadcast || seen[id]) throw std::invalid_argument("舵机 ID 无效或重复");
    seen[id] = true;
  }
  ids_ = ids;
  mode_ = mode;
  if (mode == Mode::Auto) {
    mode_ = Mode::Sync;
    // Decide once on startup. Do not switch modes on individual dropped runtime frames.
    if (!poll().complete() && !poll().complete()) mode_ = Mode::Read;
  }
}

Frame FeetechBus::poll() {
  if (mode_ == Mode::Auto) throw std::logic_error("请先调用 configure()");
  Frame frame;
  frame.ids = ids_;
  frame.start = Clock::now();
  if (mode_ == Mode::Sync) {
    query(frame, 0, ids_.size());
  } else {
    for (std::size_t i = 0; i < ids_.size(); ++i) query(frame, i, 1);
  }
  frame.end = Clock::now();
  return frame;
}

void FeetechBus::query(Frame& frame, std::size_t first, std::size_t count) {
  const bool sync = count > 1;
  std::array<Byte, 15> tx{0xff, 0xff, sync ? kBroadcast : frame.ids[first],
                          static_cast<Byte>(sync ? count + 4 : 4),
                          sync ? kSyncRead : kRead, kPosition, kSize};
  if (sync) std::copy_n(frame.ids.begin() + first, count, tx.begin() + 7);
  const std::size_t size = 8 + (sync ? count : 0);
  tx[size - 1] = checksum(tx.data(), size - 1);

  // Discard a previous incomplete round. A new frame never inherits old positions.
  if (::tcflush(fd_, TCIFLUSH) < 0) fail("清理串口输入");
  const auto deadline = Clock::now() + timeout_;
  for (std::size_t sent = 0; sent < size;) {
    if (!ready(fd_, POLLOUT, deadline)) throw std::runtime_error("发送读取请求超时");
    const auto n = ::write(fd_, tx.data() + sent, size - sent);
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (n < 0) fail("发送读取请求");
    sent += n;
  }

  // A 2-byte position reply always has 8 bytes. Slide past noise, truncated packets,
  // local echoes and bad checksums. A USB read may contain any fraction of a round.
  std::array<Byte, 8> rx{};
  std::size_t used = 0, remaining = count;
  while (remaining && ready(fd_, POLLIN, deadline)) {
    Byte chunk[128];
    const auto n = ::read(fd_, chunk, sizeof(chunk));
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (n < 0) fail("读取位置应答");
    if (n == 0) throw std::runtime_error("串口已断开");
    for (ssize_t j = 0; j < n; ++j) {
      rx[used++] = chunk[j];
      if (used != rx.size()) continue;
      if (rx[0] == 0xff && rx[1] == 0xff && rx[2] < kBroadcast && rx[3] == 4) {
        if (checksum(rx.data(), 7) == rx[7]) {
          if (sync || !std::equal(rx.begin(), rx.end(), tx.begin())) {
            for (auto i = first; i < first + count; ++i) {
              auto& p = frame.positions[i];
              if (rx[2] != frame.ids[i] || p.received) continue;
              p = {true, rx[4], static_cast<std::uint16_t>(rx[5] | (rx[6] << 8))};
              --remaining;
              break;
            }
          }
          used = 0;
          continue;
        }
        ++frame.checksum_errors;
      }
      std::move(rx.begin() + 1, rx.end(), rx.begin());
      --used;
    }
  }
}

}  // namespace controller_arm
