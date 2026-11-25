#include "hal/linux/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

#include "hal/linux/linux_clock.hpp"

namespace drone {

namespace {

speed_t to_speed(int baud) {
  switch (baud) {
    case 9600: return B9600;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: throw std::runtime_error("baud không hỗ trợ: " + std::to_string(baud));
  }
}

}  // namespace

SerialPort::SerialPort(const std::string& path, int baud) {
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) throw std::runtime_error("không mở được " + path + ": " + std::strerror(errno));
  termios tio{};
  if (tcgetattr(fd_, &tio) != 0) {
    ::close(fd_);
    throw std::runtime_error("tcgetattr " + path + ": " + std::strerror(errno));
  }
  cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~static_cast<tcflag_t>(CSTOPB | CRTSCTS);
  cfsetispeed(&tio, to_speed(baud));
  cfsetospeed(&tio, to_speed(baud));
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
    ::close(fd_);
    throw std::runtime_error("tcsetattr " + path + ": " + std::strerror(errno));
  }
  flush_input();
}

SerialPort::~SerialPort() {
  if (fd_ >= 0) ::close(fd_);
}

bool SerialPort::write_all(const uint8_t* data, std::size_t n) {
  std::size_t done = 0;
  while (done < n) {
    const ssize_t w = ::write(fd_, data + done, n - done);
    if (w < 0) {
      if (errno == EINTR) continue;
      if (errno == EAGAIN) {
        pollfd p{fd_, POLLOUT, 0};
        ::poll(&p, 1, 10);
        continue;
      }
      return false;
    }
    done += static_cast<std::size_t>(w);
  }
  return true;
}

bool SerialPort::write_paced(const uint8_t* data, std::size_t n, double gap_s) {
  const double t0 = mono_now();
  for (std::size_t i = 0; i < n; ++i) {
    while (mono_now() - t0 < static_cast<double>(i) * gap_s) {}
    if (!write_all(data + i, 1)) return false;
  }
  return true;
}

bool SerialPort::read_exact(uint8_t* out, std::size_t n, double timeout_s) {
  const double deadline = mono_now() + timeout_s;
  std::size_t got = 0;
  while (got < n) {
    const double left = deadline - mono_now();
    if (left <= 0) return false;
    pollfd p{fd_, POLLIN, 0};
    const int ms = static_cast<int>(left * 1000.0) + 1;
    const int rc = ::poll(&p, 1, ms);
    if (rc < 0 && errno != EINTR) return false;
    if (rc <= 0) continue;
    const ssize_t r = ::read(fd_, out + got, n - got);
    if (r < 0 && errno != EAGAIN && errno != EINTR) return false;
    if (r > 0) got += static_cast<std::size_t>(r);
  }
  return true;
}

void SerialPort::flush_input() { tcflush(fd_, TCIFLUSH); }

}  // namespace drone
