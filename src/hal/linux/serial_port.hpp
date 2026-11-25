#pragma once
// Cổng UART thô (termios), 8N1, không điều khiển luồng.

#include <cstddef>
#include <cstdint>
#include <string>

namespace drone {

class SerialPort {
 public:
  SerialPort(const std::string& path, int baud);  // ném std::runtime_error nếu không mở được
  ~SerialPort();
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  bool write_all(const uint8_t* data, std::size_t n);
  // Gửi từng byte, byte i gửi lúc t0 + i*gap_s (chờ bận: tcdrain ở đây tốn ~8 ms/byte).
  bool write_paced(const uint8_t* data, std::size_t n, double gap_s);
  // Đọc đúng n byte, chờ tối đa timeout_s cho cả lần đọc. false nếu hết giờ / lỗi.
  bool read_exact(uint8_t* out, std::size_t n, double timeout_s);
  void flush_input();  // bỏ byte rác còn trong bộ đệm nhận

 private:
  int fd_ = -1;
};

}  // namespace drone
