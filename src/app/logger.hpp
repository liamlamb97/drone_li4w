#pragma once
// Ghi log mà không làm chậm vòng điều khiển: ring buffer 1 người ghi
// (control thread) / 1 người đọc (log thread), không khoá. Đầy thì bỏ bản ghi
// và đếm số bản bị bỏ.

#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

#include "core/flight_loop.hpp"

namespace drone {

struct LogRow {
  CycleRecord c;
  Truth truth;
};

class Logger {
 public:
  explicit Logger(const std::string& path);  // ném std::runtime_error nếu không mở được
  ~Logger();
  Logger(const Logger&) = delete;
  Logger& operator=(const Logger&) = delete;

  bool push(const LogRow& row);  // không chặn; false nếu đầy
  uint64_t dropped() const { return dropped_.load(); }

  static const char* header();

 private:
  void run();
  static void write_row(std::FILE* f, const LogRow& r);

  static constexpr std::size_t kCapacity = 4096;
  std::array<LogRow, kCapacity> buf_;
  std::atomic<std::size_t> head_{0};  // control thread ghi
  std::atomic<std::size_t> tail_{0};  // log thread ghi
  std::atomic<bool> stop_{false};
  std::atomic<uint64_t> dropped_{0};
  std::FILE* file_ = nullptr;
  std::thread thread_;
};

}  // namespace drone
