#pragma once
// Giao thức UART của BNO055 (datasheet mục 4.7) và đổi dữ liệu thô sang SI/FRD.
// Thuần: không gọi hệ điều hành, test được trên laptop.
//
//   ghi: AA 00 reg len data...  → EE 01 (thành công) | EE <mã lỗi>
//   đọc: AA 01 reg len          → BB len data...     | EE <mã lỗi>

#include <array>
#include <cstdint>
#include <optional>

#include "core/types.hpp"

namespace drone::bno055 {

constexpr uint8_t kStart = 0xAA;
constexpr uint8_t kOpWrite = 0x00;
constexpr uint8_t kOpRead = 0x01;
constexpr uint8_t kReadOk = 0xBB;
constexpr uint8_t kStatus = 0xEE;
constexpr uint8_t kWriteSuccess = 0x01;
constexpr uint8_t kChipId = 0xA0;

// Thanh ghi trang 0.
constexpr uint8_t kRegChipId = 0x00;
constexpr uint8_t kRegPageId = 0x07;
constexpr uint8_t kRegAccData = 0x08;  // acc(6) mag(6) gyr(6): đọc 18 byte một lần
constexpr uint8_t kRegUnitSel = 0x3B;
constexpr uint8_t kRegOprMode = 0x3D;
constexpr uint8_t kRegPwrMode = 0x3E;
// Thanh ghi trang 1 (chỉ có tác dụng ở chế độ không fusion).
constexpr uint8_t kRegAccConfig = 0x08;
constexpr uint8_t kRegGyrConfig0 = 0x0A;
constexpr uint8_t kRegGyrConfig1 = 0x0B;

constexpr uint8_t kModeConfig = 0x00;
constexpr uint8_t kModeAmg = 0x07;
constexpr uint8_t kUnitsSi = 0x02;     // acc m/s², gyro rad/s
// Acc: normal, băng thông 125 Hz, dải 16 g (khớp accel_max_m_s2).
constexpr uint8_t kAccConfig = 0b000'100'11;
// Gyro: băng thông 47 Hz (ODR 400 Hz, chống alias khi lấy mẫu 200 Hz), dải 2000 °/s.
constexpr uint8_t kGyrConfig0 = 0b00'011'000;

constexpr int kSampleBytes = 18;
constexpr double kAccLsbPerMs2 = 100.0;
constexpr double kGyrLsbPerRads = 900.0;

std::array<uint8_t, 4> read_request(uint8_t reg, uint8_t len);
std::array<uint8_t, 5> write_request(uint8_t reg, uint8_t value);

// Trục FRD i lấy từ trục chip |map[i]|-1, nhân dấu của map[i].
using AxisMap = std::array<int, 3>;
// Hợp lệ khi là hoán vị có dấu của {1, 2, 3}.
bool valid_axis_map(const AxisMap& m);

// 18 byte từ kRegAccData → mẫu FRD. Phần mag bị bỏ.
ImuSample to_sample(const std::array<uint8_t, kSampleBytes>& raw, const AxisMap& map, double t);

}  // namespace drone::bno055
