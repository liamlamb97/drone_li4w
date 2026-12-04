// AT1 lớp 2: drone_pi không có hal_can/ trong include path, nên không dựng được khung CAN ngoài cổng.
// Biên dịch với include path của drone_pi (chỉ src/): PHẢI lỗi "No such file".
// Với -DCONTROL=1 thêm -I<gốc repo> (nơi hal_can/ ở): PHẢI biên dịch được (lỗi là do đường include).
#include "hal_can/dronecan_protocol.hpp"

int main() {
  const auto f = drone::dronecan::stop_command_frame(1, 0);
  return f.len == 7 ? 0 : 1;
}
