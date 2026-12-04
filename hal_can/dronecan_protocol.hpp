#pragma once
// Phần DroneCAN (UAVCAN v0) mà Pi dùng để nói chuyện với ESC. Thuần: không gọi hệ điều hành.
//
// ID CAN 29 bit:
//   message: prio[28:24] dtid[23:8]  0[7]  src[6:0]
//   service: prio[28:24] dtid[23:16] req[15] dst[14:8] 1[7] src[6:0]
// Byte cuối mỗi khung (tail): start[7] end[6] toggle[5] transfer_id[4:0].
// Transfer nhiều khung: 2 byte đầu là CRC-16-CCITT (khởi tạo 0xFFFF) của chữ ký kiểu dữ liệu
// (8 byte little-endian) rồi tới payload.
// Bit trong payload xếp như libcanard: giá trị nhiều byte là little-endian, các bit lấp từ
// bit cao của mỗi byte xuống.

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

namespace drone::dronecan {

struct CanFrame {
  uint32_t id = 0;  // 29 bit, chưa có cờ EFF của SocketCAN
  uint8_t len = 0;
  std::array<uint8_t, 8> data{};
};

enum class Kind { Message, Request, Response };

struct Transfer {
  Kind kind = Kind::Message;
  uint16_t dtid = 0;
  uint8_t src = 0;   // 0 = nút ẩn danh (đang xin node ID động)
  uint8_t dst = 0;   // chỉ có nghĩa với service
  uint8_t priority = 16;
  uint8_t transfer_id = 0;  // 5 bit
  std::vector<uint8_t> payload;
};

// Kiểu dữ liệu dùng tới: DTID và chữ ký (lấy từ pydronecan 1.0.27, kiểm trong test).
struct DataType {
  uint16_t dtid;
  uint64_t signature;
};
constexpr DataType kNodeStatus{341, 0x0f0868d0c1a7c6f1ULL};
constexpr DataType kGetNodeInfo{1, 0xee468a8121c46a9eULL};
constexpr DataType kParamGetSet{11, 0xa7b622f939d1a4d5ULL};
constexpr DataType kEscStatus{1034, 0xa9af28aea2fbb254ULL};
// RawCommand 4 ESC = 4 × int14 = 7 byte, luôn vừa một khung nên không cần chữ ký.
// (Firmware ESC ghi chữ ký 0x217F5DE26874135A, khác DSDL 0x217f5c87d7ec951d; không ảnh hưởng.)
constexpr uint16_t kEscRawCommandDtid = 1030;
// Nút ẩn danh xin node ID gửi message này (DTID 1, ẩn danh nên chỉ thấy 2 bit thấp của DTID).
constexpr uint16_t kAllocationDtid = 1;

uint16_t crc16_add(uint16_t crc, const uint8_t* data, std::size_t n);
uint16_t transfer_crc(uint64_t signature, const std::vector<uint8_t>& payload);

// Chia transfer thành khung CAN. signature chỉ dùng khi payload > 7 byte.
std::vector<CanFrame> encode(const Transfer& t, uint64_t signature);

// Ghép khung thành transfer. Khung ẩn danh trả về ngay (một khung). Bỏ khung sai toggle/CRC.
class Reassembler {
 public:
  // signature_of(kind, dtid) → chữ ký; 0 = không biết kiểu này, bỏ transfer nhiều khung của nó.
  using SignatureFn = uint64_t (*)(Kind, uint16_t);
  explicit Reassembler(SignatureFn signature_of) : signature_of_(signature_of) {}
  std::optional<Transfer> push(const CanFrame& f);
  int dropped() const { return dropped_; }

 private:
  struct Partial {
    Transfer t;
    bool toggle = false;
    uint16_t crc = 0;
  };
  SignatureFn signature_of_;
  std::map<std::tuple<int, uint16_t, uint8_t, uint8_t>, Partial> partial_;
  int dropped_ = 0;
};
uint64_t known_signature(Kind kind, uint16_t dtid);  // các kiểu ở trên

// ---- Đọc / ghi bit theo kiểu libcanard ----
class BitWriter {
 public:
  void put(uint64_t value, int bits);
  const std::vector<uint8_t>& bytes() const { return buf_; }

 private:
  std::vector<uint8_t> buf_;
  std::size_t bit_ = 0;
};

class BitReader {
 public:
  explicit BitReader(const std::vector<uint8_t>& b) : buf_(b) {}
  uint64_t get(int bits);                 // ngoài cuối buffer thì đọc ra 0
  int64_t get_signed(int bits);
  std::size_t bits_left() const { return buf_.size() * 8 > bit_ ? buf_.size() * 8 - bit_ : 0; }

 private:
  const std::vector<uint8_t>& buf_;
  std::size_t bit_ = 0;
};

float half_to_float(uint16_t h);

// ---- Message ----
// cmd[i] cho ESC esc_index = i, kẹp vào int14 (-8192..8191). 0 = dừng.
std::vector<uint8_t> encode_raw_command(const std::array<int16_t, 4>& cmd);
// Lệnh quay thử một motor (esc_tool spin). Giới hạn cứng, không có cờ nào vượt qua.
constexpr int kSpinCmdMax = 1000;
constexpr double kSpinMaxSeconds = 5.0;
// Đo thật (Drone/test-log-6e.md hàng 18, 19, 25): khung chuẩn (encode_raw_command) với cmd 1768 cho
// 2976–2994 rpm trên cả 4 ESC, tức đúng rpm_to_raw_cmd(3000). Vậy firmware ESC giải mã RawCommand theo
// chuẩn DroneCAN; lần đọc source trước đây cho rằng nó đọc đảo byte (cmd 100 → 6400) KHÔNG đúng với thực tế.
// Hàm dưới đây vẫn mô hình hóa cách đọc đảo byte đó như một giả thiết thận trọng cho trần quay thử
// (kSpinCmdMax) — không còn phản ánh firmware thật, và không ảnh hưởng tới đường lệnh bay.
std::array<int, 4> decode_raw_command_esc_firmware(const std::vector<uint8_t>& payload);
// cmd chỉ ở vị trí esc_index, các vị trí khác 0. nullopt khi esc_index ngoài 0..3, cmd ngoài 1..kSpinCmdMax,
// hoặc khi cách giải mã của firmware hiện tại đọc khung đó ra giá trị > kSpinCmdMax / sai vị trí.
std::optional<std::array<int16_t, 4>> single_motor_command(int esc_index, int cmd);
// Tốc độ đặt ước lượng theo source firmware: cmd 1..8191 → 1000..10266 rpm, tuyến tính. Chưa đo.
double estimated_rpm(int cmd);
CanFrame raw_command_frame(const std::array<int16_t, 4>& cmd, uint8_t src, uint8_t transfer_id);
// uavcan.equipment.safety.ArmingStatus: 1 byte, một khung. ArduPilot gửi khi arm; bản firmware ESC cũ
// ép ga về 0 khi chưa nhận giá trị khác DISARMED (theo đọc source bản backup).
constexpr uint16_t kArmingStatusDtid = 1100;
constexpr uint8_t kArmingDisarmed = 0;
constexpr uint8_t kArmingFullyArmed = 255;
CanFrame arming_status_frame(uint8_t status, uint8_t src, uint8_t transfer_id);
// Đổi tốc độ ↔ cmd theo firmware ESC (esc.c:206-216, dronecan_core.c:203): cmd 1..8191 → 1000..10266 rpm.
// rpm ≤ 0 → 0 (dừng); rpm > 0 → clamp(round((rpm − 1000)·8191/9266), 1, 8191).
int rpm_to_raw_cmd(double rpm);
double raw_cmd_to_rpm(int cmd);
// Ga % ESC báo trong esc.Status cho cmd đó (dronecan.c:44-48, chia nguyên trên tick 170 MHz).
int expected_power_pct(int cmd);
// Khung RawCommand 4 × 0 (dừng mọi motor) từ nút src. Lệnh idle chỉ được gửi khung này.
CanFrame stop_command_frame(uint8_t src, uint8_t transfer_id);

struct NodeStatus {
  uint32_t uptime_s = 0;
  uint8_t health = 0;    // 0 OK, 1 WARNING, 2 ERROR, 3 CRITICAL
  uint8_t mode = 0;      // 0 OPERATIONAL, 1 INITIALIZATION, 2 MAINTENANCE, 3 SOFTWARE_UPDATE, 7 OFFLINE
  uint8_t sub_mode = 0;
  uint16_t vendor = 0;
};
std::vector<uint8_t> encode_node_status(const NodeStatus& s);
std::optional<NodeStatus> decode_node_status(const std::vector<uint8_t>& p);
const char* health_name(uint8_t h);
const char* mode_name(uint8_t m);

struct EscStatus {
  uint32_t error_count = 0;
  float voltage = 0;      // V
  float current = 0;      // A
  float temperature = 0;  // K
  int32_t rpm = 0;
  uint8_t power_rating_pct = 0;
  uint8_t esc_index = 0;
};
std::optional<EscStatus> decode_esc_status(const std::vector<uint8_t>& p);

struct NodeInfo {
  NodeStatus status;
  uint8_t sw_major = 0, sw_minor = 0;
  uint32_t vcs_commit = 0;
  uint8_t hw_major = 0, hw_minor = 0;
  std::array<uint8_t, 16> unique_id{};
  std::string name;
};
std::optional<NodeInfo> decode_node_info(const std::vector<uint8_t>& p);

// uavcan.protocol.param.Value / NumericValue. Chỉ giữ các loại ESC dùng.
struct ParamValue {
  enum class Tag { Empty, Integer, Real, Boolean, String } tag = Tag::Empty;
  int64_t i = 0;
  float f = 0;
  bool b = false;
  std::string s;
};
std::string to_string(const ParamValue& v);

// Request GetSet: name rỗng → tìm theo index. value Empty → chỉ đọc.
std::vector<uint8_t> encode_getset_request(uint16_t index, const ParamValue& value, const std::string& name);
struct GetSetResponse {
  ParamValue value, default_value, max_value, min_value;
  std::string name;  // rỗng = không có param ở index / tên này
};
// Standard: theo DSDL (void5 value void5 default void6 max void6 min name).
// EscFirmware: firmware ESC hiện tại tự mã hóa khác DSDL: value, default, min, max liền nhau,
// mỗi cái tag 3 bit + nội dung, không bit đệm. Không có param thì cả 4 Empty và không tên.
enum class GetSetLayout { Standard, EscFirmware };
std::optional<GetSetResponse> decode_getset_response(const std::vector<uint8_t>& p, GetSetLayout layout);

}  // namespace drone::dronecan
