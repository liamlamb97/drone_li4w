// esc_tool: làm quen từng ESC DroneCAN qua can0, trước khi lắp cả 4 lên bus.
//
//   esc_tool scan  [--seconds 3]                     chỉ nghe: node nào đang có, NodeStatus, esc.Status
//   esc_tool info  [--node N]                        hỏi GetNodeInfo + đọc mọi param (không ghi gì)
//   esc_tool setid --node-id M --esc-index K [--node N] [--yes]
//                                                    ghi node ID và esc_index vào flash của ESC
//   esc_tool spin  --esc-index K --cmd C [--seconds 4]
//                                                    quay thử MỘT motor (cmd ≤ 1000, ≤ 5 s) để xem chiều quay
//                  [--test-no-arming-status]          chỉ để test: không gửi ArmingStatus
//                  [--test-cut-all-after S]           test timeout: sau S s quay, Pi im hoàn toàn; đo lúc dừng
//                  [--test-cut-arming-after S]        test ArmingStatus hết hạn: sau S s ngừng ArmingStatus
//   esc_tool setid ... [--can-term 0|1]              ghi thêm điện trở 120 Ω (firmware có tham số can_term)
//   esc_tool joy   [--js /dev/input/js0] [--max-rpm 3000] [--seconds 600] [--dry-run] [--log-dir logs]
//                                                    thử từng motor bằng tay cầm: mũi tên ↑↓←→ chọn M1..M4, giữ L2+R2 1 s
//                                                    = ARM, cần trái nửa trên = ga, kéo xuống đáy = DISARM, L1 = KILL
//   esc_tool idle  [--seconds 600]                   gửi RawCommand 4 × 0 ở 50 Hz: ESC thấy có tín hiệu
//                                                    (hết báo mất tín hiệu) nhưng motor dừng
// Chung: --iface can0, --local-node 126 (node ID của Pi).
//
// Lệnh ga khác 0 chỉ có ở spin, dựng bằng single_motor_command() (giới hạn cứng trong
// dronecan_protocol.hpp). Mọi đường dừng của spin đều GỬI 0 chứ không im lặng: firmware hiện tại
// mất lệnh vẫn giữ ga cũ thêm ~2 s. setid và spin chỉ chạy khi trên bus có đúng một ESC.
// Firmware ESC hiện tại (đồng nghiệp, 2026-11-27): param lưu flash tự động sau khi ghi,
// node ID mới có hiệu lực sau khi tắt/bật nguồn, không có RestartNode/ExecuteOpcode.

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <linux/can/error.h>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "app/joy_motor_test.hpp"
#include "core/params.hpp"
#include "hal/linux/dronecan_protocol.hpp"
#include "hal/linux/joystick.hpp"
#include "hal/linux/socketcan.hpp"

using namespace drone;
using namespace drone::dronecan;

namespace {

// Node ID ESC dùng khi xin node ID động thất bại (Inc/dronecan.h:20 của firmware đồng nghiệp).
constexpr int kFirmwareFallbackNode = 65;

struct Args {
  std::string cmd;
  std::string iface = "can0";
  std::string js = "/dev/input/js0";
  double max_rpm = 3000;
  int local_node = 126;
  double seconds = 3.0;
  bool seconds_set = false;
  int node = -1;       // -1: tự tìm (phải có đúng một ESC)
  int new_node = -1;
  int esc_index = -1;
  int spin_cmd = -1;  // spin bắt buộc ghi --cmd
  bool yes = false;
  bool no_arming = false;
  double cut_all_after = -1;     // spin test: sau S giây quay, ngừng gửi MỌI THỨ (giả Pi chết), đo lúc motor dừng
  double cut_arming_after = -1;  // spin test: sau S giây quay, ngừng ArmingStatus (vẫn gửi ga), đo lúc dừng
  int can_term = -1;             // setid: ghi thêm tham số can_term (0/1) nếu ≥ 0
  bool dry_run = false;
  std::string log_dir = "logs";  // joy: mỗi lần chạy một file CSV    // joy: chỉ đọc tay cầm, không mở CAN, không gửi gì  // chỉ để test: spin không gửi ArmingStatus (ESC đúng phải KHÔNG quay)
};

[[noreturn]] void usage(const std::string& msg) {
  std::cerr << "esc_tool: " << msg << "\n\n"
            << "  esc_tool scan  [--seconds 3]\n"
            << "  esc_tool info  [--node N]\n"
            << "  esc_tool setid --node-id M --esc-index K [--node N] [--yes]\n"
            << "  esc_tool spin  --esc-index K --cmd C [--seconds 4]\n"
            << "  esc_tool joy   [--js /dev/input/js0] [--max-rpm 3000] [--seconds 600] [--dry-run] [--log-dir logs]\n"
            << "  esc_tool idle  [--seconds 600]\n"
            << "  chung: --iface can0 --local-node 126\n";
  std::exit(2);
}

int to_int(const std::string& s, const std::string& k) {
  try {
    std::size_t pos = 0;
    const int v = std::stoi(s, &pos);
    if (pos == s.size()) return v;
  } catch (...) {
  }
  usage("giá trị không hợp lệ cho " + k + ": " + s);
}

Args parse(int argc, char** argv) {
  if (argc < 2) usage("thiếu lệnh");
  Args a;
  a.cmd = argv[1];
  if (a.cmd != "scan" && a.cmd != "info" && a.cmd != "setid" && a.cmd != "idle" && a.cmd != "spin" &&
      a.cmd != "joy") usage("không hiểu lệnh: " + a.cmd);
  for (int i = 2; i < argc; ++i) {
    const std::string k = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) usage("thiếu giá trị cho " + k);
      return argv[++i];
    };
    if (k == "--iface") a.iface = val();
    else if (k == "--local-node") a.local_node = to_int(val(), k);
    else if (k == "--seconds") {
      a.seconds = std::stod(val());
      a.seconds_set = true;
    }
    else if (k == "--node") a.node = to_int(val(), k);
    else if (k == "--node-id") a.new_node = to_int(val(), k);
    else if (k == "--esc-index") a.esc_index = to_int(val(), k);
    else if (k == "--yes") a.yes = true;
    else if (k == "--test-no-arming-status") a.no_arming = true;
    else if (k == "--test-cut-all-after") a.cut_all_after = std::stod(val());
    else if (k == "--test-cut-arming-after") a.cut_arming_after = std::stod(val());
    else if (k == "--can-term") a.can_term = to_int(val(), k);
    else if (k == "--cmd") a.spin_cmd = to_int(val(), k);
    else if (k == "--js") a.js = val();
    else if (k == "--dry-run") a.dry_run = true;
    else if (k == "--log-dir") a.log_dir = val();
    else if (k == "--max-rpm") a.max_rpm = std::stod(val());
    else usage("không hiểu tham số: " + k);
  }
  if (a.local_node < 1 || a.local_node > 127) usage("--local-node phải trong 1..127");
  if (a.cmd == "setid") {
    // Firmware ghép tên "org.ardupilot.esc_" + 2 chữ số, node ID >= 100 cho tên sai.
    if (a.new_node < 1 || a.new_node > 99) usage("--node-id phải trong 1..99");
    if (a.new_node == a.local_node) usage("--node-id trùng node ID của Pi");
    if (a.esc_index < 0 || a.esc_index > 3) usage("--esc-index phải trong 0..3 (thứ tự motor trong mixer)");
    if (a.can_term < -1 || a.can_term > 1) usage("--can-term phải là 0 hoặc 1");
  }
  if (a.cmd == "spin") {
    if (a.cut_all_after >= 0 && a.cut_arming_after >= 0) usage("chỉ dùng một trong --test-cut-all-after / --test-cut-arming-after");
    const double cut = std::max(a.cut_all_after, a.cut_arming_after);
    if (cut >= 0 && a.no_arming) usage("--test-cut-* không dùng chung với --test-no-arming-status");
    if (cut >= 0 && (cut < 2.5 || cut >= (a.seconds_set ? a.seconds : 4.0)))
      usage("--test-cut-*-after phải ≥ 2.5 s (qua pha khởi động) và < --seconds");
    if (a.esc_index < 0 || a.esc_index > 3) usage("--esc-index phải trong 0..3 (M1..M4 = 0..3)");
    if (!single_motor_command(a.esc_index, a.spin_cmd))
      usage("--cmd phải trong 1.." + std::to_string(kSpinCmdMax) +
            " VÀ an toàn với cách firmware hiện tại giải mã sai RawCommand\n"
            "  (ví dụ cmd 100 bị đọc thành ~78 % ga). Dùng được: 1..15, 256..271, 512..527, 768..783 và vài giá trị\n"
            "  mà firmware đọc ra âm (→ 0). Xem decode_raw_command_esc_firmware().");
    // Rev-up của firmware mất ~1.8 s (mọi cmd), nên mặc định 4 s để thấy cả lúc chạy kín vòng.
    if (!a.seconds_set) a.seconds = 4.0;
    if (a.seconds <= 0 || a.seconds > kSpinMaxSeconds) usage("--seconds phải trong (0, 5]");
  }
  return a;
}

double now_s() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// ---- nghe bus ----

struct NodeSeen {
  std::optional<NodeStatus> status;
  std::optional<EscStatus> esc;
  int esc_count = 0;
  int status_count = 0;
};

struct BusReport {
  std::map<int, NodeSeen> nodes;
  int anonymous = 0;     // khung của nút đang xin node ID động
  int other = 0;         // transfer khác
  int error_frames = 0;
  uint32_t error_classes = 0;
  int dropped = 0;
};

BusReport listen(SocketCan& can, double seconds) {
  BusReport rep;
  Reassembler re(known_signature);
  const double end = now_s() + seconds;
  for (double left; (left = end - now_s()) > 0;) {
    const auto rx = can.recv(left);
    if (!rx) break;
    if (rx->error) {
      ++rep.error_frames;
      rep.error_classes |= rx->error_class;
      continue;
    }
    const auto t = re.push(rx->frame);
    if (!t) continue;
    if (t->src == 0) {
      ++rep.anonymous;
      continue;
    }
    if (t->kind != Kind::Message) {
      ++rep.other;
      continue;
    }
    NodeSeen& n = rep.nodes[t->src];
    if (t->dtid == kNodeStatus.dtid) {
      n.status = decode_node_status(t->payload);
      ++n.status_count;
    } else if (t->dtid == kEscStatus.dtid) {
      n.esc = decode_esc_status(t->payload);
      ++n.esc_count;
    } else {
      ++rep.other;
    }
  }
  rep.dropped = re.dropped();
  return rep;
}

void print_errors(const BusReport& r) {
  if (r.error_frames == 0) return;
  std::printf("\n! %d khung lỗi từ driver CAN:", r.error_frames);
  if (r.error_classes & CAN_ERR_ACK) std::printf(" ACK");
  if (r.error_classes & CAN_ERR_PROT) std::printf(" PROT");
  if (r.error_classes & CAN_ERR_CRTL) std::printf(" CRTL");
  if (r.error_classes & CAN_ERR_BUSOFF) std::printf(" BUS-OFF");
  if (r.error_classes & CAN_ERR_BUSERROR) std::printf(" BUSERROR");
  std::printf("\n");
  if (r.error_classes & (CAN_ERR_PROT | CAN_ERR_BUSERROR))
    std::printf("  Lỗi giao thức: thường do bitrate can0 khác ESC (firmware hiện tại 1 Mbit/s),\n"
                "  sai CANH/CANL, hoặc thiếu / thừa điện trở 120 Ω.\n");
  if (r.error_classes & CAN_ERR_ACK)
    std::printf("  Không ai ACK: ESC chưa cấp nguồn, chưa nối dây, hoặc sai bitrate.\n");
  if (r.error_classes & CAN_ERR_CRTL)
    std::printf("  Lỗi bộ điều khiển (thường là tràn bộ đệm nhận MCP2515): khung đến dồn dập nhanh hơn\n"
                "  Pi đọc qua SPI, nên bị mất khung.\n");
  if (r.error_classes & CAN_ERR_BUSOFF)
    std::printf("  BUS-OFF: can0 đã tự ngắt. Cần sudo ip link set can0 down/up (người dùng tự chạy).\n");
}

void print_report(const BusReport& r, double seconds) {
  if (r.nodes.empty()) {
    std::printf("Không thấy node nào trong %.1f s.\n", seconds);
  } else {
    std::printf("%-5s %-10s %-15s %-7s %-9s %-4s %-8s %-8s %-8s %-6s %-5s\n", "node", "health", "mode", "uptime",
                "esc_index", "lỗi", "V", "°C", "rpm", "ga%", "Hz");
    for (const auto& [id, n] : r.nodes) {
      std::printf("%-5d ", id);
      if (n.status)
        std::printf("%-10s %-15s %-7u ", health_name(n.status->health), mode_name(n.status->mode), n.status->uptime_s);
      else
        std::printf("%-10s %-15s %-7s ", "-", "-", "-");
      if (n.esc)
        // error_count của firmware hiện tại là mã lỗi LED 0..7, không phải số đếm.
        std::printf("%-9d %-4u %-8.1f %-8.1f %-8d %-6d %-5.0f\n", n.esc->esc_index, n.esc->error_count, n.esc->voltage,
                    n.esc->temperature - 273.15f, n.esc->rpm, n.esc->power_rating_pct, n.esc_count / seconds);
      else
        std::printf("%-9s\n", "-");
    }
  }
  std::set<int> idx;
  for (const auto& [id, n] : r.nodes) {
    if (id == kFirmwareFallbackNode)
      std::printf("! node %d: cũng là ID tạm firmware dùng khi xin node ID động thất bại. Không phân biệt được\n"
                  "  ESC đã lưu 65 hay chưa có ID; nên đặt ID khác bằng setid.\n", id);
    if (n.esc && !idx.insert(n.esc->esc_index).second)
      std::printf("! esc_index %d bị trùng: nhiều ESC sẽ nhận cùng một lệnh ga.\n", n.esc->esc_index);
  }
  if (r.anonymous)
    std::printf("! %d khung ẩn danh: có ESC đang xin node ID động (3 s đầu sau khi bật nguồn).\n", r.anonymous);
  if (r.dropped) std::printf("  (%d khung bị bỏ: sai CRC / toggle / kiểu không biết)\n", r.dropped);
  print_errors(r);
}

// ---- gọi dịch vụ ----

class Client {
 public:
  Client(SocketCan& can, int local) : can_(can), local_(static_cast<uint8_t>(local)) {}

  // Gửi request, chờ response đúng node / kiểu / transfer ID. Thử 3 lần, mỗi lần 0.5 s.
  std::optional<std::vector<uint8_t>> call(int node, const DataType& type, const std::vector<uint8_t>& payload) {
    for (int attempt = 0; attempt < 3; ++attempt) {
      Transfer t;
      t.kind = Kind::Request;
      t.dtid = type.dtid;
      t.src = local_;
      t.dst = static_cast<uint8_t>(node);
      t.priority = 16;
      t.transfer_id = tid_;
      t.payload = payload;
      tid_ = static_cast<uint8_t>((tid_ + 1) & 0x1F);
      for (const auto& f : encode(t, type.signature))
        if (!can_.send(f)) {
          std::fprintf(stderr, "gửi khung CAN thất bại (can0 có UP không?)\n");
          return std::nullopt;
        }
      const double end = now_s() + 0.5;
      for (double left; (left = end - now_s()) > 0;) {
        const auto rx = can_.recv(left);
        if (!rx) break;
        if (rx->error) continue;
        const auto r = re_.push(rx->frame);
        if (r && r->kind == Kind::Response && r->dtid == type.dtid && r->src == node && r->dst == local_ &&
            r->transfer_id == t.transfer_id)
          return r->payload;
      }
    }
    return std::nullopt;
  }

  // Firmware ESC hiện tại trả GetSet khác DSDL; thử bố cục của nó trước rồi tới chuẩn.
  std::optional<GetSetResponse> getset(int node, uint16_t index, const ParamValue& v, const std::string& name) {
    const auto p = call(node, kParamGetSet, encode_getset_request(index, v, name));
    if (!p) return std::nullopt;
    for (GetSetLayout l : {GetSetLayout::EscFirmware, GetSetLayout::Standard}) {
      auto g = decode_getset_response(*p, l);
      if (g && (g->name.empty() || g->value.tag != ParamValue::Tag::Empty)) return g;
    }
    std::fprintf(stderr, "không giải mã được response GetSet (%zu byte)\n", p->size());
    return std::nullopt;
  }

 private:
  SocketCan& can_;
  uint8_t local_;
  uint8_t tid_ = 0;
  Reassembler re_{known_signature};
};

// Tìm ESC cần làm việc: --node nếu có, không thì phải thấy đúng một node trên bus.
int pick_node(SocketCan& can, const Args& a) {
  if (a.node >= 0) return a.node;
  std::printf("Nghe 2 s để tìm ESC...\n");
  const BusReport r = listen(can, 2.0);
  if (r.nodes.size() == 1) return r.nodes.begin()->first;
  print_report(r, 2.0);
  if (r.nodes.empty()) {
    std::printf("Không thấy ESC. ");
    if (r.anonymous) std::printf("ESC còn đang xin node ID, chờ thêm vài giây rồi chạy lại.\n");
    else std::printf("Kiểm nguồn ESC, dây CAN và bitrate (esc_tool scan).\n");
  } else {
    std::printf("Thấy %zu node. Chỉ cắm một ESC, hoặc chỉ rõ --node N.\n", r.nodes.size());
  }
  std::exit(1);
}

std::map<std::string, GetSetResponse> read_params(Client& c, int node) {
  std::map<std::string, GetSetResponse> out;
  for (uint16_t i = 0; i < 32; ++i) {
    const auto g = c.getset(node, i, ParamValue{}, "");
    if (!g) {
      std::printf("  param %u: không có trả lời\n", i);
      break;
    }
    if (g->name.empty()) break;
    // Tham số lỗi (địa chỉ lệnh, thanh ghi fault) in thêm dạng hex để tra trong firmware.
    const bool hex = g->value.tag == ParamValue::Tag::Integer &&
                     (g->name.find("pc") != std::string::npos || g->name.find("cfsr") != std::string::npos ||
                      g->name.find("hfsr") != std::string::npos || g->name.find("addr") != std::string::npos);
    if (hex) std::printf("  [%u] %-16s = 0x%08llx\n", i, g->name.c_str(), static_cast<unsigned long long>(g->value.i));
    else
    std::printf("  [%u] %-16s = %-6s (mặc định %s, %s..%s)\n", i, g->name.c_str(), to_string(g->value).c_str(),
                to_string(g->default_value).c_str(), to_string(g->min_value).c_str(), to_string(g->max_value).c_str());
    out[g->name] = *g;
  }
  return out;
}

int cmd_info(SocketCan& can, const Args& a) {
  const int node = pick_node(can, a);
  Client c(can, a.local_node);
  std::printf("Node %d:\n", node);
  const auto p = c.call(node, kGetNodeInfo, {});
  if (!p) {
    std::printf("  GetNodeInfo: không có trả lời\n");
  } else if (const auto n = decode_node_info(*p)) {
    std::printf("  tên        %s\n  phần mềm   %u.%u vcs %08x\n  phần cứng  %u.%u\n  UID        ", n->name.c_str(),
                n->sw_major, n->sw_minor, n->vcs_commit, n->hw_major, n->hw_minor);
    for (uint8_t b : n->unique_id) std::printf("%02x", b);
    std::printf("\n  trạng thái %s, %s, chạy %u s\n", health_name(n->status.health), mode_name(n->status.mode),
                n->status.uptime_s);
  } else {
    std::printf("  GetNodeInfo: không giải mã được (%zu byte)\n", p->size());
  }
  std::printf("  Param:\n");
  read_params(c, node);
  return 0;
}

bool write_param(Client& c, int node, const std::string& name, int64_t v) {
  ParamValue pv;
  pv.tag = ParamValue::Tag::Integer;
  pv.i = v;
  const auto g = c.getset(node, 0, pv, name);
  if (!g || g->name != name || g->value.tag != ParamValue::Tag::Integer || g->value.i != v) {
    std::printf("  GHI %s = %lld THẤT BẠI", name.c_str(), static_cast<long long>(v));
    if (g) std::printf(" (ESC trả %s = %s)", g->name.c_str(), to_string(g->value).c_str());
    std::printf("\n");
    return false;
  }
  std::printf("  %s = %lld (ESC xác nhận)\n", name.c_str(), static_cast<long long>(v));
  return true;
}

int cmd_setid(SocketCan& can, const Args& a) {
  // Luôn nghe trước: setid chỉ an toàn khi trên bus có đúng một ESC, kể cả khi đã ghi --node.
  std::printf("Nghe 2 s để chắc trên bus chỉ có một ESC...\n");
  const BusReport r = listen(can, 2.0);
  if (r.nodes.size() != 1 || r.anonymous) {
    print_report(r, 2.0);
    std::printf("Từ chối: setid cần đúng một ESC trên bus.\n");
    return 1;
  }
  const int node = r.nodes.begin()->first;
  if (a.node >= 0 && a.node != node) {
    std::printf("Từ chối: --node %d nhưng ESC trên bus là node %d.\n", a.node, node);
    return 1;
  }
  Client c(can, a.local_node);
  std::printf("ESC node %d, param hiện tại:\n", node);
  const auto params = read_params(c, node);
  if (!params.count("uavcan.node_id") || !params.count("esc_index")) {
    std::printf("Từ chối: ESC không có đủ param uavcan.node_id và esc_index.\n");
    return 1;
  }
  std::printf("\nSẽ ghi vào flash ESC node %d: esc_index = %d, uavcan.node_id = %d%s.\n", node, a.esc_index, a.new_node,
              a.can_term < 0 ? "" : (a.can_term ? ", can_term = 1 (BẬT 120 Ω)" : ", can_term = 0 (tắt 120 Ω)"));
  if (!a.yes) {
    std::printf("Gõ 'ghi' rồi Enter để tiếp tục: ");
    std::string line;
    std::getline(std::cin, line);
    if (line != "ghi") {
      std::printf("Đã hủy, không ghi gì.\n");
      return 1;
    }
  }
  // esc_index trước: node_id chỉ đổi sau khi tắt/bật nguồn nên vẫn nói chuyện được với node cũ.
  if (a.can_term >= 0 && !params.count("can_term")) {
    std::printf("Từ chối: firmware ESC này không có tham số can_term.\n");
    return 1;
  }
  const bool ok = write_param(c, node, "esc_index", a.esc_index) &&
                  (a.can_term < 0 || write_param(c, node, "can_term", a.can_term)) &&
                  write_param(c, node, "uavcan.node_id", a.new_node);
  if (!ok) return 1;
  std::printf("\nXong. Firmware tự lưu flash trong khoảng 20 ms. Node ID mới có hiệu lực sau khi\n"
              "TẮT NGUỒN ESC RỒI BẬT LẠI. Sau đó chạy: esc_tool scan  (phải thấy node %d, esc_index %d)\n",
              a.new_node, a.esc_index);
  return 0;
}

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

// Gửi RawCommand 4 × 0 ở 50 Hz, in trạng thái mỗi giây. Dừng gửi ngay khi có ESC báo rpm > 0.
int cmd_idle(SocketCan& can, const Args& a) {
  const double seconds = a.seconds_set ? a.seconds : 600.0;
  constexpr double kPeriod = 0.02;
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::printf("Gửi RawCommand 4 × 0 (motor dừng) ở 50 Hz trên %s, tối đa %.0f s. Ctrl+C để dừng.\n"
              "Dừng gửi thì khoảng 1 s sau ESC báo mất tín hiệu lại (đúng thiết kế).\n",
              a.iface.c_str(), seconds);
  Reassembler re(known_signature);
  std::map<int, NodeSeen> nodes;
  int sent = 0, failed = 0;
  uint8_t tid = 0, arm_tid = 0;
  const double t0 = now_s();
  double next_send = t0, next_print = t0 + 1.0, next_arm = t0;
  int rc = 0;
  while (!g_stop && now_s() - t0 < seconds) {
    double t = now_s();
    if (t >= next_send) {
      if (can.send(stop_command_frame(static_cast<uint8_t>(a.local_node), tid))) ++sent;
      else ++failed;
      tid = static_cast<uint8_t>((tid + 1) & 0x1F);
      next_send += kPeriod;
      if (next_send < t) next_send = t + kPeriod;
    }
    if (t >= next_arm) {  // idle luôn báo DISARMED
      can.send(arming_status_frame(kArmingDisarmed, static_cast<uint8_t>(a.local_node), arm_tid));
      arm_tid = static_cast<uint8_t>((arm_tid + 1) & 0x1F);
      next_arm = t + 0.1;
    }
    const auto rx = can.recv(std::max(0.0, next_send - now_s()));
    if (rx && !rx->error) {
      if (const auto tr = re.push(rx->frame); tr && tr->kind == Kind::Message && tr->src != 0 &&
                                                tr->src != a.local_node) {
        NodeSeen& n = nodes[tr->src];
        if (tr->dtid == kNodeStatus.dtid) n.status = decode_node_status(tr->payload);
        if (tr->dtid == kEscStatus.dtid) {
          n.esc = decode_esc_status(tr->payload);
          if (n.esc && n.esc->rpm != 0) {
            std::printf("\n! node %d báo rpm = %d trong khi lệnh là 0. DỪNG GỬI.\n", tr->src, n.esc->rpm);
            rc = 3;
            break;
          }
        }
      }
    }
    t = now_s();
    if (t >= next_print) {
      next_print += 1.0;
      std::printf("[%4.0f s] gửi %d khung (lỗi gửi %d) |", t - t0, sent, failed);
      if (nodes.empty()) std::printf(" chưa thấy ESC");
      for (const auto& [id, n] : nodes) {
        std::printf(" node %d:", id);
        if (n.status) std::printf(" %s", health_name(n.status->health));
        if (n.esc) std::printf(" idx %d lỗi %u rpm %d %.0fV", n.esc->esc_index, n.esc->error_count, n.esc->rpm,
                               n.esc->voltage);
        std::printf(" |");
      }
      std::printf("\n");
      std::fflush(stdout);
    }
  }
  std::printf("Đã dừng gửi: %d khung RawCommand 4 × 0, %d lần gửi lỗi.\n", sent, failed);
  if (failed && !sent) std::printf("  Không gửi được khung nào: can0 có UP không, có ESC nào ACK không?\n");
  return rc;
}

// Quay thử một motor: 1 s gửi 0 → T s gửi cmd cho đúng esc_index → 3 s gửi 0.
// Mọi đường dừng sớm nhảy sang pha gửi 0, không bao giờ im lặng giữa chừng.
int cmd_spin(SocketCan& can, const Args& a) {
  constexpr double kPeriod = 0.02, kPrelude = 1.0, kStopPhase = 3.0, kStatusTimeout = 0.4;
  // Firmware (drive_parameters.h:146-184): rev-up mở vòng 1.8 s lên ~4106 rpm, dòng tới 13 A, MỌI cmd.
  constexpr double kRevupSeconds = 2.5, kRevupRpm = 4106, kNoStartSeconds = 3.0;
  constexpr int kSpunRpm = 300;
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGHUP, on_signal);  // ssh đứt: vẫn đi qua pha gửi 0

  std::printf("Nghe 2 s để kiểm ESC...\n");
  const BusReport r = listen(can, 2.0);
  if (r.nodes.size() != 1 || r.anonymous) {
    print_report(r, 2.0);
    std::printf("Từ chối: spin cần đúng một ESC trên bus.\n");
    return 1;
  }
  const int node = r.nodes.begin()->first;
  const NodeSeen& seen = r.nodes.begin()->second;
  if (!seen.esc) {
    std::printf("Từ chối: node %d không gửi esc.Status.\n", node);
    return 1;
  }
  if (seen.esc->esc_index != a.esc_index) {
    std::printf("Từ chối: ESC trên bus là node %d với esc_index %d, không phải %d.\n", node, seen.esc->esc_index,
                a.esc_index);
    return 1;
  }
  if (seen.esc->voltage < 9.0f) {
    std::printf("Từ chối: ESC báo %.0f V. Cần pin / nguồn DC ≥ 9 V (chỉ USB thì motor không quay).\n",
                seen.esc->voltage);
    return 1;
  }
  if (seen.esc->rpm != 0) {
    std::printf("Từ chối: motor đang báo rpm %d trước khi gửi lệnh.\n", seen.esc->rpm);
    return 1;
  }

  const std::array<int16_t, 4> spin = *single_motor_command(a.esc_index, a.spin_cmd);
  const double expect = estimated_rpm(a.spin_cmd);
  std::printf("\nSẽ quay M%d (node %d, esc_index %d): cmd %d ≈ %.0f rpm (ước lượng theo source), trong %.1f s.\n"
              "Lúc khởi động firmware tự đẩy motor lên ~4100 rpm, dòng tới 13 A trong ~1.8 s rồi mới về tốc độ đặt.\n"
              "Kiểm lại: ĐÃ THÁO CÁNH, khung được giữ chắc, tay tránh xa motor.\n"
              "Firmware không có bảo vệ quá dòng phần cứng: nên dùng nguồn DC có giới hạn dòng.\n"
              "%s"
              "Gõ 'quay' rồi Enter để chạy: ",
              a.esc_index + 1, node, a.esc_index, a.spin_cmd, expect, a.seconds,
              a.no_arming ? "TEST: KHÔNG gửi ArmingStatus. ESC đúng thiết kế phải KHÔNG quay.\n" : "");
  std::string line;
  std::getline(std::cin, line);
  if (line != "quay") {
    std::printf("Đã hủy, không gửi gì.\n");
    return 1;
  }

  enum class Phase { Prelude, Run, Cut, Stop };
  auto phase_name = [](Phase p) {
    return p == Phase::Prelude ? "chờ" : p == Phase::Run ? "QUAY" : p == Phase::Cut ? "CẮT" : "dừng";
  };
  // Test cắt (--test-cut-*): pha CẮT kéo dài tới khi ESC báo rpm 0, tối đa kCutMax giây, rồi về pha dừng (gửi 0).
  constexpr double kCutMax = 3.0;
  const bool cut_all = a.cut_all_after >= 0, cut_arming = a.cut_arming_after >= 0;
  const double cut_after = cut_all ? a.cut_all_after : a.cut_arming_after;
  double cut_t = -1, cut_stop_t = -1, cut_pct0_t = -1;  // pct0: ESC báo ga 0 % (đã bỏ lệnh ga)
  Reassembler re(known_signature);
  Phase phase = Phase::Prelude;
  const double t0 = now_s();
  double phase_start = t0, next_send = t0, next_print = t0, last_status = t0;
  std::string abort_reason;
  std::optional<EscStatus> st;
  int peak_rpm = 0;
  uint8_t tid = 0, arm_tid = 0;
  double next_arm = t0;
  auto stop_now = [&](const std::string& why) {
    if (phase == Phase::Stop) return;
    abort_reason = why;
    std::printf("\n! %s → chuyển sang gửi cmd = 0 và DISARMED\n", why.c_str());
    phase = Phase::Stop;
    phase_start = now_s();
    next_arm = phase_start;  // báo DISARMED ngay
  };

  for (;;) {
    const double t = now_s();
    if (phase == Phase::Prelude && t - phase_start >= kPrelude) {
      phase = Phase::Run;
      phase_start = t;
      last_status = t;
      next_arm = t;  // báo FULLY_ARMED ngay khi bắt đầu quay
    } else if (phase == Phase::Run && (cut_all || cut_arming) && t - phase_start >= cut_after) {
      phase = Phase::Cut;
      cut_t = t;
      std::printf("\n>>> CẮT %s lúc %.2f s\n", cut_all ? "MỌI KHUNG (Pi im lặng)" : "ArmingStatus (vẫn gửi ga)",
                  t - t0);
    } else if (phase == Phase::Run && t - phase_start >= a.seconds) {
      phase = Phase::Stop;
      phase_start = t;
      next_arm = t;
    } else if (phase == Phase::Cut && (cut_stop_t >= 0 || t - cut_t >= kCutMax)) {
      if (cut_stop_t < 0) std::printf("\n! Motor vẫn quay %.1f s sau khi cắt: FAIL, gửi lại cmd 0 + DISARMED\n", kCutMax);
      phase = Phase::Stop;
      phase_start = t;
      next_arm = t;
    } else if (phase == Phase::Stop && t - phase_start >= kStopPhase) {
      break;
    }
    if (g_stop) stop_now("Ctrl+C / tín hiệu dừng");

    // ArmingStatus 10 Hz: FULLY_ARMED chỉ trong pha quay, còn lại DISARMED. Gửi TRƯỚC RawCommand trong cùng chu kỳ:
    // firmware an toàn (6cc16cc) dừng cứng nếu thấy ga > 0 khi ArmingStatus còn DISARMED.
    if (!a.no_arming && phase != Phase::Cut && now_s() >= next_arm) {
      const uint8_t arm = phase == Phase::Run ? kArmingFullyArmed : kArmingDisarmed;
      can.send(arming_status_frame(arm, static_cast<uint8_t>(a.local_node), arm_tid));
      arm_tid = static_cast<uint8_t>((arm_tid + 1) & 0x1F);
      next_arm = now_s() + 0.1;
    }
    if (phase == Phase::Cut && cut_all && t >= next_send) {
      next_send = t + kPeriod;  // Pi im lặng: không gửi gì
    } else if (t >= next_send) {
      const CanFrame f = (phase == Phase::Run || phase == Phase::Cut) ? raw_command_frame(spin, static_cast<uint8_t>(a.local_node), tid)
                                             : stop_command_frame(static_cast<uint8_t>(a.local_node), tid);
      if (!can.send(f) && phase == Phase::Run) stop_now("gửi khung CAN thất bại");
      tid = static_cast<uint8_t>((tid + 1) & 0x1F);
      next_send += kPeriod;
      if (next_send < t) next_send = t + kPeriod;
    }

    const auto rx = can.recv(std::max(0.0, next_send - now_s()));
    if (rx && !rx->error) {
      const auto tr = re.push(rx->frame);
      if (tr && tr->kind == Kind::Message && tr->dtid == kEscStatus.dtid && tr->src != 0) {
        const auto e = decode_esc_status(tr->payload);
        if (e && tr->src == node) {
          st = e;
          last_status = now_s();
          peak_rpm = std::max(peak_rpm, e->rpm);
          const double run_t = now_s() - phase_start;
          const double limit = run_t < kRevupSeconds ? 1.25 * kRevupRpm : 1.5 * expect + 300;
          if (phase == Phase::Run && e->rpm > limit)
            stop_now("rpm " + std::to_string(e->rpm) + " vượt giới hạn " + std::to_string(static_cast<int>(limit)));
          // Đã quay rồi lại về 0 giữa pha quay: mất đồng bộ / lỗi khởi động, firmware sẽ rev-up 13 A lại.
          // Chỉ coi là "đã quay" khi rpm đã lên rõ (> 300): ngay lúc bắt đầu ESC có thể báo rpm nhỏ do nhiễu
          // (đo 2026-12-02 trên M4: rpm 6 ở khung đầu rồi 0 → từng dừng nhầm).
          if (phase == Phase::Run && peak_rpm > kSpunRpm && e->rpm == 0)
            stop_now("motor đã quay rồi về rpm 0 (mất đồng bộ?)");
          if (phase == Phase::Cut && e->power_rating_pct == 0 && cut_pct0_t < 0) {
            cut_pct0_t = now_s();
            std::printf("\n>>> ESC báo ga 0 %% sau %.2f s kể từ lúc cắt\n", cut_pct0_t - cut_t);
          }
          if (phase == Phase::Cut && e->rpm == 0 && cut_stop_t < 0) {
            cut_stop_t = now_s();
            std::printf("\n>>> ESC báo rpm 0 sau %.2f s kể từ lúc cắt\n", cut_stop_t - cut_t);
          }
        } else if (e && e->rpm != 0) {
          stop_now("node " + std::to_string(tr->src) + " khác báo rpm " + std::to_string(e->rpm));
        }
      }
    }
    if (phase == Phase::Run && now_s() - last_status > kStatusTimeout) stop_now("mất esc.Status quá 400 ms");
    if (phase == Phase::Run && peak_rpm <= kSpunRpm && now_s() - phase_start > kNoStartSeconds)
      stop_now("sau 3 s motor vẫn chưa quay (rpm 0)");

    if (now_s() >= next_print) {
      next_print += 0.2;
      std::printf("[%4.1f s] %-4s", now_s() - t0, phase_name(phase));
      if (st)
        std::printf("  rpm %5d  ga %3u%%  I %5.2f A  %4.0f V  lỗi %u", st->rpm, st->power_rating_pct, st->current,
                    st->voltage, st->error_count);
      std::printf("\n");
      std::fflush(stdout);
    }
  }

  std::printf("\nĐã gửi cmd = 0 suốt %.0f s cuối. rpm cao nhất %d (dự kiến ≈ %.0f).\n", kStopPhase, peak_rpm, expect);
  if (cut_t >= 0 && cut_pct0_t >= 0)
    std::printf("KẾT QUẢ TEST CẮT: ESC bỏ lệnh ga (ga 0 %%) sau %.2f s\n", cut_pct0_t - cut_t);
  if (cut_t >= 0)
    std::printf("KẾT QUẢ TEST CẮT (%s): %s (gồm cả thời gian motor quay trơn)\n", cut_all ? "Pi im lặng" : "ngừng ArmingStatus",
                cut_stop_t >= 0 ? ("motor báo rpm 0 sau " + std::to_string(cut_stop_t - cut_t).substr(0, 4) + " s").c_str()
                                : "motor KHÔNG dừng trong 3 s");
  int rc = 0;
  if (!abort_reason.empty()) {
    std::printf("Dừng sớm: %s.\n", abort_reason.c_str());
    rc = 3;
  }
  if (!st || now_s() - last_status > 1.0) {
    std::printf("! Không còn nhận esc.Status: KHÔNG BIẾT motor đã dừng chưa. Nhìn motor, rút nguồn ESC nếu cần.\n");
    rc = 4;
  } else if (st->rpm != 0) {
    std::printf("! Motor vẫn báo rpm %d sau pha dừng. Rút nguồn ESC.\n", st->rpm);
    rc = 4;
  } else if (!abort_reason.empty()) {
    std::printf("Motor đã dừng (rpm 0). Lần chạy này dừng sớm, chưa dùng để kết luận chiều quay.\n");
  } else if (peak_rpm == 0) {
    std::printf("Motor không quay (rpm luôn 0). Kiểm nguồn, dây pha, hoặc cmd quá thấp.\n");
  } else {
    std::printf("Motor đã dừng (rpm 0). Ghi lại chiều quay nhìn TỪ TRÊN XUỐNG:\n"
                "  M1, M2 phải CCW (ngược chiều kim đồng hồ); M3, M4 phải CW.\n");
  }
  return rc;
}


// Thử motor bằng tay cầm (JoyMotorTest). 50 Hz RawCommand, ArmingStatus 10 Hz và ngay khi đổi.
// Tự dừng (trip) khi: motor khác quay, ga % ESC báo không khớp, rpm vượt giới hạn, mất esc.Status.
// can == nullptr: --dry-run, không gửi gì (chỉ kiểm tay cầm và luật ARM / ga / DISARM).
int cmd_joy(SocketCan* can, const Args& a) {
  constexpr double kPeriod = 0.02, kShutdown = 0.5;
  constexpr double kRevupS = 2.5, kRevupRpm = 4106, kStatusTimeout = 0.4, kPctBadS = 0.5, kOtherQuietS = 3.0;
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGHUP, on_signal);
  const double max_rpm = std::clamp(a.max_rpm, 1000.0, kJoyMaxRpmLimit);
  if (a.max_rpm > kJoyMaxRpmLimit)
    std::printf("! --max-rpm kẹp về %.0f (giới hạn cứng)\n", kJoyMaxRpmLimit);
  Params p;
  Joystick js(a.js);
  JoyMotorTest joy(p, max_rpm);
  const double seconds = a.seconds_set ? a.seconds : 600.0;
  if (!can) std::printf("=== DRY RUN: không mở CAN, không gửi lệnh nào tới ESC ===\n");
  std::printf("esc_tool joy trên %s, tay cầm %s, trần %.0f rpm, tối đa %.0f s. ĐÃ THÁO CÁNH?\n"
              "  Mũi tên ↑M1 ↓M2 ←M3 →M4, R1 = cả 4 · giữ L2+R2 1 s (cần trái ở giữa hoặc dưới) = ARM · cần trái nửa trên = ga\n"
              "  Kéo cần trái xuống đáy (sau khi đã tăng ga) hoặc giữ L2+R2 1 s = DISARM · L1 = KILL\n"
              "  Ga 0 quá 10 s = tự DISARM · Ctrl+C = thoát (gửi 0 + DISARMED %.1f s).\n",
              a.iface.c_str(), a.js.c_str(), max_rpm, seconds, kShutdown);

  Reassembler re(known_signature);
  struct Esc { std::optional<EscStatus> st; double t = -1; };
  std::array<Esc, 4> esc{};
  std::array<double, 4> last_nonzero{-1e9, -1e9, -1e9, -1e9};
  std::array<double, 4> spin_start{-1, -1, -1, -1};
  std::array<double, 4> pct_bad_since{-1, -1, -1, -1};
  // Giới hạn quá tốc theo lệnh LỚN NHẤT trong 1 s gần nhất: hạ ga nhanh thì motor cần ~0.1–0.3 s để chậm lại
  // (log joy_20261201_143938: 3000 → 1671 rpm đặt, motor còn 2748 → từng dừng nhầm).
  constexpr double kOverspeedWindowS = 1.0;
  std::array<std::deque<std::pair<double, double>>, 4> recent_set{};
  uint8_t tid = 0, arm_tid = 0;
  bool last_armed = false;
  const double t0 = now_s();
  double next_send = t0, next_arm = t0, next_print = t0;
  JoyMotorOut out;
  std::string last_status;

  // Log CSV: một dòng mỗi chu kỳ 20 ms. Cột event = trạng thái mới khi trạng thái đổi.
  std::string log_path;
  std::ofstream log;
  {
    std::error_code ec;
    std::filesystem::create_directories(a.log_dir, ec);
    char stamp[32];
    const std::time_t now = std::time(nullptr);
    std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", std::localtime(&now));
    log_path = a.log_dir + "/joy_" + stamp + (can ? "" : "_dryrun") + ".csv";
    log.open(log_path);
    if (!log) std::printf("! Không mở được log %s, chạy tiếp không ghi log\n", log_path.c_str());
    else {
      log << "# esc_tool joy " << stamp << " iface=" << a.iface << " max_rpm=" << max_rpm
          << (can ? "" : " DRY_RUN") << "\n"
          << "t,event,selected,armed,cmd1,cmd2,cmd3,cmd4,rpm_set";
      for (int i = 1; i <= 4; ++i)
        log << ",rpm" << i << ",pct" << i << ",v" << i << ",err" << i << ",age_ms" << i;
      log << "\n";
      std::printf("Ghi log: %s\n", log_path.c_str());
    }
  }
  struct MotorSummary { int max_rpm = 0; double spin_s = 0; int arms = 0; };
  std::array<MotorSummary, 4> summary{};
  std::vector<std::string> events;
  bool prev_armed_log = false;
  std::string prev_status_log;

  while (!g_stop && now_s() - t0 < seconds) {
    const double t = now_s();
    if (t >= next_send) {
      out = joy.update(js.poll(), t - t0);
      for (int i = 0; i < 4; ++i) {
        if (out.cmd[i] != 0) {
          if (spin_start[i] < 0) spin_start[i] = t;
          last_nonzero[i] = t;
        } else {
          spin_start[i] = -1;
        }
        auto& q = recent_set[i];
        q.emplace_back(t, raw_cmd_to_rpm(out.cmd[i]));
        while (!q.empty() && t - q.front().first > kOverspeedWindowS) q.pop_front();
      }
      if (can) can->send(raw_command_frame(out.cmd, static_cast<uint8_t>(a.local_node), tid));
      tid = static_cast<uint8_t>((tid + 1) & 0x1F);
      if (out.armed != last_armed || t >= next_arm) {
        if (can) can->send(arming_status_frame(out.armed ? kArmingFullyArmed : kArmingDisarmed,
                                     static_cast<uint8_t>(a.local_node), arm_tid));
        arm_tid = static_cast<uint8_t>((arm_tid + 1) & 0x1F);
        next_arm = t + 0.1;
        last_armed = out.armed;
      }
      next_send += kPeriod;
      if (next_send < t) next_send = t + kPeriod;

      // Giám sát: chỉ khi đang cho quay và có CAN (dry run không có esc.Status để giám sát).
      // Giám sát từng motor đang được lệnh quay (1 motor, hoặc cả 4 khi chọn R1).
      if (can && out.armed && out.selected >= 0) {
        for (int i = 0; i < 4; ++i) {
          const std::string name = "M" + std::to_string(i + 1);
          const int c = out.cmd[i];
          if (c == 0) {
            pct_bad_since[i] = -1;
            if (esc[i].st && esc[i].st->rpm > 0 && t - last_nonzero[i] > kOtherQuietS)
              joy.trip(name + " quay dù không được chọn");
            continue;
          }
          const Esc& e = esc[i];
          if (e.t < 0 || t - e.t > kStatusTimeout) {
            if (t - spin_start[i] > kStatusTimeout) joy.trip("mất esc.Status của " + name);
            continue;
          }
          const double run = t - spin_start[i];
          double ref = 0;
          for (const auto& [ts, r] : recent_set[i]) ref = std::max(ref, r);
          const double lim = run < kRevupS ? 1.25 * kRevupRpm : 1.5 * ref + 300;
          if (e.st->rpm > lim)
            joy.trip(name + " rpm " + std::to_string(e.st->rpm) + " > " + std::to_string(static_cast<int>(lim)));
          const bool pct_bad = std::abs(e.st->power_rating_pct - expected_power_pct(c)) > 2;
          if (pct_bad && run > 0.3) {
            if (pct_bad_since[i] < 0) pct_bad_since[i] = t;
            if (t - pct_bad_since[i] > kPctBadS)
              joy.trip(name + " báo ga " + std::to_string(e.st->power_rating_pct) + "% (dự kiến " +
                       std::to_string(expected_power_pct(c)) + "%): ESC hiểu sai lệnh?");
          } else {
            pct_bad_since[i] = -1;
          }
        }
      }

      // Log + tổng kết.
      const double tl = t - t0;
      const bool changed = out.status != prev_status_log;
      for (int i = 0; i < 4; ++i) {
        const bool chosen = out.selected == i || out.selected == kJoyAll;
        if (chosen && out.armed && !prev_armed_log) ++summary[i].arms;
        if (out.cmd[i] != 0) summary[i].spin_s += kPeriod;
      }
      for (int i = 0; i < 4; ++i)
        if (esc[i].st && t - esc[i].t < 1.0) summary[i].max_rpm = std::max(summary[i].max_rpm, esc[i].st->rpm);
      if (changed) {
        char line[64];
        std::snprintf(line, sizeof line, "%7.2f s  ", tl);
        if (out.status.find('[') != std::string::npos || out.status.rfind("DỪNG", 0) == 0 ||
            out.armed != prev_armed_log)
          events.push_back(line + out.status);
      }
      prev_armed_log = out.armed;
      if (log) {
        std::string ev = changed ? out.status : "";
        for (char& ch : ev)
          if (ch == '"' || ch == ',') ch = ';';
        log << tl << ",\"" << ev << "\"," << out.selected + 1 << ',' << out.armed;
        for (int i = 0; i < 4; ++i) log << ',' << out.cmd[i];
        log << ',' << out.rpm;
        for (int i = 0; i < 4; ++i) {
          if (esc[i].st)
            log << ',' << esc[i].st->rpm << ',' << unsigned(esc[i].st->power_rating_pct) << ','
                << esc[i].st->voltage << ',' << esc[i].st->error_count << ','
                << static_cast<int>((t - esc[i].t) * 1000);
          else
            log << ",,,,,";
        }
        log << '\n';
      }
      prev_status_log = out.status;
    }

    std::optional<SocketCan::Rx> rx;
    if (can) {
      rx = can->recv(std::max(0.0, next_send - now_s()));
    } else {
      const double w = next_send - now_s();
      if (w > 0) ::usleep(static_cast<useconds_t>(w * 1e6));
    }
    if (rx && !rx->error) {
      const auto tr = re.push(rx->frame);
      if (tr && tr->kind == Kind::Message && tr->dtid == kEscStatus.dtid && tr->src != 0) {
        if (const auto e = decode_esc_status(tr->payload); e && e->esc_index < 4) {
          esc[e->esc_index].st = e;
          esc[e->esc_index].t = now_s();
        }
      }
    }

    if (now_s() >= next_print || out.status != last_status) {
      next_print = now_s() + 0.5;
      last_status = out.status;
      std::printf("[%5.1f s] %-46s", now_s() - t0, out.status.c_str());
      if (out.selected == kJoyAll) {
        std::printf(" | CẢ 4 cmd %4d |", out.cmd[0]);
        for (int i = 0; i < 4; ++i) {
          if (esc[i].st && now_s() - esc[i].t < 1.0)
            std::printf(" M%d %5d rpm %2u%%%s", i + 1, esc[i].st->rpm, esc[i].st->power_rating_pct,
                        esc[i].st->error_count ? " LỖI" : "");
          else
            std::printf(" M%d --", i + 1);
        }
      } else if (out.selected >= 0) {
        const int s = out.selected;
        std::printf(" | M%d cmd %4d", s + 1, out.cmd[s]);
        if (esc[s].st && now_s() - esc[s].t < 1.0)
          std::printf(" rpm %5d ga %3u%% %3.0fV lỗi %u", esc[s].st->rpm, esc[s].st->power_rating_pct,
                      esc[s].st->voltage, esc[s].st->error_count);
        else
          std::printf(" (không có esc.Status)");
      }
      std::printf("\n");
      std::fflush(stdout);
    }
  }

  // Tổng kết lần chạy (in ra và ghi cuối log).
  std::string sum = "Tổng kết:\n";
  for (int i = 0; i < 4; ++i) {
    char line[128];
    std::snprintf(line, sizeof line, "  M%d: ARM %d lần, quay %.1f s, rpm cao nhất %d\n", i + 1, summary[i].arms,
                  summary[i].spin_s, summary[i].max_rpm);
    sum += line;
  }
  sum += "Sự kiện:\n";
  for (const auto& e : events) sum += "  " + e + "\n";
  std::printf("%s", sum.c_str());
  if (log) {
    std::string commented;
    for (std::size_t pos = 0, nl; pos < sum.size(); pos = nl + 1) {
      nl = sum.find('\n', pos);
      commented += "# " + sum.substr(pos, nl - pos) + "\n";
    }
    log << commented;
    log.close();
    std::printf("Log: %s\n", log_path.c_str());
  }
  if (!can) {
    std::printf("Đã dừng (dry run, không gửi gì).\n");
    return 0;
  }
  std::printf("Thoát: gửi cmd 0 + DISARMED %.1f s...\n", kShutdown);
  const double ts = now_s();
  while (now_s() - ts < kShutdown) {
    can->send(stop_command_frame(static_cast<uint8_t>(a.local_node), tid));
    tid = static_cast<uint8_t>((tid + 1) & 0x1F);
    can->send(arming_status_frame(kArmingDisarmed, static_cast<uint8_t>(a.local_node), arm_tid));
    arm_tid = static_cast<uint8_t>((arm_tid + 1) & 0x1F);
    const double next = now_s() + kPeriod;
    for (double left; (left = next - now_s()) > 0;) can->recv(left);  // giữ đúng 50 Hz
  }
  std::printf("Đã dừng.\n");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const Args a = parse(argc, argv);
  try {
    if (a.cmd == "joy" && a.dry_run) return cmd_joy(nullptr, a);
    SocketCan can(a.iface);
    if (a.cmd == "scan") {
      std::printf("Nghe %s trong %.1f s (không gửi gì)...\n", a.iface.c_str(), a.seconds);
      print_report(listen(can, a.seconds), a.seconds);
      return 0;
    }
    if (a.cmd == "info") return cmd_info(can, a);
    if (a.cmd == "idle") return cmd_idle(can, a);
    if (a.cmd == "spin") return cmd_spin(can, a);
    if (a.cmd == "joy") return cmd_joy(&can, a);
    return cmd_setid(can, a);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "esc_tool: %s\n", e.what());
    return 1;
  }
}
