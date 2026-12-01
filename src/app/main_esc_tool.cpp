// esc_tool: làm quen từng ESC DroneCAN qua can0, trước khi lắp cả 4 lên bus.
//
//   esc_tool scan  [--seconds 3]                     chỉ nghe: node nào đang có, NodeStatus, esc.Status
//   esc_tool info  [--node N]                        hỏi GetNodeInfo + đọc mọi param (không ghi gì)
//   esc_tool setid --node-id M --esc-index K [--node N] [--yes]
//                                                    ghi node ID và esc_index vào flash của ESC
//   esc_tool idle  [--seconds 600]                   gửi RawCommand 4 × 0 ở 50 Hz: ESC thấy có tín hiệu
//                                                    (hết báo mất tín hiệu) nhưng motor dừng
// Chung: --iface can0, --local-node 126 (node ID của Pi).
//
// Không bao giờ gửi lệnh ga khác 0: idle chỉ gửi stop_command_frame(). setid chỉ chạy khi trên
// bus có đúng một ESC.
// Firmware ESC hiện tại (đồng nghiệp, 2026-11-27): param lưu flash tự động sau khi ghi,
// node ID mới có hiệu lực sau khi tắt/bật nguồn, không có RestartNode/ExecuteOpcode.

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <linux/can/error.h>
#include <map>
#include <set>
#include <string>

#include "hal/linux/dronecan_protocol.hpp"
#include "hal/linux/socketcan.hpp"

using namespace drone;
using namespace drone::dronecan;

namespace {

// Node ID ESC dùng khi xin node ID động thất bại (Inc/dronecan.h:20 của firmware đồng nghiệp).
constexpr int kFirmwareFallbackNode = 65;

struct Args {
  std::string cmd;
  std::string iface = "can0";
  int local_node = 126;
  double seconds = 3.0;
  bool seconds_set = false;
  int node = -1;       // -1: tự tìm (phải có đúng một ESC)
  int new_node = -1;
  int esc_index = -1;
  bool yes = false;
};

[[noreturn]] void usage(const std::string& msg) {
  std::cerr << "esc_tool: " << msg << "\n\n"
            << "  esc_tool scan  [--seconds 3]\n"
            << "  esc_tool info  [--node N]\n"
            << "  esc_tool setid --node-id M --esc-index K [--node N] [--yes]\n"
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
  if (a.cmd != "scan" && a.cmd != "info" && a.cmd != "setid" && a.cmd != "idle") usage("không hiểu lệnh: " + a.cmd);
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
    else usage("không hiểu tham số: " + k);
  }
  if (a.local_node < 1 || a.local_node > 127) usage("--local-node phải trong 1..127");
  if (a.cmd == "setid") {
    // Firmware ghép tên "org.ardupilot.esc_" + 2 chữ số, node ID >= 100 cho tên sai.
    if (a.new_node < 1 || a.new_node > 99) usage("--node-id phải trong 1..99");
    if (a.new_node == a.local_node) usage("--node-id trùng node ID của Pi");
    if (a.esc_index < 0 || a.esc_index > 3) usage("--esc-index phải trong 0..3 (thứ tự motor trong mixer)");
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
  if (r.error_classes & CAN_ERR_CRTL)
    std::printf("  Lỗi bộ điều khiển (thường là tràn bộ đệm nhận MCP2515): khung đến dồn dập nhanh hơn\n"
                "  Pi đọc qua SPI, nên bị mất khung.\n");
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
  std::printf("\nSẽ ghi vào flash ESC node %d: esc_index = %d, uavcan.node_id = %d.\n", node, a.esc_index, a.new_node);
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
  const bool ok = write_param(c, node, "esc_index", a.esc_index) && write_param(c, node, "uavcan.node_id", a.new_node);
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
  uint8_t tid = 0;
  const double t0 = now_s();
  double next_send = t0, next_print = t0 + 1.0;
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

}  // namespace

int main(int argc, char** argv) {
  const Args a = parse(argc, argv);
  try {
    SocketCan can(a.iface);
    if (a.cmd == "scan") {
      std::printf("Nghe %s trong %.1f s (không gửi gì)...\n", a.iface.c_str(), a.seconds);
      print_report(listen(can, a.seconds), a.seconds);
      return 0;
    }
    if (a.cmd == "info") return cmd_info(can, a);
    if (a.cmd == "idle") return cmd_idle(can, a);
    return cmd_setid(can, a);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "esc_tool: %s\n", e.what());
    return 1;
  }
}
