#include "hal/linux/dronecan_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace drone::dronecan {

uint16_t crc16_add(uint16_t crc, const uint8_t* data, std::size_t n) {
  for (std::size_t i = 0; i < n; ++i) {
    crc = static_cast<uint16_t>(crc ^ (data[i] << 8));
    for (int b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
  }
  return crc;
}

uint16_t transfer_crc(uint64_t signature, const std::vector<uint8_t>& payload) {
  uint8_t sig[8];
  for (int i = 0; i < 8; ++i) sig[i] = static_cast<uint8_t>(signature >> (8 * i));
  const uint16_t crc = crc16_add(0xFFFF, sig, 8);
  return crc16_add(crc, payload.data(), payload.size());
}

namespace {

uint32_t make_id(const Transfer& t) {
  const uint32_t prio = static_cast<uint32_t>(t.priority & 0x1F) << 24;
  if (t.kind == Kind::Message) return prio | (static_cast<uint32_t>(t.dtid) << 8) | (t.src & 0x7Fu);
  const uint32_t req = t.kind == Kind::Request ? 1u : 0u;
  return prio | (static_cast<uint32_t>(t.dtid & 0xFF) << 16) | (req << 15) | ((t.dst & 0x7Fu) << 8) | 0x80u |
         (t.src & 0x7Fu);
}

uint8_t tail(bool start, bool end, bool toggle, uint8_t tid) {
  return static_cast<uint8_t>((start ? 0x80 : 0) | (end ? 0x40 : 0) | (toggle ? 0x20 : 0) | (tid & 0x1F));
}

}  // namespace

std::vector<CanFrame> encode(const Transfer& t, uint64_t signature) {
  std::vector<CanFrame> out;
  const uint32_t id = make_id(t);
  if (t.payload.size() <= 7) {
    CanFrame f;
    f.id = id;
    std::memcpy(f.data.data(), t.payload.data(), t.payload.size());
    f.data[t.payload.size()] = tail(true, true, false, t.transfer_id);
    f.len = static_cast<uint8_t>(t.payload.size() + 1);
    out.push_back(f);
    return out;
  }
  const uint16_t crc = transfer_crc(signature, t.payload);
  std::vector<uint8_t> body;
  body.push_back(static_cast<uint8_t>(crc & 0xFF));
  body.push_back(static_cast<uint8_t>(crc >> 8));
  body.insert(body.end(), t.payload.begin(), t.payload.end());
  bool toggle = false;
  for (std::size_t off = 0; off < body.size(); off += 7) {
    const std::size_t n = std::min<std::size_t>(7, body.size() - off);
    CanFrame f;
    f.id = id;
    std::memcpy(f.data.data(), body.data() + off, n);
    f.data[n] = tail(off == 0, off + n == body.size(), toggle, t.transfer_id);
    f.len = static_cast<uint8_t>(n + 1);
    out.push_back(f);
    toggle = !toggle;
  }
  return out;
}

uint64_t known_signature(Kind kind, uint16_t dtid) {
  if (kind == Kind::Message) {
    if (dtid == kNodeStatus.dtid) return kNodeStatus.signature;
    if (dtid == kEscStatus.dtid) return kEscStatus.signature;
    return 0;
  }
  for (const DataType& d : {kGetNodeInfo, kParamGetSet})
    if (d.dtid == dtid) return d.signature;
  return 0;
}

std::optional<Transfer> Reassembler::push(const CanFrame& f) {
  if (f.len < 1) {
    ++dropped_;
    return std::nullopt;
  }
  const uint8_t tb = f.data[f.len - 1];
  const bool start = tb & 0x80, end = tb & 0x40, toggle = tb & 0x20;
  Transfer head;
  head.priority = static_cast<uint8_t>((f.id >> 24) & 0x1F);
  head.src = static_cast<uint8_t>(f.id & 0x7F);
  head.transfer_id = tb & 0x1F;
  if (f.id & 0x80) {
    head.kind = (f.id & 0x8000) ? Kind::Request : Kind::Response;
    head.dtid = static_cast<uint16_t>((f.id >> 16) & 0xFF);
    head.dst = static_cast<uint8_t>((f.id >> 8) & 0x7F);
  } else {
    head.kind = Kind::Message;
    head.dtid = head.src == 0 ? static_cast<uint16_t>((f.id >> 8) & 0x3) : static_cast<uint16_t>((f.id >> 8) & 0xFFFF);
  }
  const auto key = std::make_tuple(static_cast<int>(head.kind), head.dtid, head.src, head.dst);
  const uint8_t* data = f.data.data();
  const std::size_t n = f.len - 1u;

  if (start && end) {
    if (toggle) {
      ++dropped_;
      return std::nullopt;
    }
    partial_.erase(key);
    head.payload.assign(data, data + n);
    return head;
  }
  if (start) {
    if (n < 2 || toggle || signature_of_(head.kind, head.dtid) == 0) {
      ++dropped_;
      return std::nullopt;
    }
    Partial p;
    p.t = head;
    p.crc = static_cast<uint16_t>(data[0] | (data[1] << 8));
    p.t.payload.assign(data + 2, data + n);
    p.toggle = true;
    partial_[key] = p;
    return std::nullopt;
  }
  auto it = partial_.find(key);
  if (it == partial_.end() || it->second.toggle != toggle || it->second.t.transfer_id != head.transfer_id) {
    ++dropped_;
    if (it != partial_.end()) partial_.erase(it);
    return std::nullopt;
  }
  Partial& p = it->second;
  p.t.payload.insert(p.t.payload.end(), data, data + n);
  p.toggle = !p.toggle;
  if (!end) return std::nullopt;
  Transfer done = std::move(p.t);
  const uint16_t want = p.crc;
  partial_.erase(it);
  if (transfer_crc(signature_of_(done.kind, done.dtid), done.payload) != want) {
    ++dropped_;
    return std::nullopt;
  }
  return done;
}

// ---- bit ----

void BitWriter::put(uint64_t value, int bits) {
  // Như canardEncodeScalar: lấy byte little-endian, byte cuối dồn lên bit cao, rồi chép MSB trước.
  uint8_t tmp[8];
  for (int i = 0; i < 8; ++i) tmp[i] = static_cast<uint8_t>(value >> (8 * i));
  if (bits % 8) tmp[bits / 8] = static_cast<uint8_t>(tmp[bits / 8] << (8 - bits % 8));
  for (int k = 0; k < bits; ++k) {
    const bool bit = (tmp[k / 8] >> (7 - k % 8)) & 1;
    if (bit_ / 8 >= buf_.size()) buf_.push_back(0);
    if (bit) buf_[bit_ / 8] = static_cast<uint8_t>(buf_[bit_ / 8] | (0x80 >> (bit_ % 8)));
    ++bit_;
  }
}

uint64_t BitReader::get(int bits) {
  uint8_t tmp[8] = {0};
  for (int k = 0; k < bits; ++k) {
    bool bit = false;
    if (bit_ / 8 < buf_.size()) bit = (buf_[bit_ / 8] >> (7 - bit_ % 8)) & 1;
    if (bit) tmp[k / 8] = static_cast<uint8_t>(tmp[k / 8] | (0x80 >> (k % 8)));
    ++bit_;
  }
  if (bits % 8) tmp[bits / 8] = static_cast<uint8_t>(tmp[bits / 8] >> (8 - bits % 8));
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i) v |= static_cast<uint64_t>(tmp[i]) << (8 * i);
  return v;
}

int64_t BitReader::get_signed(int bits) {
  const uint64_t u = get(bits);
  if (bits < 64 && (u >> (bits - 1)) & 1) return static_cast<int64_t>(u | (~uint64_t{0} << bits));
  return static_cast<int64_t>(u);
}

float half_to_float(uint16_t h) {
  const int sign = (h >> 15) & 1, exp = (h >> 10) & 0x1F, man = h & 0x3FF;
  float v;
  if (exp == 0) v = std::ldexp(static_cast<float>(man), -24);
  else if (exp == 31) v = man ? NAN : INFINITY;
  else v = std::ldexp(static_cast<float>(man | 0x400), exp - 25);
  return sign ? -v : v;
}

// ---- message ----

std::vector<uint8_t> encode_raw_command(const std::array<int16_t, 4>& cmd) {
  BitWriter w;
  for (int16_t c : cmd) {
    const int v = c < -8192 ? -8192 : (c > 8191 ? 8191 : c);
    w.put(static_cast<uint64_t>(static_cast<int64_t>(v)) & 0x3FFF, 14);
  }
  return w.bytes();
}

std::array<int, 4> decode_raw_command_esc_firmware(const std::vector<uint8_t>& payload) {
  std::array<int, 4> out{};
  for (int i = 0; i < 4; ++i) {
    int v = 0;
    for (int k = 0; k < 14; ++k) {
      const std::size_t bit = static_cast<std::size_t>(14 * i + k);
      const bool b = bit / 8 < payload.size() && ((payload[bit / 8] >> (7 - bit % 8)) & 1);
      v = (v << 1) | (b ? 1 : 0);
    }
    if (v >= 8192) v -= 16384;
    out[static_cast<std::size_t>(i)] = v < 0 ? 0 : v;
  }
  return out;
}

std::optional<std::array<int16_t, 4>> single_motor_command(int esc_index, int cmd) {
  if (esc_index < 0 || esc_index > 3 || cmd < 1 || cmd > kSpinCmdMax) return std::nullopt;
  std::array<int16_t, 4> out{0, 0, 0, 0};
  out[static_cast<std::size_t>(esc_index)] = static_cast<int16_t>(cmd);
  // An toàn với cả hai cách đọc: chuẩn DroneCAN và cách firmware hiện tại đang đọc.
  const auto fw = decode_raw_command_esc_firmware(encode_raw_command(out));
  for (int i = 0; i < 4; ++i) {
    const int v = fw[static_cast<std::size_t>(i)];
    if (i != esc_index && v != 0) return std::nullopt;
    if (v > kSpinCmdMax) return std::nullopt;
  }
  return out;
}

double estimated_rpm(int cmd) { return cmd <= 0 ? 0.0 : 1000.0 + (10266.0 - 1000.0) * cmd / 8191.0; }

CanFrame raw_command_frame(const std::array<int16_t, 4>& cmd, uint8_t src, uint8_t transfer_id) {
  Transfer t;
  t.dtid = kEscRawCommandDtid;
  t.src = src;
  t.priority = 16;
  t.transfer_id = transfer_id;
  t.payload = encode_raw_command(cmd);
  return encode(t, 0).front();
}

int rpm_to_raw_cmd(double rpm) {
  if (!(rpm > 0)) return 0;
  const double c = std::round((rpm - 1000.0) * 8191.0 / 9266.0);
  return static_cast<int>(std::clamp(c, 1.0, 8191.0));
}

double raw_cmd_to_rpm(int cmd) { return cmd <= 0 ? 0.0 : 1000.0 + 9266.0 * cmd / 8191.0; }

int expected_power_pct(int cmd) {
  if (cmd <= 0) return 0;
  const long ton_off = static_cast<long>(cmd) * 147900L / 8191L;
  return static_cast<int>(ton_off * 100L / 147900L);
}

CanFrame arming_status_frame(uint8_t status, uint8_t src, uint8_t transfer_id) {
  Transfer t;
  t.dtid = kArmingStatusDtid;
  t.src = src;
  t.priority = 16;
  t.transfer_id = transfer_id;
  t.payload = {status};
  return encode(t, 0).front();
}

CanFrame stop_command_frame(uint8_t src, uint8_t transfer_id) {
  return raw_command_frame({0, 0, 0, 0}, src, transfer_id);
}

std::vector<uint8_t> encode_node_status(const NodeStatus& s) {
  BitWriter w;
  w.put(s.uptime_s, 32);
  w.put(s.health, 2);
  w.put(s.mode, 3);
  w.put(s.sub_mode, 3);
  w.put(s.vendor, 16);
  return w.bytes();
}

std::optional<NodeStatus> decode_node_status(const std::vector<uint8_t>& p) {
  if (p.size() < 7) return std::nullopt;
  BitReader r(p);
  NodeStatus s;
  s.uptime_s = static_cast<uint32_t>(r.get(32));
  s.health = static_cast<uint8_t>(r.get(2));
  s.mode = static_cast<uint8_t>(r.get(3));
  s.sub_mode = static_cast<uint8_t>(r.get(3));
  s.vendor = static_cast<uint16_t>(r.get(16));
  return s;
}

const char* health_name(uint8_t h) {
  static const char* n[] = {"OK", "WARNING", "ERROR", "CRITICAL"};
  return h < 4 ? n[h] : "?";
}

const char* mode_name(uint8_t m) {
  switch (m) {
    case 0: return "OPERATIONAL";
    case 1: return "INITIALIZATION";
    case 2: return "MAINTENANCE";
    case 3: return "SOFTWARE_UPDATE";
    case 7: return "OFFLINE";
    default: return "?";
  }
}

std::optional<EscStatus> decode_esc_status(const std::vector<uint8_t>& p) {
  if (p.size() < 14) return std::nullopt;
  BitReader r(p);
  EscStatus s;
  s.error_count = static_cast<uint32_t>(r.get(32));
  s.voltage = half_to_float(static_cast<uint16_t>(r.get(16)));
  s.current = half_to_float(static_cast<uint16_t>(r.get(16)));
  s.temperature = half_to_float(static_cast<uint16_t>(r.get(16)));
  s.rpm = static_cast<int32_t>(r.get_signed(18));
  s.power_rating_pct = static_cast<uint8_t>(r.get(7));
  s.esc_index = static_cast<uint8_t>(r.get(5));
  return s;
}

std::optional<NodeInfo> decode_node_info(const std::vector<uint8_t>& p) {
  // status 56 + sw (8+8+8+32+64) + hw (8+8+128+8 độ dài certificate) = 41 byte tối thiểu
  if (p.size() < 41) return std::nullopt;
  BitReader r(p);
  NodeInfo n;
  std::vector<uint8_t> st(p.begin(), p.begin() + 7);
  n.status = *decode_node_status(st);
  r.get(56);
  n.sw_major = static_cast<uint8_t>(r.get(8));
  n.sw_minor = static_cast<uint8_t>(r.get(8));
  r.get(8);  // optional_field_flags
  n.vcs_commit = static_cast<uint32_t>(r.get(32));
  r.get(64);  // image_crc
  n.hw_major = static_cast<uint8_t>(r.get(8));
  n.hw_minor = static_cast<uint8_t>(r.get(8));
  for (auto& b : n.unique_id) b = static_cast<uint8_t>(r.get(8));
  const auto cert = r.get(8);
  if (r.bits_left() < cert * 8) return std::nullopt;
  for (uint64_t i = 0; i < cert; ++i) r.get(8);
  while (r.bits_left() >= 8) n.name.push_back(static_cast<char>(r.get(8)));
  return n;
}

// ---- param ----

std::string to_string(const ParamValue& v) {
  switch (v.tag) {
    case ParamValue::Tag::Empty: return "(trống)";
    case ParamValue::Tag::Integer: return std::to_string(v.i);
    case ParamValue::Tag::Real: return std::to_string(v.f);
    case ParamValue::Tag::Boolean: return v.b ? "true" : "false";
    case ParamValue::Tag::String: return "\"" + v.s + "\"";
  }
  return "?";
}

namespace {

void put_value(BitWriter& w, const ParamValue& v) {
  w.put(static_cast<uint64_t>(v.tag), 3);
  switch (v.tag) {
    case ParamValue::Tag::Empty: break;
    case ParamValue::Tag::Integer: w.put(static_cast<uint64_t>(v.i), 64); break;
    case ParamValue::Tag::Real: {
      uint32_t u;
      std::memcpy(&u, &v.f, 4);
      w.put(u, 32);
      break;
    }
    case ParamValue::Tag::Boolean: w.put(v.b ? 1 : 0, 8); break;
    case ParamValue::Tag::String:
      w.put(v.s.size(), 8);
      for (char c : v.s) w.put(static_cast<uint8_t>(c), 8);
      break;
  }
}

// Value (tag 3 bit, 5 loại) hoặc NumericValue (tag 2 bit: Empty, Integer, Real).
bool get_value(BitReader& r, ParamValue& v, bool numeric) {
  const auto tag = r.get(numeric ? 2 : 3);
  if (tag > (numeric ? 2u : 4u)) return false;
  v.tag = static_cast<ParamValue::Tag>(tag);
  switch (v.tag) {
    case ParamValue::Tag::Empty: break;
    case ParamValue::Tag::Integer: v.i = static_cast<int64_t>(r.get(64)); break;
    case ParamValue::Tag::Real: {
      const auto u = static_cast<uint32_t>(r.get(32));
      std::memcpy(&v.f, &u, 4);
      break;
    }
    case ParamValue::Tag::Boolean: v.b = r.get(8) != 0; break;
    case ParamValue::Tag::String: {
      const auto len = r.get(8);
      if (len > 128) return false;
      for (uint64_t i = 0; i < len; ++i) v.s.push_back(static_cast<char>(r.get(8)));
      break;
    }
  }
  return true;
}

void read_tail_string(BitReader& r, std::string& s) {
  while (r.bits_left() >= 8) s.push_back(static_cast<char>(r.get(8)));
}

}  // namespace

std::vector<uint8_t> encode_getset_request(uint16_t index, const ParamValue& value, const std::string& name) {
  BitWriter w;
  w.put(index & 0x1FFF, 13);
  put_value(w, value);
  for (char c : name) w.put(static_cast<uint8_t>(c), 8);
  return w.bytes();
}

std::optional<GetSetResponse> decode_getset_response(const std::vector<uint8_t>& p, GetSetLayout layout) {
  BitReader r(p);
  GetSetResponse g;
  if (layout == GetSetLayout::Standard) {
    r.get(5);
    if (!get_value(r, g.value, false)) return std::nullopt;
    r.get(5);
    if (!get_value(r, g.default_value, false)) return std::nullopt;
    r.get(6);
    if (!get_value(r, g.max_value, true)) return std::nullopt;
    r.get(6);
    if (!get_value(r, g.min_value, true)) return std::nullopt;
  } else {
    // Firmware ESC của đồng nghiệp (dronecan_core.c:386-405): 4 Value liền nhau, không bit đệm,
    // thứ tự value, default, min, max.
    for (ParamValue* v : {&g.value, &g.default_value, &g.min_value, &g.max_value})
      if (!get_value(r, *v, false)) return std::nullopt;
  }
  read_tail_string(r, g.name);
  for (char c : g.name)
    if (static_cast<unsigned char>(c) < 0x20 || static_cast<unsigned char>(c) > 0x7E) return std::nullopt;
  return g;
}

}  // namespace drone::dronecan
