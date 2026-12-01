// Vector mong đợi sinh bằng pydronecan 1.0.27 (thư viện DroneCAN chính thức cho Python).
#include <gtest/gtest.h>

#include "hal/linux/dronecan_protocol.hpp"

using namespace drone::dronecan;

namespace {

std::vector<uint8_t> hex(const std::string& s) {
  std::vector<uint8_t> out;
  for (std::size_t i = 0; i + 1 < s.size(); i += 2) out.push_back(static_cast<uint8_t>(std::stoi(s.substr(i, 2), nullptr, 16)));
  return out;
}

CanFrame frame(uint32_t id, const std::string& h) {
  CanFrame f;
  f.id = id;
  const auto b = hex(h);
  f.len = static_cast<uint8_t>(b.size());
  std::copy(b.begin(), b.end(), f.data.begin());
  return f;
}

std::string hex_of(const CanFrame& f) {
  std::string s;
  char buf[3];
  for (int i = 0; i < f.len; ++i) {
    std::snprintf(buf, sizeof buf, "%02x", f.data[i]);
    s += buf;
  }
  return s;
}

// Ghép danh sách khung, trả transfer cuối cùng.
std::optional<Transfer> feed(Reassembler& r, const std::vector<CanFrame>& fs) {
  std::optional<Transfer> out;
  for (const auto& f : fs) {
    auto t = r.push(f);
    if (t) out = t;
  }
  return out;
}

const std::vector<CanFrame> kEscStatusFrames = {
    frame(0x10040a0a, "a19e07000000c084"), frame(0x10040a0a, "4980c0b05c2efb24"), frame(0x10040a0a, "d50c44")};

}  // namespace

TEST(DroneCan, NodeStatusSingleFrameMatchesPydronecan) {
  NodeStatus s{123456, 2, 1, 5, 0xBEEF};
  Transfer t;
  t.dtid = kNodeStatus.dtid;
  t.src = 10;
  t.transfer_id = 3;
  t.payload = encode_node_status(s);
  const auto fs = encode(t, kNodeStatus.signature);
  ASSERT_EQ(fs.size(), 1u);
  EXPECT_EQ(fs[0].id, 0x1001550au);
  EXPECT_EQ(hex_of(fs[0]), "40e201008defbec3");

  Reassembler r(known_signature);
  const auto got = r.push(fs[0]);
  ASSERT_TRUE(got);
  EXPECT_EQ(got->kind, Kind::Message);
  EXPECT_EQ(got->dtid, 341);
  EXPECT_EQ(got->src, 10);
  const auto d = decode_node_status(got->payload);
  ASSERT_TRUE(d);
  EXPECT_EQ(d->uptime_s, 123456u);
  EXPECT_EQ(d->health, 2);
  EXPECT_EQ(d->mode, 1);
  EXPECT_EQ(d->sub_mode, 5);
  EXPECT_EQ(d->vendor, 0xBEEF);
}

TEST(DroneCan, EscStatusMultiFrameDecodes) {
  Reassembler r(known_signature);
  const auto t = feed(r, kEscStatusFrames);
  ASSERT_TRUE(t);
  EXPECT_EQ(t->dtid, 1034);
  const auto s = decode_esc_status(t->payload);
  ASSERT_TRUE(s);
  EXPECT_EQ(s->error_count, 7u);
  EXPECT_FLOAT_EQ(s->voltage, 11.5f);
  EXPECT_FLOAT_EQ(s->current, -2.25f);
  EXPECT_FLOAT_EQ(s->temperature, 300.0f);
  EXPECT_EQ(s->rpm, -1234);
  EXPECT_EQ(s->power_rating_pct, 42);
  EXPECT_EQ(s->esc_index, 3);
  EXPECT_EQ(r.dropped(), 0);
}

TEST(DroneCan, CorruptedOrOutOfOrderFramesAreDropped) {
  Reassembler r(known_signature);
  auto bad = kEscStatusFrames;
  bad[1].data[0] ^= 0x01;  // CRC sai
  EXPECT_FALSE(feed(r, bad));
  EXPECT_FALSE(feed(r, {kEscStatusFrames[0], kEscStatusFrames[2]}));  // thiếu khung giữa: toggle sai
  EXPECT_EQ(r.dropped(), 2);
  EXPECT_TRUE(feed(r, kEscStatusFrames));  // sau đó vẫn ghép được transfer đúng
}

TEST(DroneCan, GetNodeInfoResponseDecodes) {
  const uint32_t id = 0x10017e8a;
  const std::vector<CanFrame> fs = {
      frame(id, "f2eb40e201008d85"), frame(id, "efbe010000000025"), frame(id, "0000000000000005"),
      frame(id, "0000000100010225"), frame(id, "0304050607080905"), frame(id, "0a0b0c0d0e0f1025"),
      frame(id, "006f72672e617205"), frame(id, "647570696c6f7425"), frame(id, "2e6573635f313045")};
  Reassembler r(known_signature);
  const auto t = feed(r, fs);
  ASSERT_TRUE(t);
  EXPECT_EQ(t->kind, Kind::Response);
  EXPECT_EQ(t->dtid, 1);
  EXPECT_EQ(t->src, 10);
  EXPECT_EQ(t->dst, 126);
  const auto n = decode_node_info(t->payload);
  ASSERT_TRUE(n);
  EXPECT_EQ(n->status.uptime_s, 123456u);
  EXPECT_EQ(n->sw_major, 1);
  EXPECT_EQ(n->hw_major, 1);
  EXPECT_EQ(n->unique_id[0], 1);
  EXPECT_EQ(n->unique_id[15], 16);
  EXPECT_EQ(n->name, "org.ardupilot.esc_10");
}

TEST(DroneCan, GetSetRequestsMatchPydronecan) {
  ParamValue three;
  three.tag = ParamValue::Tag::Integer;
  three.i = 3;
  Transfer t;
  t.kind = Kind::Request;
  t.dtid = kParamGetSet.dtid;
  t.src = 126;
  t.dst = 10;
  t.transfer_id = 6;
  t.payload = encode_getset_request(1, three, "esc_index");
  const auto fs = encode(t, kParamGetSet.signature);
  ASSERT_EQ(fs.size(), 3u);
  EXPECT_EQ(fs[0].id, 0x100b8afeu);
  EXPECT_EQ(hex_of(fs[0]), "cf23010103000086");
  EXPECT_EQ(hex_of(fs[1]), "0000000000657326");
  EXPECT_EQ(hex_of(fs[2]), "635f696e64657846");

  t.transfer_id = 7;
  t.payload = encode_getset_request(1, ParamValue{}, "");
  const auto read = encode(t, kParamGetSet.signature);
  ASSERT_EQ(read.size(), 1u);
  EXPECT_EQ(hex_of(read[0]), "0100c7");
}

TEST(DroneCan, GetSetStandardResponseDecodes) {
  const uint32_t id = 0x100b7e8a;
  const std::vector<CanFrame> fs = {frame(id, "ec5b010300000086"), frame(id, "0000000001000026"),
                                    frame(id, "0000000000000106"), frame(id, "1f00000000000026"),
                                    frame(id, "0001000000000006"), frame(id, "0000006573635f26"),
                                    frame(id, "696e64657846")};
  Reassembler r(known_signature);
  const auto t = feed(r, fs);
  ASSERT_TRUE(t);
  const auto g = decode_getset_response(t->payload, GetSetLayout::Standard);
  ASSERT_TRUE(g);
  EXPECT_EQ(g->name, "esc_index");
  EXPECT_EQ(g->value.tag, ParamValue::Tag::Integer);
  EXPECT_EQ(g->value.i, 3);
  EXPECT_EQ(g->default_value.i, 0);
  EXPECT_EQ(g->max_value.i, 31);
  EXPECT_EQ(g->min_value.i, 0);
}

// Bố cục firmware ESC theo mô tả dronecan_core.c:386-405 (chưa có gói thật từ ESC để so).
TEST(DroneCan, GetSetEscFirmwareResponseDecodes) {
  BitWriter w;
  for (int64_t v : {10, 0, 1, 127}) {  // value, default, min, max
    w.put(1, 3);
    w.put(static_cast<uint64_t>(v), 64);
  }
  for (char c : std::string("uavcan.node_id")) w.put(static_cast<uint8_t>(c), 8);
  const auto g = decode_getset_response(w.bytes(), GetSetLayout::EscFirmware);
  ASSERT_TRUE(g);
  EXPECT_EQ(g->name, "uavcan.node_id");
  EXPECT_EQ(g->value.i, 10);
  EXPECT_EQ(g->min_value.i, 1);
  EXPECT_EQ(g->max_value.i, 127);

  // Không có param: firmware trả 2 byte 0 → không tên.
  const auto none = decode_getset_response({0, 0}, GetSetLayout::EscFirmware);
  ASSERT_TRUE(none);
  EXPECT_TRUE(none->name.empty());
}

TEST(DroneCan, AnonymousAllocationFrameIsRecognised) {
  // Nút ẩn danh: src = 0, chỉ 2 bit thấp của DTID (ở đây 1 = Allocation).
  Reassembler r(known_signature);
  const auto t = r.push(frame(0x1e000100u | (0x2A << 10), "00112233445566c0"));
  ASSERT_TRUE(t);
  EXPECT_EQ(t->src, 0);
  EXPECT_EQ(t->dtid, kAllocationDtid);
}

TEST(DroneCan, RawCommandMatchesPydronecan) {
  Transfer t;
  t.dtid = kEscRawCommandDtid;
  t.src = 126;
  t.transfer_id = 9;
  t.payload = encode_raw_command({0, 0, 0, 0});
  auto fs = encode(t, 0);
  ASSERT_EQ(fs.size(), 1u);
  EXPECT_EQ(fs[0].id, 0x1004067eu);
  EXPECT_EQ(hex_of(fs[0]), "00000000000000c9");

  t.payload = encode_raw_command({100, -1, 8191, -8192});
  fs = encode(t, 0);
  ASSERT_EQ(fs.size(), 1u);
  EXPECT_EQ(hex_of(fs[0]), "6403fffff7c020c9");
}

TEST(DroneCan, StopCommandFrameIsAlwaysAllZeroCommands) {
  for (int tid = 0; tid < 64; ++tid) {
    const CanFrame f = stop_command_frame(126, static_cast<uint8_t>(tid));
    ASSERT_EQ(f.len, 8);
    EXPECT_EQ((f.id >> 8) & 0xFFFF, kEscRawCommandDtid);
    for (int i = 0; i < 7; ++i) EXPECT_EQ(f.data[i], 0) << "tid " << tid << " byte " << i;
    EXPECT_EQ(f.data[7], 0xC0 | (tid & 0x1F));  // một khung: start + end, toggle 0
  }
}

TEST(DroneCan, SingleMotorCommandEnforcesHardLimits) {
  EXPECT_FALSE(single_motor_command(0, 0));
  EXPECT_FALSE(single_motor_command(0, -5));
  EXPECT_FALSE(single_motor_command(0, kSpinCmdMax + 1));
  EXPECT_FALSE(single_motor_command(-1, 100));
  EXPECT_FALSE(single_motor_command(4, 100));
  for (int idx = 0; idx < 4; ++idx) {
    for (int c : {1, 5, 256}) {
      const auto cmd = single_motor_command(idx, c);
      ASSERT_TRUE(cmd);
      for (int i = 0; i < 4; ++i) EXPECT_EQ((*cmd)[i], i == idx ? c : 0);
    }
  }
}

TEST(DroneCan, SpinFrameCarriesOnlyTheChosenMotor) {
  // pydronecan: RawCommand(cmd=[0, 300, 0, 0]) từ node 126, transfer_id 9.
  const auto f = raw_command_frame({0, 300, 0, 0}, 126, 9);
  EXPECT_EQ(f.id, 0x1004067eu);
  EXPECT_EQ(hex_of(f), "0000b010000000c9");
}

TEST(DroneCan, EstimatedRpmFollowsFirmwareMapping) {
  EXPECT_DOUBLE_EQ(estimated_rpm(0), 0.0);
  EXPECT_NEAR(estimated_rpm(1), 1001.1, 0.1);
  EXPECT_NEAR(estimated_rpm(8191), 10266.0, 1e-9);
  EXPECT_LT(estimated_rpm(kSpinCmdMax), 2200.0);
}

// Vector: payload chuẩn (pydronecan) cho [0, c, 0, 0] → giá trị firmware hiện tại đọc ra ở vị trí 1.
TEST(DroneCan, EscFirmwareMisreadsStandardRawCommand) {
  EXPECT_EQ(decode_raw_command_esc_firmware(encode_raw_command({0, 900, 0, 0}))[1], 0);    // âm → kẹp 0
  EXPECT_EQ(decode_raw_command_esc_firmware(encode_raw_command({0, 300, 0, 0}))[1], 2817);
  EXPECT_EQ(decode_raw_command_esc_firmware(encode_raw_command({0, 100, 0, 0}))[1], 6400);
  EXPECT_EQ(decode_raw_command_esc_firmware(encode_raw_command({0, 50, 0, 0}))[1], 3200);
  EXPECT_EQ(decode_raw_command_esc_firmware(encode_raw_command({0, 256, 0, 0}))[1], 1);
  EXPECT_EQ(decode_raw_command_esc_firmware(encode_raw_command({0, 0, 0, 0})), (std::array<int, 4>{0, 0, 0, 0}));
}

TEST(DroneCan, SpinRefusesCommandsTheFirmwareWouldReadAsLarge) {
  for (int c : {50, 100, 300}) EXPECT_FALSE(single_motor_command(1, c)) << c;
  // Mọi cmd được chấp nhận: firmware đọc ra ≤ trần và chỉ ở đúng vị trí.
  for (int idx = 0; idx < 4; ++idx)
    for (int c = 1; c <= kSpinCmdMax; ++c)
      if (const auto cmd = single_motor_command(idx, c)) {
        const auto fw = decode_raw_command_esc_firmware(encode_raw_command(*cmd));
        for (int i = 0; i < 4; ++i) EXPECT_LE(fw[i], i == idx ? kSpinCmdMax : 0) << idx << " " << c;
      }
}

TEST(DroneCan, ArmingStatusMatchesPydronecan) {
  auto f = arming_status_frame(kArmingDisarmed, 126, 3);
  EXPECT_EQ(f.id, 0x10044c7eu);
  EXPECT_EQ(hex_of(f), "00c3");
  f = arming_status_frame(kArmingFullyArmed, 126, 3);
  EXPECT_EQ(hex_of(f), "ffc3");
}

TEST(DroneCan, RpmToRawCmdFollowsFirmwareMapping) {
  EXPECT_EQ(rpm_to_raw_cmd(0), 0);
  EXPECT_EQ(rpm_to_raw_cmd(-5), 0);
  EXPECT_EQ(rpm_to_raw_cmd(500), 1);       // > 0 nhưng dưới 1000: lệnh nhỏ nhất
  EXPECT_EQ(rpm_to_raw_cmd(1000), 1);
  EXPECT_EQ(rpm_to_raw_cmd(1856), 757);
  EXPECT_EQ(rpm_to_raw_cmd(3000), 1768);
  EXPECT_EQ(rpm_to_raw_cmd(20000), 8191);
  EXPECT_EQ(expected_power_pct(256), 3);   // đo 2026-12-01 trên M1–M4
  EXPECT_EQ(expected_power_pct(0), 0);
  EXPECT_EQ(expected_power_pct(757), 9);
  EXPECT_NEAR(raw_cmd_to_rpm(256), 1289.6, 0.5);
}
