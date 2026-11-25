#include "app/logger.hpp"

#include <chrono>
#include <stdexcept>

namespace drone {

Logger::Logger(const std::string& path) {
  file_ = std::fopen(path.c_str(), "w");
  if (!file_) throw std::runtime_error("không mở được file log: " + path);
  std::fputs(header(), file_);
  thread_ = std::thread([this] { run(); });
}

Logger::~Logger() {
  stop_.store(true);
  if (thread_.joinable()) thread_.join();
  if (file_) std::fclose(file_);
}

bool Logger::push(const LogRow& row) {
  const std::size_t head = head_.load(std::memory_order_relaxed);
  const std::size_t next = (head + 1) % kCapacity;
  if (next == tail_.load(std::memory_order_acquire)) {
    dropped_.fetch_add(1);
    return false;
  }
  buf_[head] = row;
  head_.store(next, std::memory_order_release);
  return true;
}

void Logger::run() {
  while (true) {
    const bool stopping = stop_.load();
    std::size_t tail = tail_.load(std::memory_order_relaxed);
    const std::size_t head = head_.load(std::memory_order_acquire);
    while (tail != head) {
      write_row(file_, buf_[tail]);
      tail = (tail + 1) % kCapacity;
      tail_.store(tail, std::memory_order_release);
    }
    if (stopping) break;  // đã xả hết những gì đẩy vào trước khi dừng
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::fflush(file_);
}

const char* Logger::header() {
  return "t,state,imu_ok,imu_fault,loop_fault,"
         "gx,gy,gz,ax,ay,az,roll,pitch,yaw,"
         "range_new,alt_valid,alt,vz,h_sp,vz_sp,"
         "link_ok,climb,roll_sp,pitch_sp,yaw_rate_sp,arm_combo,kill,"
         "rate_sp_x,rate_sp_y,rate_sp_z,u_x,u_y,u_z,collective,m0,m1,m2,m3,cycle_s,"
         "true_roll,true_pitch,true_yaw,true_alt\n";
}

void Logger::write_row(std::FILE* f, const LogRow& r) {
  const CycleRecord& c = r.c;
  std::fprintf(f,
               "%.4f,%s,%d,%d,%d,"
               "%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,"
               "%d,%d,%.4f,%.4f,%.4f,%.4f,"
               "%d,%.4f,%.5f,%.5f,%.5f,%d,%d,"
               "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,"
               "%.5f,%.5f,%.5f,%.4f\n",
               c.t, to_string(c.state), c.imu_ok, c.imu_fault, c.loop_fault,
               c.imu.gyro.x, c.imu.gyro.y, c.imu.gyro.z, c.imu.accel.x, c.imu.accel.y, c.imu.accel.z,
               c.att.roll, c.att.pitch, c.att.yaw,
               c.range_new, c.alt.valid, c.alt.h, c.alt.vz, c.h_sp, c.vz_sp,
               c.pilot.link_ok, c.pilot.climb, c.pilot.roll_sp, c.pilot.pitch_sp,
               c.pilot.yaw_rate_sp, c.pilot.arm_combo, c.pilot.kill,
               c.rate_sp.x, c.rate_sp.y, c.rate_sp.z, c.u.x, c.u.y, c.u.z, c.collective,
               c.thrust[0], c.thrust[1], c.thrust[2], c.thrust[3], c.cycle_s,
               r.truth.att.roll, r.truth.att.pitch, r.truth.att.yaw, r.truth.alt);
}

}  // namespace drone
