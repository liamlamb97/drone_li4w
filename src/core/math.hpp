#pragma once
// Toán vector và quaternion tối thiểu cho bộ điều khiển.
// Quy ước: quaternion q quay vector từ hệ thân (FRD) sang hệ đất (NED).

#include <cmath>

namespace drone {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;  // m/s^2
constexpr double deg2rad(double d) { return d * kPi / 180.0; }
constexpr double rad2deg(double r) { return r * 180.0 / kPi; }

template <typename T>
constexpr T clamp(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }

struct Vec3 {
  double x = 0, y = 0, z = 0;

  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  Vec3 operator-() const { return {-x, -y, -z}; }
  Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }

  double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3& o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
  double norm() const { return std::sqrt(dot(*this)); }
  Vec3 normalized() const { double n = norm(); return n > 0 ? *this * (1.0 / n) : Vec3{}; }
  bool finite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z); }
};

// Góc Euler thứ tự ZYX (yaw, pitch, roll), rad. FRD: roll+ = nghiêng phải,
// pitch+ = ngóc mũi, yaw+ = quay phải.
struct Euler {
  double roll = 0, pitch = 0, yaw = 0;
};

struct Quat {
  double w = 1, x = 0, y = 0, z = 0;

  Quat operator*(const Quat& o) const {
    return {w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w};
  }
  Quat conj() const { return {w, -x, -y, -z}; }
  Quat normalized() const {
    double n = std::sqrt(w * w + x * x + y * y + z * z);
    return {w / n, x / n, y / n, z / n};
  }
  // Thân → đất.
  Vec3 rotate(const Vec3& v) const {
    Quat r = (*this) * Quat{0, v.x, v.y, v.z} * conj();
    return {r.x, r.y, r.z};
  }
  // Đất → thân.
  Vec3 rotate_inv(const Vec3& v) const { return conj().rotate(v); }

  static Quat from_euler(const Euler& e) {
    double cr = std::cos(e.roll / 2), sr = std::sin(e.roll / 2);
    double cp = std::cos(e.pitch / 2), sp = std::sin(e.pitch / 2);
    double cy = std::cos(e.yaw / 2), sy = std::sin(e.yaw / 2);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
  }
  Euler to_euler() const {
    Euler e;
    e.roll = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    e.pitch = std::asin(clamp(2 * (w * y - z * x), -1.0, 1.0));
    e.yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    return e;
  }
};

// Góc nghiêng tổng so với phương thẳng đứng, rad.
inline double tilt_of(const Euler& e) {
  return std::acos(clamp(std::cos(e.roll) * std::cos(e.pitch), -1.0, 1.0));
}

}  // namespace drone
