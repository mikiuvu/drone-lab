/**
 * @file gyro_yaw_increment_test.cpp
 * @brief GyroYawIncrement 的独立物理参照测试。
 * @note 参照不依赖被测的逆欧拉公式：固定姿态用例由正向欧拉角速度关系生成机体角速度，
 *       全 3D 轨迹用四元数指数映射积分后由旋转矩阵反解欧拉 yaw 作为对照。
 */
#include "gyro_yaw_increment.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>

#include <Eigen/Core>

namespace {

constexpr double kPi = 3.14159265358979323846;

using companion::GyroYawIncrement;
using Sample = GyroYawIncrement::Sample;

int g_checks = 0;
int g_failures = 0;

void Check(bool ok, const char* what) {
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::printf("FAIL: %s\n", what);
  }
}

void CheckNear(double got, double want, double tol, const char* what) {
  ++g_checks;
  if (!(std::fabs(got - want) <= tol)) {
    ++g_failures;
    std::printf("FAIL: %s got=%.15g want=%.15g diff=%.3g tol=%.3g\n", what, got, want,
                std::fabs(got - want), tol);
  }
}

Sample MakeSample(uint64_t us, double wx, double wy, double wz, double roll, double pitch) {
  Sample s;
  s.source_us = us;
  s.angular_velocity_flu_rad_s = Eigen::Vector3d(wx, wy, wz);
  s.roll_flu_rad = roll;
  s.pitch_flu_rad = pitch;
  s.rate_valid = true;
  s.attitude_valid = true;
  return s;
}

// 正向 ZYX 欧拉角速度关系：由欧拉角速率求机体 FLU 角速度。
Eigen::Vector3d BodyRateFromEulerRates(double roll, double pitch, double roll_dot, double pitch_dot,
                                       double yaw_dot) {
  const double sr = std::sin(roll), cr = std::cos(roll);
  const double sp = std::sin(pitch), cp = std::cos(pitch);
  return Eigen::Vector3d(roll_dot - yaw_dot * sp, pitch_dot * cr + yaw_dot * cp * sr,
                         -pitch_dot * sr + yaw_dot * cp * cr);
}

struct Quat {
  double w, x, y, z;
};

Quat QuatMul(const Quat& a, const Quat& b) {
  return Quat{a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
              a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
              a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
              a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

// 旋转矢量到四元数的指数映射。
Quat QuatFromRotVec(const Eigen::Vector3d& v) {
  const double theta = v.norm();
  if (theta < 1e-12) return Quat{1.0, 0.5 * v.x(), 0.5 * v.y(), 0.5 * v.z()};
  const double half = 0.5 * theta;
  const double s = std::sin(half) / theta;
  return Quat{std::cos(half), s * v.x(), s * v.y(), s * v.z()};
}

void QuatToMatrix(const Quat& q, double R[3][3]) {
  const double w = q.w, x = q.x, y = q.y, z = q.z;
  R[0][0] = 1 - 2 * (y * y + z * z);
  R[0][1] = 2 * (x * y - z * w);
  R[0][2] = 2 * (x * z + y * w);
  R[1][0] = 2 * (x * y + z * w);
  R[1][1] = 1 - 2 * (x * x + z * z);
  R[1][2] = 2 * (y * z - x * w);
  R[2][0] = 2 * (x * z - y * w);
  R[2][1] = 2 * (y * z + x * w);
  R[2][2] = 1 - 2 * (x * x + y * y);
}

// 由旋转矩阵反解 ZYX 欧拉角，与逆欧拉角速度公式无关。
void EulerZyxFromQuat(const Quat& q, double* roll, double* pitch, double* yaw) {
  double R[3][3];
  QuatToMatrix(q, R);
  *pitch = std::asin(-R[2][0]);
  *roll = std::atan2(R[2][1], R[2][2]);
  *yaw = std::atan2(R[1][0], R[0][0]);
}

void TestLevelYawRotation() {
  GyroYawIncrement inc;
  const double yaw_dot = 0.8;
  const uint64_t dt_us = 5000;
  const int steps = 400;  // 2.0 s
  double sum = 0.0;
  for (int k = 0; k <= steps; ++k) {
    const uint64_t us = 1000000 + static_cast<uint64_t>(k) * dt_us;
    const auto d = inc.add(MakeSample(us, 0.0, 0.0, yaw_dot, 0.0, 0.0));
    if (k == 0) {
      Check(!d.has_value(), "level: first sample returns nullopt");
    } else {
      Check(d.has_value(), "level: subsequent samples carry a value");
      sum += *d;
    }
  }
  const double expected = yaw_dot * static_cast<double>(steps) * dt_us * 1e-6;
  std::printf("INFO level_yaw: sum=%.12f expected=%.12f err=%.3e\n", sum, expected,
              std::fabs(sum - expected));
  CheckNear(sum, expected, 1e-9, "level: integrated yaw increment");
}

void TestFixedTiltConstantYaw() {
  GyroYawIncrement inc;
  const double roll = 0.3, pitch = 0.2, yaw_dot = 0.5;
  const Eigen::Vector3d w = BodyRateFromEulerRates(roll, pitch, 0.0, 0.0, yaw_dot);
  const uint64_t dt_us = 4000;
  const int steps = 300;
  double sum = 0.0;
  for (int k = 0; k <= steps; ++k) {
    const uint64_t us = 2000000 + static_cast<uint64_t>(k) * dt_us;
    const auto d = inc.add(MakeSample(us, w.x(), w.y(), w.z(), roll, pitch));
    if (d.has_value()) sum += *d;
  }
  const double expected = yaw_dot * static_cast<double>(steps) * dt_us * 1e-6;
  std::printf("INFO fixed_tilt: sum=%.12f expected=%.12f err=%.3e\n", sum, expected,
              std::fabs(sum - expected));
  CheckNear(sum, expected, 1e-9, "fixed tilt: integrated yaw increment");
}

const Eigen::Vector3d kOmega3d(double t) {
  return Eigen::Vector3d(0.4 * std::sin(1.1 * t), 0.5 * std::cos(0.7 * t) + 0.2,
                         0.6 + 0.3 * std::sin(0.9 * t));
}

// 以 dt 采样 2 s 的 3D 轨迹：四元数指数映射积分给出独立 yaw 参照，返回累积增量与参照。
void Run3dTrajectory(double dt, int steps, double* sum, double* reference_yaw) {
  Quat q{1.0, 0.0, 0.0, 0.0};
  double prev_yaw = 0.0;
  bool have_prev = false;
  double total = 0.0;
  *sum = 0.0;
  GyroYawIncrement inc;
  const uint64_t t0_us = 3000000;

  for (int k = 0; k <= steps; ++k) {
    const double t = static_cast<double>(k) * dt;
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    EulerZyxFromQuat(q, &roll, &pitch, &yaw);

    const uint64_t us = t0_us + static_cast<uint64_t>(std::llround(t * 1e6));
    const Eigen::Vector3d w = kOmega3d(t);
    const auto d = inc.add(MakeSample(us, w.x(), w.y(), w.z(), roll, pitch));
    if (d.has_value()) *sum += *d;

    if (have_prev) {
      double dy = yaw - prev_yaw;
      while (dy > kPi) dy -= 2 * kPi;
      while (dy < -kPi) dy += 2 * kPi;
      total += dy;
    }
    prev_yaw = yaw;
    have_prev = true;

    if (k < steps) {
      const Eigen::Vector3d w_mid = 0.5 * (kOmega3d(t) + kOmega3d(t + dt));
      q = QuatMul(q, QuatFromRotVec(w_mid * dt));
      const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
      q.w /= n;
      q.x /= n;
      q.y /= n;
      q.z /= n;
    }
  }
  *reference_yaw = total;
}

void Test3dQuaternionReference() {
  struct Case {
    double dt;
    int steps;
    const char* label;
  };
  // 同一 2 s 轨迹在 2 kHz、100 Hz（HIGHRES 量级）与 50 Hz 下对照。
  const Case cases[] = {{0.0005, 4000, "2kHz"}, {0.01, 200, "100Hz"}, {0.02, 100, "50Hz"}};
  for (const Case& c : cases) {
    double sum = 0.0, reference = 0.0;
    Run3dTrajectory(c.dt, c.steps, &sum, &reference);
    const double err = std::fabs(sum - reference);
    std::printf("INFO 3d_quat %s dt=%.4f: sum=%.9f reference=%.9f err=%.3e\n", c.label, c.dt,
                sum, reference, err);
    char what[96];
    std::snprintf(what, sizeof(what), "3d %s: increment integral vs quaternion yaw reference",
                  c.label);
    CheckNear(sum, reference, 3e-3, what);
    Check(std::fabs(reference) > 0.5, "3d: reference yaw moves appreciably");
  }
}

void TestYawWrapCrossing() {
  GyroYawIncrement inc;
  const double yaw_dot = 2.0;
  const uint64_t dt_us = 5000;
  const int steps = 400;
  double sum = 0.0;
  bool all_positive = true;
  bool any = false;
  for (int k = 0; k <= steps; ++k) {
    const uint64_t us = 4000000 + static_cast<uint64_t>(k) * dt_us;
    const auto d = inc.add(MakeSample(us, 0.0, 0.0, yaw_dot, 0.0, 0.0));
    if (d.has_value()) {
      sum += *d;
      any = true;
      if (*d <= 0.0) all_positive = false;
    }
  }
  const double expected = yaw_dot * static_cast<double>(steps) * dt_us * 1e-6;
  std::printf("INFO wrap: sum=%.9f expected=%.9f (window spans %.3f rad)\n", sum, expected,
              expected);
  Check(expected > kPi, "wrap: test window really crosses pi");
  CheckNear(sum, expected, 1e-9, "wrap: integrated increment spans past pi");
  Check(any && all_positive, "wrap: increments stay positive across pi");
}

void TestInvalidBreaksAnchor() {
  GyroYawIncrement inc;
  Check(!inc.add(MakeSample(1000000, 0, 0, 0.5, 0, 0)).has_value(), "invalid: anchor nullopt");
  Check(inc.anchor_valid(), "invalid: anchor established");
  Check(inc.add(MakeSample(1010000, 0, 0, 0.5, 0, 0)).has_value(), "invalid: step before fault");

  Sample bad = MakeSample(1020000, 0, 0, 0.5, 0, 0);
  bad.rate_valid = false;
  Check(!inc.add(bad).has_value(), "invalid: missing-rate sample nullopt");
  Check(!inc.anchor_valid(), "invalid: missing rate breaks anchor");
  Check(inc.last_seen_us() == 1020000, "invalid: forward invalid advances last_seen");

  Check(!inc.add(MakeSample(1030000, 0, 0, 0.5, 0, 0)).has_value(), "invalid: reanchor nullopt");
  Check(inc.anchor_valid(), "invalid: anchor restored");
  const auto resumed = inc.add(MakeSample(1040000, 0, 0, 0.5, 0, 0));
  Check(resumed.has_value(), "invalid: integration resumes after reanchor");
  CheckNear(*resumed, 0.5 * 0.01, 1e-12, "invalid: resumed step spans only 10 ms");
}

void TestTimestampOrdering() {
  GyroYawIncrement inc;
  inc.add(MakeSample(1000000, 0, 0, 0.5, 0, 0));
  const auto s1 = inc.add(MakeSample(1020000, 0, 0, 0.5, 0, 0));
  Check(s1.has_value(), "order: normal forward step has value");
  const uint64_t seen = inc.last_seen_us();

  const auto dup = inc.add(MakeSample(1020000, 0, 0, 0.5, 0, 0));
  Check(!dup.has_value(), "order: duplicate timestamp nullopt");
  Check(inc.last_seen_us() == seen && inc.anchor_valid(),
        "order: duplicate leaves anchor and last_seen unchanged");

  const auto ooo = inc.add(MakeSample(1010000, 0, 0, 0.5, 0, 0));
  Check(!ooo.has_value() && inc.last_seen_us() == seen, "order: out-of-order ignored");

  const auto zero = inc.add(MakeSample(0, 0, 0, 0.5, 0, 0));
  Check(!zero.has_value() && inc.last_seen_us() == seen, "order: zero timestamp ignored");

  const auto next = inc.add(MakeSample(1030000, 0, 0, 0.5, 0, 0));
  Check(next.has_value(), "order: next forward sample integrates");
  CheckNear(*next, 0.5 * 0.01, 1e-12, "order: gap measured from last accepted anchor");
}

void TestGapReanchor() {
  GyroYawIncrement inc;
  inc.add(MakeSample(1000000, 0, 0, 0.5, 0, 0));
  Check(!inc.add(MakeSample(1150000, 0, 0, 0.5, 0, 0)).has_value(), "gap: 150 ms nullopt");
  Check(inc.anchor_valid(), "gap: reanchored at far sample");
  const auto after = inc.add(MakeSample(1170000, 0, 0, 0.5, 0, 0));
  CheckNear(*after, 0.5 * 0.02, 1e-12, "gap: no integration across the gap");

  GyroYawIncrement edge;
  edge.add(MakeSample(2000000, 0, 0, 0.5, 0, 0));
  const auto exactly = edge.add(MakeSample(2100000, 0, 0, 0.5, 0, 0));
  Check(exactly.has_value(), "gap: exactly 100 ms accepted");
  CheckNear(*exactly, 0.5 * 0.1, 1e-12, "gap: 100 ms step integrates");
}

void TestNearNinetyPitch() {
  GyroYawIncrement inc;
  inc.add(MakeSample(1000000, 0, 0, 0.5, 0, 0));
  const auto d = inc.add(MakeSample(1010000, 0, 0, 0.5, 0.0, kPi / 2 - 1e-4));
  Check(!d.has_value(), "near90: near-singular pitch nullopt");
  Check(!inc.anchor_valid(), "near90: breaks anchor");
  const auto ok = inc.add(MakeSample(1020000, 0, 0, 0.5, 0, 0));
  Check(!ok.has_value() && inc.anchor_valid(), "near90: reanchor on next valid");
}

void TestStationaryZeroHasValue() {
  GyroYawIncrement inc;
  Check(!inc.add(MakeSample(1000000, 0, 0, 0, 0.05, -0.1)).has_value(),
        "stationary: anchor nullopt");
  const auto d = inc.add(MakeSample(1020000, 0, 0, 0, 0.05, -0.1));
  Check(d.has_value() && *d == 0.0, "stationary: zero increment carries a value");
}

void TestReset() {
  GyroYawIncrement inc;
  inc.add(MakeSample(1000000, 0, 0, 0.5, 0, 0));
  inc.add(MakeSample(1010000, 0, 0, 0.5, 0, 0));
  Check(inc.anchor_valid() && inc.last_seen_us() != 0, "reset: state present before reset");
  inc.reset();
  Check(!inc.anchor_valid() && inc.last_seen_us() == 0, "reset: clears anchor and last_seen");
  Check(!inc.add(MakeSample(1000000, 0, 0, 0.5, 0, 0)).has_value(), "reset: next sample reanchors");
}

void TestOverflowKeepsFinite() {
  // 有限输入、速率运算溢出：roll=pi/4、pitch=0、wy=wz=1.6e308 使分子溢出为 inf。
  GyroYawIncrement inc;
  double sum = 0.0;
  const auto a0 = inc.add(MakeSample(1000000, 0, 0, 0.5, 0, 0));
  if (a0) sum += *a0;
  const auto rate_overflow = inc.add(MakeSample(1010000, 0.0, 1.6e308, 1.6e308, kPi / 4, 0.0));
  Check(!rate_overflow.has_value(), "overflow: rate overflow nullopt");
  Check(!inc.anchor_valid(), "overflow: rate overflow breaks anchor");
  Check(std::isfinite(sum), "overflow: accumulated output stays finite");

  // 有限输入、增量运算溢出：两帧 wz=1e308、pitch=0、dt=100 ms 使 0.5*(1e308+1e308) 溢出。
  GyroYawIncrement inc2;
  inc2.add(MakeSample(2000000, 0, 0, 1e308, 0, 0));
  const auto inc_overflow = inc2.add(MakeSample(2100000, 0, 0, 1e308, 0, 0));
  Check(!inc_overflow.has_value(), "overflow: increment overflow nullopt");
  Check(!inc2.anchor_valid(), "overflow: increment overflow breaks anchor");

  const auto re = inc2.add(MakeSample(2200000, 0, 0, 0.5, 0, 0));
  Check(!re.has_value() && inc2.anchor_valid(), "overflow: reanchor after overflow");
  const auto ok = inc2.add(MakeSample(2300000, 0, 0, 0.5, 0, 0));
  Check(ok.has_value() && std::isfinite(*ok), "overflow: integration resumes finite");
}

}  // namespace

int main() {
  TestLevelYawRotation();
  TestFixedTiltConstantYaw();
  Test3dQuaternionReference();
  TestYawWrapCrossing();
  TestInvalidBreaksAnchor();
  TestTimestampOrdering();
  TestGapReanchor();
  TestNearNinetyPitch();
  TestStationaryZeroHasValue();
  TestReset();
  TestOverflowKeepsFinite();

  std::printf("\nchecks=%d failures=%d\n", g_checks, g_failures);
  std::printf("RESULT: %s\n", g_failures == 0 ? "PASS" : "FAIL");
  return g_failures == 0 ? 0 : 1;
}
