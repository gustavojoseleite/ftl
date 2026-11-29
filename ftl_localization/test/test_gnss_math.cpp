// A matemática do gnss_odometry em C++, nos mesmos casos do antigo test_gnss_odometry.py e com os
// valores de referência da versão Python (geo.py do ftl_follower_pure_pursuit).
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "ftl_localization/gnss_math.hpp"

using ftl_localization::LocalFrame;
using ftl_localization::Quaternion;
using ftl_localization::StepGate;
using ftl_localization::Variances;
using ftl_localization::Vec3;
using ftl_localization::base_position;
using ftl_localization::horizontal_variances;
using ftl_localization::metres_per_degree;
using ftl_localization::valid_fix;
using ftl_localization::yaw_from_quaternion;

namespace
{

constexpr int8_t kNoFix = -1;  // sensor_msgs/NavSatStatus.STATUS_NO_FIX
constexpr int8_t kFix = 0;     // STATUS_FIX
constexpr uint8_t kUnknown = 0;         // NavSatFix.COVARIANCE_TYPE_UNKNOWN
constexpr uint8_t kDiagonalKnown = 2;   // COVARIANCE_TYPE_DIAGONAL_KNOWN

// Quaternion de um rumo e uma arfagem (nariz para baixo é positivo), como no teste Python.
Quaternion yaw_pitch(double yaw, double pitch = 0.0)
{
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  return Quaternion{-sy * sp, cy * sp, sy * cp, cy * cp};
}

}  // namespace

TEST(GnssMath, MetresPerDegreeMatchesThePythonSeries)
{
  const auto m = metres_per_degree(-20.9494);
  EXPECT_NEAR(m.first, 110716.35862822187, 1e-6);
  EXPECT_NEAR(m.second, 104005.39824657362, 1e-6);
}

TEST(GnssMath, LocalFrameIsEastNorthFromTheDatum)
{
  const LocalFrame frame(-20.9494, -48.4794);
  const auto en = frame.to_enu(-20.9494 - 0.002, -48.4794 + 0.001);
  EXPECT_NEAR(en.first, 104.00539824633123, 1e-6);
  EXPECT_NEAR(en.second, -221.432717256321, 1e-6);
}

TEST(GnssMath, YawFromQuaternion)
{
  EXPECT_NEAR(yaw_from_quaternion(yaw_pitch(0.7)), 0.7, 1e-12);
  EXPECT_NEAR(yaw_from_quaternion(yaw_pitch(-2.5)), -2.5, 1e-12);
}

TEST(GnssMath, InvalidFixesAreDropped)
{
  EXPECT_TRUE(valid_fix(kFix, -20.9494, -48.4794));
  EXPECT_FALSE(valid_fix(kNoFix, -20.9494, -48.4794));
  EXPECT_FALSE(valid_fix(kFix, std::numeric_limits<double>::quiet_NaN(), -48.4794));
  EXPECT_FALSE(valid_fix(kFix, 0.0, 0.0));
}

TEST(GnssMath, AntennaLeverFollowsTheHeading)
{
  auto b = base_position({10.0, 5.0}, yaw_pitch(0.0), Vec3{1.075, 0.0, 0.0});
  EXPECT_NEAR(b.first, 8.925, 1e-9);
  EXPECT_NEAR(b.second, 5.0, 1e-9);
  b = base_position({10.0, 5.0}, yaw_pitch(M_PI / 2), Vec3{1.075, 0.0, 0.0});
  EXPECT_NEAR(b.first, 10.0, 1e-9);
  EXPECT_NEAR(b.second, 3.925, 1e-9);
  b = base_position({0.0, 0.0}, yaw_pitch(0.0), Vec3{0.0, 0.2, 0.0});
  EXPECT_NEAR(b.first, 0.0, 1e-9);
  EXPECT_NEAR(b.second, -0.2, 1e-9);
}

TEST(GnssMath, AntennaHeightOnASlope)
{
  const double pitch = 6.6 * M_PI / 180.0;
  const auto b = base_position({0.0, 0.0}, yaw_pitch(0.0, pitch), Vec3{0.0, 0.0, 2.685});
  EXPECT_NEAR(b.first, -2.685 * std::sin(pitch), 1e-6);
  EXPECT_NEAR(b.second, 0.0, 1e-9);
}

TEST(GnssMath, CovarianceFromTheFixOrTheRtkDefault)
{
  std::array<double, 9> cov{};
  Variances v = horizontal_variances(cov, kUnknown, 0.02, 0.04);
  EXPECT_NEAR(v.east, 4e-4, 1e-12);
  EXPECT_NEAR(v.north, 4e-4, 1e-12);
  EXPECT_NEAR(v.up, 1.6e-3, 1e-12);
  cov = {0.01, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.03};
  v = horizontal_variances(cov, kDiagonalKnown, 0.02, 0.04);
  EXPECT_NEAR(v.east, 0.01, 1e-12);
  EXPECT_NEAR(v.north, 0.02, 1e-12);
  EXPECT_NEAR(v.up, 0.03, 1e-12);
  cov = {};  // conhecida mas zerada, como a do Gazebo: vale a do RTK
  v = horizontal_variances(cov, kDiagonalKnown, 0.02, 0.04);
  EXPECT_NEAR(v.east, 4e-4, 1e-12);
  EXPECT_NEAR(v.up, 1.6e-3, 1e-12);
  cov = {0.01, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.0};  // vertical nula: piso de 1e-6
  v = horizontal_variances(cov, kDiagonalKnown, 0.02, 0.04);
  EXPECT_NEAR(v.up, 1e-6, 1e-15);
}

TEST(GnssMath, StepGateDropsASingleJump)
{
  StepGate gate;
  std::vector<bool> out;
  for (int k = 0; k < 6; ++k) {
    const double y = k == 3 ? -19.3 : 0.15 * k;
    out.push_back(gate.accept(5.0 + 0.05 * k, -205.0, y));
  }
  EXPECT_EQ(out, (std::vector<bool>{true, true, true, false, true, true}));
}

TEST(GnssMath, StepGateAcceptsAJumpThatPersists)
{
  StepGate gate(20.0, 3);
  std::vector<bool> out{gate.accept(0.0, 0.0, 0.0)};
  for (int k = 1; k < 6; ++k) {
    out.push_back(gate.accept(0.05 * k, 50.0, 0.0));
  }
  EXPECT_EQ(out, (std::vector<bool>{true, false, false, false, true, true}));
}

TEST(GnssMath, StepGateClearLetsTheNextJumpThrough)
{
  StepGate gate;
  EXPECT_TRUE(gate.accept(0.0, 0.0, 0.0));
  gate.clear();
  EXPECT_TRUE(gate.accept(0.05, 30.0, 0.0));
  EXPECT_FALSE(gate.accept(0.10, std::numeric_limits<double>::quiet_NaN(), 0.0));
}
