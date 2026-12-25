#include <gtest/gtest.h>

#include "control/one_euro_pose_filter.hpp"
#include "control/pose_mapper.hpp"
#include "robot/servo_line_target.hpp"

namespace modi_vr_teleop {
TEST(Mapping, RotationScaleMultipliesTheWristAngle) {
  for (bool precision : {false, true}) {
    PoseMapper mapper;
    ControllerSample sample;
    sample.precision = precision;
    mapper.Engage(sample, 0, {1., 1.3});
    sample.pose.rotate(Eigen::AngleAxisd(.1, Eigen::Vector3d::UnitX()));
    const auto goal = mapper.Advance(sample);
    EXPECT_NEAR(Eigen::AngleAxisd(goal.linear()).angle(),
                precision ? .0325 : .13, 1e-9);
    EXPECT_TRUE(mapper.Advance(sample).isApprox(goal));
  }
}
TEST(Mapping, UnitRotationScalePreservesAngle) {
  PoseMapper mapper;
  ControllerSample sample;
  ControlConfig config;
  config.rotation_scale = 1.;
  mapper.Engage(sample, 0, config);
  sample.pose.rotate(Eigen::AngleAxisd(.15, Eigen::Vector3d::UnitY()));
  const auto goal = mapper.Advance(sample);
  EXPECT_NEAR(Eigen::AngleAxisd(goal.linear()).angle(), .15, 1e-9);
}
TEST(Mapping, NoJumpAndAbsorbsExcess) {
  PoseMapper m;
  ControllerSample s;
  Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
  p.translation().y() = .25;
  m.Engage(s, 0, {});
  ServoLineTarget world;
  world.Reset(p);
  EXPECT_TRUE(world.Resolve(m.Advance(s), p).isApprox(p));
  s.pose.translation().z() = -.3;
  const auto delta = m.Advance(s);
  EXPECT_NEAR(delta.translation().x(), .3, 1e-8);
  EXPECT_NEAR(world.Resolve(delta, p).translation().x(), .09, 1e-8);
  s.pose.translation().z() += .01;
  EXPECT_NEAR(world.Resolve(m.Advance(s), p).translation().x(), .08, 1e-8);
}
TEST(Mapping, HeadYawAndPrecision) {
  PoseMapper m;
  ControllerSample s;
  s.precision = true;
  m.Engage(s, std::acos(-1.) / 2, {});
  s.pose.translation().x() = -.08;
  EXPECT_NEAR(m.Advance(s).translation().x(), .02, 1e-8);
}
TEST(Mapping, ShortArcAcrossPi) {
  PoseMapper m;
  ControllerSample s;
  s.pose.linear() =
      Eigen::AngleAxisd(3.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
  m.Engage(s, 0, {1., 1.3});
  s.pose.linear() =
      Eigen::AngleAxisd(-3.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
  auto q = Eigen::AngleAxisd(m.Advance(s).linear());
  EXPECT_NEAR(q.angle(), 1.3 * (2 * std::acos(-1.) - 6.2), 1e-8);
  EXPECT_NEAR(q.axis().z(), 1, 1e-8);
}
TEST(Mapping, LimitsRotationAndReverses) {
  PoseMapper m;
  ControllerSample s;
  const auto p = s.pose;
  ServoLineTarget world;
  world.Reset(p);
  m.Engage(s, 0, {1., 1.3});
  s.pose.rotate(Eigen::AngleAxisd(1., Eigen::Vector3d::UnitX()));
  EXPECT_NEAR(Eigen::AngleAxisd(world.Resolve(m.Advance(s), p).linear()).angle(), .4, 1e-9);
  s.pose.rotate(Eigen::AngleAxisd(-.1, Eigen::Vector3d::UnitX()));
  EXPECT_NEAR(Eigen::AngleAxisd(world.Resolve(m.Advance(s), p).linear()).angle(), .27, 1e-9);
}

TEST(Mapping, WorldRealignmentKeepsTheHandIncrementInWorldAxes) {
  ServoLineTarget world;
  Eigen::Isometry3d measured = Eigen::Isometry3d::Identity();
  measured.translation() << .5, -.3, .6;
  measured.rotate(Eigen::AngleAxisd(.5, Eigen::Vector3d::UnitX()));
  world.Reset(measured);
  Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
  delta.translation().z() = .12;
  delta.rotate(Eigen::AngleAxisd(.8, Eigen::Vector3d::UnitZ()));
  world.Resolve(delta, measured);
  world.Align(measured);
  const auto turn = Eigen::AngleAxisd(-.05, Eigen::Vector3d::UnitY());
  delta.linear() = turn * delta.linear();
  delta.translation().z() -= .01;
  const auto goal = world.Resolve(delta, measured);
  EXPECT_TRUE(goal.linear().isApprox(turn * measured.linear()));
  EXPECT_TRUE(goal.translation().isApprox(measured.translation() -
                                          .01 * Eigen::Vector3d::UnitZ()));
}

TEST(Mapping, DistinctXrFramesCanShareALocalTimestamp) {
  OneEuroPoseFilter queued, regular;
  const auto stamp = std::chrono::steady_clock::time_point{};
  Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
  queued.Reset(p, stamp);
  regular.Reset(p, stamp);
  p.translation().x() = .02;
  auto q = p;
  ASSERT_TRUE(queued.Apply(p, stamp, {}, .014));
  ASSERT_TRUE(regular.Apply(q, stamp + std::chrono::milliseconds(14), {}));
  EXPECT_GT(p.translation().x(), 0.);
  EXPECT_TRUE(p.isApprox(q));
  p.translation().x() = .04;
  ASSERT_TRUE(queued.Apply(p, stamp, {}, 0.));
  EXPECT_TRUE(p.isApprox(q));
}
}  // namespace modi_vr_teleop
