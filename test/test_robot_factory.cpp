#include <gtest/gtest.h>

#include "mock_robot.hpp"
#include "robot/robot_factory.hpp"
namespace modi_vr_teleop {
TEST(Factory, CreatesIndependentDrivers) {
  RobotFactory f;
  f.RegisterRobot("single", [] { return std::make_unique<MockRobot>(1, 6); });
  f.RegisterRobot("dual", [] { return std::make_unique<MockRobot>(); });
  auto single = f.CreateRobot("single");
  auto dual = f.CreateRobot("dual");
  EXPECT_EQ(single->GetDescription().joints.size(), 6u);
  EXPECT_EQ(dual->GetDescription().joints.size(), 14u);
}
TEST(Factory, RejectsDuplicatesAndMissingDrivers) {
  RobotFactory f;
  RobotFactory::Creator creator = [] { return std::make_unique<MockRobot>(); };
  f.RegisterRobot("test", creator);
  EXPECT_THROW(f.RegisterRobot("test", creator), std::invalid_argument);
  EXPECT_THROW(f.CreateRobot("bad"), std::invalid_argument);
  EXPECT_THROW(f.RegisterRobot("", creator), std::invalid_argument);
}

/** @brief 绑定只依赖 SDK 顺序、归属和限位，兼容交错关节和不同轴数。 */
TEST(Factory, BindArmsFromSdkLayout) {
  RobotDescription layout;
  layout.joints = {"a", "b", "c", "d", "e", "f"};
  const std::vector<double> lower(6, -1.), upper(6, 1.);
  layout.BindArms({"arm"}, {"tip"}, std::vector<std::string>(6, "arm"), lower,
                  upper, {{}, std::vector<double>(6, 15.)});
  ASSERT_EQ(layout.arms.size(), 1u);
  EXPECT_EQ(layout.arms.front().hand, "right");
  ASSERT_EQ(layout.arms.front().home.size(), 6u);
  EXPECT_NEAR(layout.arms.front().home.back(), std::acos(-1.) / 12., 1.e-9);
  const std::vector<std::string> owners{"one", "two", "one",
                                        "two", "two", "two"};
  layout.BindArms({"one", "two"}, {"tip1", "tip2"}, owners, lower, upper,
                  {{0., 70.}, {0., 10., 20., 30.}});
  ASSERT_EQ(layout.arms.size(), 2u);
  EXPECT_EQ(layout.arms[0].hand, "left");
  EXPECT_EQ(layout.arms[1].hand, "right");
  EXPECT_EQ(layout.arms[0].joint_indices, (std::vector<std::size_t>{0, 2}));
  EXPECT_TRUE(layout.arms[0].home.empty());
  EXPECT_EQ(layout.arms[1].home.size(), 4u);
  layout.BindArms({"one", "two"}, {"tip1", "tip2"}, owners, lower, upper,
                  {{0., 0.}, {1.}});
  EXPECT_TRUE(layout.arms[1].home.empty());
  EXPECT_THROW(layout.BindArms({"one"}, {"tip"}, owners, lower, upper, {}),
               std::invalid_argument);
  EXPECT_THROW(
      layout.BindArms({"one", "two"}, {"tip", "tip"}, owners, lower, upper, {}),
      std::invalid_argument);
}

TEST(GripperConfig, AcceptsBothModesAndRejectsInvalidSettings) {
  GripperConfig config;
  EXPECT_EQ(config.mode, "position");
  EXPECT_EQ(config.frequency_hz, 20.);
  EXPECT_NO_THROW(config.Validate());
  config.position_speed = 100;
  EXPECT_THROW(config.Validate(), std::invalid_argument);
  config.position_force = 100;
  EXPECT_NO_THROW(config.Validate());
  config.min_opening = 100;
  EXPECT_THROW(config.Validate(), std::invalid_argument);
  config.min_opening = 1;
  config.mode = "force";
  config.force_gf = 50;
  config.continuous = true;
  EXPECT_NO_THROW(config.Validate());
  config.force_gf = 49;
  EXPECT_THROW(config.Validate(), std::invalid_argument);
  config.force_gf = 1000;
  config.release_speed = 101;
  EXPECT_THROW(config.Validate(), std::invalid_argument);
  config.release_speed = 100;
  config.release_threshold = config.press_threshold;
  EXPECT_THROW(config.Validate(), std::invalid_argument);
  config.release_threshold = .1;
  EXPECT_NO_THROW(config.Validate());
  config.mode = "invalid";
  EXPECT_THROW(config.Validate(), std::invalid_argument);
}
}  // namespace modi_vr_teleop
