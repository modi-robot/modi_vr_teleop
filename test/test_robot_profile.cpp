#include <gtest/gtest.h>
#include <unistd.h>

#include <fstream>

#include "communication/quest_protocol.hpp"
#include "robot/drivers/ros2_control_interface/robot_profile.hpp"

namespace modi_vr_teleop {
namespace {
struct ProfileTest : testing::Test {
  const std::string path =
      "/tmp/vr-profile-" + std::to_string(getpid()) + ".yaml";
  void TearDown() override { std::remove(path.c_str()); }
  std::string profile = R"(model: example
frame: root
frequency_hz: 200
controller_manager: /test/manager
fake: {hardware: fake, target: /sim/t, state: /sim/s}
real: {hardware: motor, target: /rt/t, state: /rt/s}
arms:
  - name: arm_a
    hand: right
    tcp: {real: wrist, fake: tip}
    joints: [a, b, c, d, e, f]
    home_deg: [10, 5, 0, 0, 0, -10]
    gripper: {action: /sim/tool, open: 1, closed: -1}
)";
  RobotProfile load(bool real = false, const char* side = "both",
                    bool grip = false) {
    std::ofstream(path) << profile;
    const auto access =
        real ? Ros2Access::Parse("1", side, "/file", "1", grip) : Ros2Access{};
    return RobotProfile::Load(path, access, grip);
  }
};

TEST_F(ProfileTest, HeadsetOnlyOffersConfiguredControls) {
  const auto model = load(false, "both", true).model;
  const auto data = QuestProtocol::Encode(TeleopStatus{}, model);
  EXPECT_TRUE(data["gripper_enabled"].asBool());
  EXPECT_FALSE(data["left_enabled"].asBool());
  EXPECT_FALSE(data["left_home_enabled"].asBool());
  EXPECT_TRUE(data["right_enabled"].asBool());
  EXPECT_TRUE(data["right_home_enabled"].asBool());
  EXPECT_FALSE(data["real_control"].asBool());
}

TEST_F(ProfileTest, OneRightArmSixJointsAndCalibration) {
  auto p = load(false, "both", true);
  ASSERT_EQ(p.model.arms.size(), 1u);
  EXPECT_EQ(p.model.joints.size(), 6u);
  EXPECT_EQ(p.slots[0], 1u);
  EXPECT_EQ(p.model.arms[0].end_effector, "tip");
  EXPECT_EQ(p.model.arms[0].joint_indices.back(), 5u);
  EXPECT_EQ(p.model.arms[0].home.size(), 6u);
  EXPECT_NEAR(p.model.arms[0].home.back(), -0.1745329252, 1.e-9);
  EXPECT_DOUBLE_EQ(p.grippers[0].position(75.), .5);
  EXPECT_THROW(load(true, "left"), std::invalid_argument);
  const auto real = load(true, "right");
  EXPECT_EQ(real.model.arms[0].end_effector, "wrist");
  EXPECT_NE(real.target, p.target);
  EXPECT_NE(real.state, p.state);
  EXPECT_TRUE(real.model.real_control);
  EXPECT_TRUE(p.model.relative_hand_pose);
  EXPECT_TRUE(real.model.relative_hand_pose);
  EXPECT_EQ(real.model.arms[0].home, p.model.arms[0].home);
}
TEST_F(ProfileTest, AccessIsByHandAndLayoutIsByJointOrder) {
  profile += R"(  - name: arm_b
    hand: left
    tcp: {real: flange, fake: sim_flange}
    joints: [j1, j2, j3]
    home_deg: [0, 10, -20]
)";
  const auto p = load(true, "left");
  EXPECT_EQ(p.model.joints.size(), 9u);
  EXPECT_FALSE(p.model.arms[0].input_enabled);
  EXPECT_TRUE(p.model.arms[0].home.empty());
  EXPECT_TRUE(p.model.arms[1].input_enabled);
  EXPECT_EQ(p.model.arms[1].joint_indices.front(), 6u);
  EXPECT_EQ(p.model.arms[1].home.size(), 3u);
  EXPECT_EQ(p.slots[1], 0u);
}
TEST_F(ProfileTest, RequiresExactlyOneMatchingActiveComponent) {
  struct Hw {
    std::string name;
    struct {
      std::string label;
    } state;
  };
  auto p = load(true);
  std::vector<Hw> hw;
  EXPECT_FALSE(p.matches(hw));
  hw.push_back({"fake", {"active"}});
  EXPECT_FALSE(p.matches(hw));
  EXPECT_TRUE(load().matches(hw));
  hw.front().name = "motor";
  EXPECT_TRUE(p.matches(hw));
  hw.front().state.label = "inactive";
  EXPECT_FALSE(p.matches(hw));
  hw.front().state.label = "active";
  hw.push_back(hw.front());
  EXPECT_FALSE(p.matches(hw));
}
TEST_F(ProfileTest, RejectsModelMismatch) {
  const auto orig = profile;
  for (const auto& pair : std::vector<std::pair<std::string, std::string>>{
           {"a, b", "b, b"},
           {"a, b", "a"},
           {"-10]", ".nan]"},
           {"right", "other"},
           {"/sim/t", "/rt/t"},
           {"hardware: fake", "hardware: motor"}}) {
    profile = orig;
    profile.replace(profile.find(pair.first), pair.first.size(), pair.second);
    EXPECT_THROW(load(), std::invalid_argument);
  }
}
}  // namespace
}  // namespace modi_vr_teleop
