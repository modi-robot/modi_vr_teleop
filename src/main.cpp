#include <ament_index_cpp/get_package_share_directory.hpp>
#include <iostream>

#ifdef BUILD_MODI_SDK_DRIVER
#include "robot/drivers/modi_sdk/modi_robot.hpp"
#endif
#include "vr_teleop_node.hpp"
int main(int argc, char** argv) {
  try {
    const auto root =
        ament_index_cpp::get_package_share_directory("modi_vr_teleop");
    const auto config = root + "/config/vr_teleop.yaml";
    // 将包内默认值放在用户参数之前，使命令行覆盖按预期生效。
    std::vector<const char*> args{argv[0], "--ros-args", "--params-file",
                                  config.c_str()};
    args.push_back("--");
    args.insert(args.end(), argv + 1, argv + argc);
    rclcpp::init(static_cast<int>(args.size()), args.data());
    modi_vr_teleop::RobotFactory factory;
#ifdef BUILD_MODI_SDK_DRIVER
    factory.RegisterRobot(
        "modi_sdk", [] { return std::make_unique<modi_vr_teleop::ModiRobot>(); });
#endif
    rclcpp::spin(
        std::make_shared<modi_vr_teleop::VrTeleopNode>(factory, root + "/web"));
    if (rclcpp::ok()) rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "遥操作退出，" << e.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
