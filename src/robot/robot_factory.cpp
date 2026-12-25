#include "robot/robot_factory.hpp"

#include <stdexcept>
#include <thread>
namespace modi_vr_teleop {
RobotInterface::~RobotInterface() = default;

void RobotInterface::WaitForControlCycle() {
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
}

void RobotFactory::RegisterRobot(const std::string& driver,
                                 const Creator& creator) {
  if (driver.empty() || !creator || !creators_.emplace(driver, creator).second)
    throw std::invalid_argument("驱动名称为空、重复或创建函数无效 " + driver);
}
std::unique_ptr<RobotInterface> RobotFactory::CreateRobot(
    const std::string& driver) const {
  const auto it = creators_.find(driver);
  if (it == creators_.end()) {
    std::string message = "未知机器人驱动 " + driver + "，可用驱动";
    for (const auto& entry : creators_) message += " " + entry.first;
    throw std::invalid_argument(message);
  }
  auto result = it->second();
  if (!result) throw std::runtime_error("驱动创建失败 " + driver);
  return result;
}
}  // namespace modi_vr_teleop
