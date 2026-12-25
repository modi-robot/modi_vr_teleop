/**
 * @class modi_vr_teleop::RobotFactory
 * @brief 按名称创建机器人驱动。
 * @details 注册表由节点在启动时填充，只保存创建函数。
 */
#ifndef MODI_VR_TELEOP_ROBOT_ROBOT_FACTORY_HPP_
#define MODI_VR_TELEOP_ROBOT_ROBOT_FACTORY_HPP_

#include <functional>
#include <map>
#include <memory>

#include "robot/robot_interface.hpp"

namespace modi_vr_teleop {
class RobotFactory {
 public:
  using Creator = std::function<std::unique_ptr<RobotInterface>()>;
  /**
   * @brief 注册驱动，拒绝空名称和重复注册。
   * @param[in] driver 驱动标识。
   * @param[in] creator 创建函数。
   */
  void RegisterRobot(const std::string& driver, const Creator& creator);

  /**
   * @brief 查找驱动，未知名称时抛出异常。
   * @param[in] driver 驱动标识。
   * @return 独占的驱动对象。
   */
  std::unique_ptr<RobotInterface> CreateRobot(const std::string& driver) const;

 private:
  /// 仅由装配代码写入的创建函数表。
  std::map<std::string, Creator> creators_;
};
}  // namespace modi_vr_teleop
#endif
