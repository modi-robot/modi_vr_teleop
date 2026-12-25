/**
 * @class modi_vr_teleop::QuestProtocol
 * @brief 处理头显与遥操作之间的消息。
 * @details 将 WebXR 四元数和按键转换为控制输入，并编码状态回传。
 */
#ifndef MODI_VR_TELEOP_COMMUNICATION_QUEST_PROTOCOL_HPP_
#define MODI_VR_TELEOP_COMMUNICATION_QUEST_PROTOCOL_HPP_

#include <json/json.h>

#include "control/teleop_controller.hpp"

namespace modi_vr_teleop {
class QuestProtocol {
 public:
  /**
   * @brief 解析头显消息，无效跟踪产生空帧以便停止。
   * @param[in] message 文本消息。
   * @param[out] frame 本机时间戳及有效手柄。
   * @param[out] timestamp 浏览器时间戳，单位为毫秒。
   * @return 是否为需要提交的帧，心跳返回假。
   */
  static bool Decode(const std::string& message, QuestFrame& frame,
                     double& timestamp);

  /**
   * @brief 生成头显状态反馈。
   * @param[in] status 控制状态。
   * @param[in] model 机器人布局。
   * @return 可序列化的状态对象。
   */
  static Json::Value Encode(const TeleopStatus& status,
                            const RobotDescription& model);
};
}  // namespace modi_vr_teleop
#endif
