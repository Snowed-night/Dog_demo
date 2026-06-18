/*
 * 文件作用：
 * 向 D1 机械臂发送归零指令，用于单独验证机械臂回零功能。
 *
 * 使用边界：
 * 运行前需要确认机械臂已连接、周围无遮挡，并且回零动作不会碰撞机身或桌面。
 */

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/common/time/time_tool.hpp>
#include "msg/ArmString_.hpp"

#define TOPIC "rt/arm_Command"

using namespace unitree::robot;
using namespace unitree::common;

int main()
{
    ChannelFactory::Instance()->Init(0);
    ChannelPublisher<unitree_arm::msg::dds_::ArmString_> publisher(TOPIC);
    publisher.InitChannel();

    unitree_arm::msg::dds_::ArmString_ msg{};
    msg.data_() = "{\"seq\":4,\"address\":1,\"funcode\":7}";
    publisher.Write(msg);
 
    return 0;
}
