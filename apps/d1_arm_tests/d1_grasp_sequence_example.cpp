/*
 * 文件作用：
 * 演示 D1 机械臂从使能、上电、归零、移动到预设抓取姿态、夹爪开合到断电的完整顺序。
 *
 * 使用边界：
 * 当前角度为测试用预设值，实机抓取前需要结合桌子高度、瓶子位置和负载重新标定。
 * 本文件用于单项测试，不直接作为最终状态机入口。
 */

#include <unistd.h>
#include <iostream>
#include <string>
#include "unitree/robot/channel/channel_publisher.hpp"
#include "unitree/common/time/time_tool.hpp"
#include "msg/ArmString_.hpp"   
#define TOPIC "rt/arm_Command"

using namespace unitree::robot;
using namespace unitree::common;

// 辅助函数：发送JSON指令
void sendCommand(ChannelPublisher<unitree_arm::msg::dds_::ArmString_>& publisher, const std::string& jsonStr) {
    unitree_arm::msg::dds_::ArmString_ msg{};
    msg.data_() = jsonStr;
    publisher.Write(msg);
    std::cout << "Sent command: " << jsonStr << std::endl;
    usleep(100 * 1000); // 等待指令执行
}

int main() {
    // 1. 初始化Channel (若有多网卡，指定网卡名，如 "eth0")
    ChannelFactory::Instance()->Init(0); 
    ChannelPublisher<unitree_arm::msg::dds_::ArmString_> publisher(TOPIC);
    publisher.InitChannel();

    int seq = 1; // 唯一识别码

    // 2. 控制关节使能（全关节使能）
    {
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":5,\"data\":{\"mode\":1}}";
        sendCommand(publisher, cmd);
    }
    sleep(1);

    // 3. 控制电机上电
    {
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":6,\"data\":{\"power\":1}}";
        sendCommand(publisher, cmd);
    }
    sleep(1);

    // 4. 机械臂归零
    {
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":7}";
        sendCommand(publisher, cmd);
    }
    sleep(3);

    // 5. 设定抓取姿态 (多关节角度控制)
    {
        // mode 0: 小平滑，mode 1: 大平滑
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":2,\"data\":{\"mode\":1," 
                          "\"angle0\":30,\"angle1\":20,\"angle2\":-40,\"angle3\":0,"
                          "\"angle4\":30,\"angle5\":0,\"angle6\":0}}";
        sendCommand(publisher, cmd);
    }
    sleep(2); // 等待机械臂运动到抓取位置

    // 6. 闭合夹爪 (关节6)
    {
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":1,\"data\":{\"id\":6,\"angle\":50,\"delay_ms\":0}}";
        sendCommand(publisher, cmd);
    }
    sleep(2);

    // 7. 保持抓取状态一段时间后，再打开夹爪
    sleep(3);
    {
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":1,\"data\":{\"id\":6,\"angle\":0,\"delay_ms\":0}}";
        sendCommand(publisher, cmd);
    }

    // 8. 机械臂回到零位并断电
    sleep(2);
    {
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":7}";
        sendCommand(publisher, cmd);
    }
    sleep(3);
    
    // 9. 机械臂断电并卸力
    {
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":6,\"data\":{\"power\":0}}";
        sendCommand(publisher, cmd);
    }
    {
        std::string cmd = "{\"seq\":" + std::to_string(seq++) + 
                          ",\"address\":1,\"funcode\":5,\"data\":{\"mode\":0}}";
        sendCommand(publisher, cmd);
    }

    return 0;
}
