/*
 * 文件作用：
 * 为 Dogwalk 主状态机提供实机硬件桥接命令。
 * 当前封装 Unitree SLAM 导航服务、Go2 SportClient 基础动作和 D1 机械臂 DDS JSON 指令。
 *
 * 使用边界：
 * 本文件需要在已安装 unitree_sdk2 和 D1_SDK 的机器上编译运行。
 * 运行前必须确认网络接口、机器狗姿态、机械臂空间和现场安全。
 */

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/client/client.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>
#include "msg/ArmString_.hpp"

namespace {

constexpr const char* kSlamServiceName = "slam_operate";
constexpr const char* kSlamApiVersion = "1.0.0.1";
constexpr const char* kArmCommandTopic = "rt/arm_Command";

class SlamClient : public unitree::robot::Client {
 public:
  SlamClient() : unitree::robot::Client(kSlamServiceName) {
    SetApiVersion(kSlamApiVersion);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(1801);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(1802);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(1804);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(1102);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(1201);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(1202);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(1901);
  }

  void Init() override {}

  int CallJson(int api_id, const std::string& payload, std::string* response) {
    std::string local_response;
    int ret = Call(api_id, payload, local_response);
    if (response != nullptr) {
      *response = local_response;
    }
    return ret;
  }
};

std::string poseJson(double x, double y, double z, double qx, double qy, double qz, double qw) {
  std::ostringstream ss;
  ss << "{\"x\":" << x
     << ",\"y\":" << y
     << ",\"z\":" << z
     << ",\"q_x\":" << qx
     << ",\"q_y\":" << qy
     << ",\"q_z\":" << qz
     << ",\"q_w\":" << qw
     << "}";
  return ss.str();
}

int callSlam(int api_id, const std::string& payload) {
  SlamClient client;
  client.SetTimeout(10.0f);
  client.Init();
  std::string response;
  int ret = client.CallJson(api_id, payload, &response);
  std::cout << "{\"ret\":" << ret << ",\"response\":" << (response.empty() ? "\"\"" : response) << "}" << std::endl;
  return ret == 0 ? 0 : 2;
}

int sendArmCommand(const std::string& json) {
  unitree::robot::ChannelPublisher<unitree_arm::msg::dds_::ArmString_> publisher(kArmCommandTopic);
  publisher.InitChannel();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  unitree_arm::msg::dds_::ArmString_ msg{};
  msg.data_() = json;
  publisher.Write(msg);
  std::cout << json << std::endl;
  return 0;
}

int usage(const char* argv0) {
  std::cerr
      << "用法:\n"
      << "  " << argv0 << " --iface <网卡> slam-start-map\n"
      << "  " << argv0 << " --iface <网卡> slam-save-map <map_path>\n"
      << "  " << argv0 << " --iface <网卡> slam-load-map <map_path>\n"
      << "  " << argv0 << " --iface <网卡> slam-nav <x> <y> <z> <qx> <qy> <qz> <qw> <speed> <mode>\n"
      << "  " << argv0 << " --iface <网卡> slam-stop\n"
      << "  " << argv0 << " --iface <网卡> go2-stand|go2-stop\n"
      << "  " << argv0 << " --iface <网卡> arm-enable|arm-disable|arm-power-on|arm-power-off|arm-home\n"
      << "  " << argv0 << " --iface <网卡> arm-gripper <angle>\n"
      << "  " << argv0 << " --iface <网卡> arm-pose <mode> <a0> <a1> <a2> <a3> <a4> <a5> <a6>\n";
  return 1;
}

double argDouble(char** argv, int index) {
  return std::stod(argv[index]);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4 || std::string(argv[1]) != "--iface") {
    return usage(argv[0]);
  }

  const std::string iface = argv[2];
  const std::string command = argv[3];
  unitree::robot::ChannelFactory::Instance()->Init(0, iface);

  if (command == "slam-start-map") {
    return callSlam(1801, "{\"data\":{\"slam_type\":\"indoor\"}}");
  }
  if (command == "slam-save-map" && argc >= 5) {
    return callSlam(1802, "{\"data\":{\"address\":\"" + std::string(argv[4]) + "\"}}");
  }
  if (command == "slam-load-map" && argc >= 5) {
    const std::string pose = poseJson(0, 0, 0, 0, 0, 0, 1);
    return callSlam(1804, "{\"data\":" + pose.substr(0, pose.size() - 1) + ",\"address\":\"" + std::string(argv[4]) + "\"}}");
  }
  if (command == "slam-nav" && argc >= 13) {
    const std::string pose = poseJson(
        argDouble(argv, 4), argDouble(argv, 5), argDouble(argv, 6),
        argDouble(argv, 7), argDouble(argv, 8), argDouble(argv, 9), argDouble(argv, 10));
    const double speed = argDouble(argv, 11);
    const int mode = std::stoi(argv[12]);
    std::ostringstream payload;
    payload << "{\"data\":{\"targetPose\":" << pose << ",\"mode\":" << mode << ",\"speed\":" << speed << "}}";
    return callSlam(1102, payload.str());
  }
  if (command == "slam-stop") {
    return callSlam(1201, "{\"data\":{}}");
  }

  if (command == "go2-stand") {
    unitree::robot::go2::SportClient client;
    client.SetTimeout(5.0f);
    client.Init();
    return client.RecoveryStand();
  }
  if (command == "go2-stop") {
    unitree::robot::go2::SportClient client;
    client.SetTimeout(5.0f);
    client.Init();
    return client.StopMove();
  }

  if (command == "arm-enable") {
    return sendArmCommand("{\"seq\":4,\"address\":1,\"funcode\":5,\"data\":{\"mode\":1}}");
  }
  if (command == "arm-disable") {
    return sendArmCommand("{\"seq\":4,\"address\":1,\"funcode\":5,\"data\":{\"mode\":0}}");
  }
  if (command == "arm-power-on") {
    return sendArmCommand("{\"seq\":4,\"address\":1,\"funcode\":6,\"data\":{\"power\":1}}");
  }
  if (command == "arm-power-off") {
    return sendArmCommand("{\"seq\":4,\"address\":1,\"funcode\":6,\"data\":{\"power\":0}}");
  }
  if (command == "arm-home") {
    return sendArmCommand("{\"seq\":4,\"address\":1,\"funcode\":7}");
  }
  if (command == "arm-gripper" && argc >= 5) {
    std::ostringstream payload;
    payload << "{\"seq\":4,\"address\":1,\"funcode\":1,\"data\":{\"id\":6,\"angle\":"
            << argDouble(argv, 4) << ",\"delay_ms\":0}}";
    return sendArmCommand(payload.str());
  }
  if (command == "arm-pose" && argc >= 12) {
    std::ostringstream payload;
    payload << "{\"seq\":4,\"address\":1,\"funcode\":2,\"data\":{\"mode\":" << std::stoi(argv[4])
            << ",\"angle0\":" << argDouble(argv, 5)
            << ",\"angle1\":" << argDouble(argv, 6)
            << ",\"angle2\":" << argDouble(argv, 7)
            << ",\"angle3\":" << argDouble(argv, 8)
            << ",\"angle4\":" << argDouble(argv, 9)
            << ",\"angle5\":" << argDouble(argv, 10)
            << ",\"angle6\":" << argDouble(argv, 11)
            << "}}";
    return sendArmCommand(payload.str());
  }

  return usage(argv[0]);
}
