/*
 * 文件作用：
 * 使用 Unitree SDK2 的 SportClient 做 Go2 高层运动测试。
 * 当前用于验证 RecoveryStand、Sit、Move、StopMove 等基础动作是否可用。
 *
 * 使用边界：
 * 运行前需要确认网络接口、机器狗运动模式和现场安全。
 * 本文件是单项测试，不是最终任务状态机。
 */

#include <iostream>
#include <chrono>
#include <thread>
#include <unitree/robot/client/client.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: " << argv[0] << " networkInterface" << std::endl;
        exit(-1);
    }
    
    // 初始化接口
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
    
    // 实例化 sport_client 并初始化
    unitree::robot::go2::SportClient sport_client;
    sport_client.SetTimeout(10.0f);
    sport_client.Init();
    sport_client.WaitLeaseApplied();
    
    std::cout << "--- 开始动作测试 ---" << std::endl;

    // 1. 恢复站立，并等待动作完成
    std::cout << "正在站立..." << std::endl;
    sport_client.RecoveryStand();
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 2. 坐下，并等待动作完成
    std::cout << "正在坐下..." << std::endl;
    sport_client.Sit();
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 3. 重新站立，准备行走
    std::cout << "重新站立准备行走..." << std::endl;
    sport_client.RecoveryStand(); // 建议用 RecoveryStand 确保回到标准站姿
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 4. 控制行走 (核心修改：高频发送 Move 指令)
    std::cout << "开始向前行走..." << std::endl;
    int moveTime = 2; // 行走 2 秒
    auto startMoveTime = std::chrono::steady_clock::now();

    while(true)
    { 
        // 持续发送 X 方向速度为 0.2m/s
        sport_client.Move(0.2f, 0.0f, 0.0f); 
        
        // 短暂休眠，保持约 50Hz 的发送频率 (20毫秒)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        
        // 检查行走时间是否已达标
        auto currentTime = std::chrono::steady_clock::now();
        auto elapsedTime = std::chrono::duration_cast<std::chrono::seconds>(currentTime - startMoveTime);
        if (elapsedTime.count() >= moveTime) 
        {
            break; // 行走 2 秒后退出循环
        }
    }

   // 5. 停止移动并安全趴下
    std::cout << "停止行走，准备趴下..." << std::endl;
    sport_client.Move(0.0f, 0.0f, 0.0f);
    std::this_thread::sleep_for(std::chrono::seconds(1)); 
    
    sport_client.Sit();
    std::this_thread::sleep_for(std::chrono::seconds(3)); // 等待坐稳
    
    sport_client.Damp(); // 进入阻尼模式，电机卸力，安全趴下
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    std::cout << "--- 动作测试结束 ---" << std::endl;
    return 0;
}
