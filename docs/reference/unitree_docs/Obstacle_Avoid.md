## ObstaclesAvoidClient 类

ObstaclesAvoidClient 是 Go2 避障服务提供的 Client，通过 ObstaclesAvoidClient 可以通过 RPC 方式实现对 Go2 避障功能的开关和开关状态获取。

### 接口错误码列表：

暂无

### 类与接口描述：

| **类名**       | **构造与析构**                                      |
| -------------------- | --------------------------------------------------------- |
| ObstaclesAvoidClient | explicit ObstaclesAvoidClient(); ~ObstaclesAvoidClient(); |

| **函数名**   | **SwitchSet**                                 |
| ------------------ | --------------------------------------------------- |
| **函数原型** | int32_t SwitchSet(bool enable)                      |
| **功能概述** | 设置避障功能开启或关闭。                            |
| **参数**     | **enable** ：设置 true 为开启，false 为关闭。 |
| **返回值**   | 调用成功返回 0，否则返回相关错误码。                |
| **备注**     |                                                     |

| **函数名**   | **SwitchGet**                                     |
| ------------------ | ------------------------------------------------------- |
| **函数原型** | int32_t SwitchGet(bool& enable);                        |
| **功能概述** | 获取避障功能是否开启。                                  |
| **参数**     | **enable** ：返回值， true 为开启，false 为关闭。 |
| **返回值**   | 调用成功返回 0，否则返回相关错误码。                    |
| **备注**     |                                                         |

| **函数名**   | **UseRemoteCommandFromApi**                                            |
| ------------------ | ---------------------------------------------------------------------------- |
| **函数原型** | int32_t UseRemoteCommandFromApi(bool isRemoteCommandsFromApi)                |
| **功能概述** | 抢夺遥控器的速度指令控制权。                                                 |
| **参数**     | **isRemoteCommandsFromApi** ：设置 true 为开启抢夺，false 为关闭抢夺。 |
| **返回值**   | 调用成功返回 0，否则返回相关错误码。                                         |
| **备注**     | 需将isRemoteCommandsFromApi设为true，才能通过api控制机器狗避障               |

| **函数名**   | **Move**                                                                                                                                                               |
| ------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **函数原型** | int32_t Move(float x, float y, float yaw);                                                                                                                                   |
| **功能概述** | 避障模式下的移动控制。                                                                                                                                                       |
| **参数**     | **x** ：机身x方向速度指令，限制为-1.5~+1.5(m/s)；  **y** ：机身y方向速度指令，限制为-1~+1(m/s)；  **yaw** ：机身yaw角速度指令，限制为-1.57~+1.57(rad/s)。 |
| **返回值**   | 调用成功返回 0，否则返回相关错误码。                                                                                                                                         |
| **备注**     | 需将isRemoteCommandsFromApi设为true，才能通过Move函数控制机器狗避障                                                                                                          |

| **函数名**   | **MoveToIncrementPosition**                                                                                                                                          |
| ------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **函数原型** | int32_t MoveToIncrementPosition(float x, float y, float yaw);                                                                                                              |
| **功能概述** | 避障模式下的移动控制。                                                                                                                                                     |
| **参数**     | **x** ：机身x方向的位置增量，限制为-2.0~+2.0(m)；  **y** ：机身y方向的位置增量，限制为-2.0~+2.0(m)；  **yaw** ：机身yaw角增量，限制为-1.57~+1.57(rad)。 |
| **返回值**   | 调用成功返回 0，否则返回相关错误码。                                                                                                                                       |
| **备注**     | 需将isRemoteCommandsFromApi设为true，才能通过MoveToIncrementPosition函数控制机器狗避障                                                                                     |

| **函数名**   | **MoveToAbsolutePosition**                                                                                          |
| ------------------ | ------------------------------------------------------------------------------------------------------------------------- |
| **函数原型** | int32_t MoveToAbsolutePosition(float x, float y, float yaw);                                                              |
| **功能概述** | 避障模式下的移动控制。                                                                                                    |
| **参数**     | **x** ：世界坐标系x方向的绝对位置；  **y** ：世界坐标系y方向的绝对位置；  **yaw** ：世界坐标系下的yaw。 |
| **返回值**   | 调用成功返回 0，否则返回相关错误码。                                                                                      |
| **备注**     | 需将isRemoteCommandsFromApi设为true，才能通过MoveToAbsolutePosition函数控制机器狗避障                                     |

例程：

```C++
#include <unitree/robot/go2/obstacles_avoid/obstacles_avoid_client.hpp>

using namespace unitree::common;
using namespace unitree::robot;
using namespace unitree::robot::go2;

int main()
{
    unitree::robot::ChannelFactory::Instance()->Init(0, "enx00e04c36141b");//enx00e04c36141b为网口号，用户根据自身情况修改
    unitree::robot::go2::ObstaclesAvoidClient sc;
    sc.SetTimeout(5.0f);
    sc.Init();
    sc.SwitchSet(true);//开启避障
    usleep(1000000);
    sc.UseRemoteCommandFromApi(true);//抢夺遥控器的速度控制权
    sc.Move(1.0,0.0,0.0);//沿着机体x方向以1m/s的速度运动，碰到障碍物自动避障
    int tem = 0;
    while (true)
    {
      usleep(1000000);
      if(tem<=5)
      {
        tem++;
      }
      else
      {
        sc.UseRemoteCommandFromApi(false);//5秒后关闭
        sc.SwitchSet(false);//5秒后关闭
      }
    }
    return 0;
}
```
