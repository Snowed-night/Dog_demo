SLAM 导航服务接口

![]()更新时间：2026-01-20 14:20:57

使用须知

请务必了解并熟悉外置雷达（MID-360/XT16）的特性，并严格遵守使用规范。
重要提示：
在雷达使用过程中，严禁热插拔。热插拔可能导致雷达故障，且此类故障不在质保范围内。感谢您的配合与理解！

功能说明

适用场景与范围：`小于25m*25m`且 `特征丰富`的 `静态室内平地`场景，请 `勿超过`建议范围！

该部分功能适用于 `教育科研`行业，不建议用于行业应用，行业应用请联系销售！

更新说明

* 拓展坞模块更新：SLAM与导航程序更新方法参考[应用开发-&gt;拓展坞配置-&gt;模块更新](https://support.unitree.com/home/zh/developer/module_update#heading-3)，在 `使用前请确认是否完成更新`。
* 固件更新：使用最新的slam包需要将固件升级到最新的版本（≥1.1.7)

# SLAM 导航服务接口

## 一、介绍

SLAM 导航服务接口仅 `支持带拓展坞和Unitree官方购入激光雷达（MID-360/XT16）版本`的EDU机器狗！！！

![](https://doc-cdn.unitree.com/static/2023/11/13/1c7dd63ff0a74c2c87dc295c704342af_2933x3088.png)

Mid-360雷达在Go2机身内部IMU坐标系下的坐标为 `(0.1870, 0, 0.0803)`，并绕Y轴旋转13°。可用以下变换矩阵表示Mid-360在Go2机身内部IMU坐标系下的相对旋转与平移关系为

[0.97437010.00.22495110.18700.01.00.00.0−0.22495110.00.97437010.08030.00.00.01.0] 0.9743701**0.0**−**0.2249511**0.00.0**1.0**0.0**0.0****0.2249511**0.0**0.9743701**0.00.1870**0.0**0.0803**1.0**

![](https://doc-cdn.unitree.com/static/2023/11/13/74475caca1074dc28653eb9296e7d72d_2944x3111.png)

XT-16雷达在Go2机身内部IMU坐标系下的坐标为 `(0.1710, 0, 0.0908)`，没有相对旋转。可用以下变换矩阵表示XT-16在Go2机身内部IMU坐标系下的相对旋转与平移关系为

[1.00.00.00.1710.01.00.00.00.00.01.00.09080.00.00.01.0] 1.0**0.0**0.0**0.0****0.0**1.0**0.0**0.00.0**0.0**1.0**0.0****0.171**0.0**0.0908**1.0** **

SLAM与导航服务的接口基于unitree sdk2进行接口调用，使用前请保证与机器人在 `同一局域网网段下`。客户端通过配置不同的api-id、订阅不同的话题数据，即可实现基础的SLAM与导航功能。

## 二、网络配置检查

SLAM与导航服务部署在狗背上拓展坞PC中，其IP地址默认为 `192.168.123.18`，用户可通过网线直连的方式接入该局域网内，本服务使用的雷达IP地址为 `192.168.123.20`，在使用前请确保雷达IP地址正确。网络检查步骤如下：

 **1** .用户PC通过网线直连拓展坞PC后，将地址IP修改为 `192.168.123.XXX（XXX设置值请勿与已有IP冲突）`。
![](https://doc-cdn.unitree.com/static/2023/11/13/f7d396e8cf3e4e1ab5e305ebc2df86ee_924x637.png)

 **2** .在用户PC上打开终端，分别输入如下指令检查是否连接成功，若出现下图所示结果则连接正常，否则请检查连接与IP设置是否正确。

```
ping 192.168.123.18 #拓展坞PC IP

ping 192.168.123.20 #雷达IP

ping 192.168.123.161 #运控PC IP
```

![](https://doc-cdn.unitree.com/static/2023/11/13/1d007982588a4b05a94e299c3dce1603_942x604.png)

 **3** .用户PC可通过ssh进入到拓展坞PC中，密码默认为：`123`。SLAM与导航服务使用ROS2-foxy的基础环境，拓展坞PC中存在ROS1-noetic与ROS2-foxy两个ROS系统，在使用本服务相关接口时，请 `输入1选择ROS2-foxy`相关环境。

```
ssh unitree@192.168.123.18
```

![](https://doc-cdn.unitree.com/static/2023/11/13/3c0ac30fcd1a4583b5f0144ddf7fae19_726x517.png)

 **4** .拓展坞PC中/home/unitree/cyclonedds_ws/cyclonedds.xml文件为DDS的配置文件，在使用本服务前需确认其网卡参数和拓展坞PC中IP地址为 `192.168.123.18`的 `网卡相同`（通过ifconfig指令可查看），即如图中所示，两者名称需相同。

```
ifconfig  #查看拓展坞PC的ip
```

![](https://doc-cdn.unitree.com/static/2023/11/13/713cb98ee3df47deba2c6288884455d6_985x536.png)

 **5** .另开启终端，输入如下指令，既可以看到狗本体PC发出的相关话题信息，说明此时数据通信正常。

```
ros2 topic list #查看消息话题
```

![](https://doc-cdn.unitree.com/static/2023/11/13/ee32e6d98e0c429c8d30466eb2c87e8a_783x638.png)

## 三、服务数据说明

服务名称与版本：SERVICE_NAME = "slam_operate"、VERSION = "1.0.0.1"
目前已开放接口api-id有:1801开始建图、1802结束建图、1804初始化位姿、1102位姿导航、1201暂停导航、1202恢复导航、1901关闭slam。服务请求参数与反馈数据格式 `均为Json`，具体参数如下：
1.开始建图

```
api id: 1801

输入参数：
{
  "data": {
      "slam_type": "indoor" #固定值
    }
}

反馈响应：
{
    "succeed":true, #是否执行成功
    "errorCode":0,  #错误码，0为正常
    "info":"",      #描述信息
    "data":{}       #其余数据
}
```

2.结束建图

```
api id: 1802

输入参数：
{
  "data": {
      "address": "/home/unitree/test.pcd" #pcd保存地址
    }
}

反馈响应：
{
    "succeed":true, #是否执行成功
    "errorCode":0,  #错误码，0为正常
    "info":"",      #描述信息
    "data":{}       #其余数据
}
```

3.初始化位姿

```
api id: 1804

输入参数：
{
  "data": {
        "x": 0.0, #初始化平移信息
        "y": 0.0,
        "z": 0.0,
        "q_x": 0.0, #初始化旋转信息
        "q_y": 0.0,
        "q_z": 0.0,
        "q_w": 1.0,
        "address": "/home/unitree/test.pcd" #pcd加载地址
    }
}

反馈响应：
{
    "succeed":true, #是否执行成功
    "errorCode":0,  #错误码，0为正常
    "info":"",      #描述信息
    "data":{}       #其余数据
}
```

4.位姿导航

```
api id: 1102

输入参数：
{
  "data": {
       "targetPose": {  
          "x": 2.0,    #目标位姿信息
          "y": 0.0,
          "z": 0.0,
          "q_x": 0.0,
          "q_y": 0.0,
          "q_z": 0.0,
          "q_w": 1.0
        },
        "mode":1,      #障碍物模式，1为停障，0为绕障 (绕障模式下，需要至少0.8m宽的可行驶区域，且障碍物不宽于0.5m)
        "speed":0.5    #速度 Go2取值范围:0.2(m/s)~~0.8(m/s), Go2_w取值范围 0.2~1.5(m/s) 
    }
}

反馈响应：
{
    "succeed":true, #是否执行成功
    "errorCode":0,  #错误码，0为正常
    "info":"",      #描述信息
    "data":{}       #其余数据
}
```

`注意`：
目标点与当前位置之间的距离不超过 `10m`，机器人会沿直线行走，受雷达视角限制，障碍物高度不要低于 `20cm`
5.暂停导航

```
api id: 1201

输入参数：
{
  "data": {
    }
}

反馈响应：
{
    "succeed":true, #是否执行成功
    "errorCode":0,  #错误码，0为正常
    "info":"",      #描述信息
    "data":{}       #其余数据
}
```

6.恢复导航

```
api id: 1202

输入参数：
{
  "data": {
    }
}

反馈响应：
{
    "succeed":true, #是否执行成功
    "errorCode":0,  #错误码，0为正常
    "info":"",      #描述信息
    "data":{}       #其余数据
}
```

7.关闭slam

```
api id: 1901

输入参数：
{
  "data": {
    }
}

反馈响应：
{
    "succeed":true, #是否执行成功
    "errorCode":0,  #错误码，0为正常
    "info":"",      #描述信息
    "data":{}       #其余数据
}
```

## 四、话题数据说明

1.建图实时点云数据话题：rt/unitree/slam_mapping/points 数据类型：sensor_msgs::msg::dds_::PointCloud2_

2.建图实时里程计数据话题：rt/unitree/slam_mapping/odom 数据类型：nav_msgs::msg::dds_::Odometry_

3.定位实时点云数据话题：rt/unitree/slam_relocation/points 数据类型：sensor_msgs::msg::dds_::PointCloud2_

4.定位实时里程计数据话题：rt/unitree/slam_relocation/odom 数据类型：nav_msgs::msg::dds_::Odometry_

5.实时广播类信息话题：rt/slam_info 数据类型:std_msgs::msg::dds_::String_

6.执行情况信息反馈话题：rt/slam_key_info 数据类型:std_msgs::msg::dds_::String_

其中，实时广播类信息和执行情况反馈信息中的数据均为Json格式，可通过不同的字段判断和获取，具体如下：
①实时广播类信息类型(rt/slam_info)：基础状态信息

```
{
    "type": "robot_data",  #数据类型
    "errorCode":0,         #错误码，0为正常
    "sec": 123456789,      #时间戳
    "nanosec": 987654321,
    "info":XXX,            #描述信息
    "data":{
        "motorTemp": [30.5,30.5,...],   #电机温度(单位°C)
        "motorError": [0,0,0,...],      #电机错误码
        "batteryAmp": 1000.5,           #实时电池电流值(单位mA)
        "batteryPower":10.0,            #实时电池百分比电量(单位%)
        "batteryTemp":30.5,             #实时电池温度值(单位°C)
        "batteryVol":1000.5,            #实时电池电压值(单位mV)
        "sportMode":-1,                 #运动模式,暂无
        "gaitType":-1,                  #步态，暂无
        "cpuTemp":30.5,                 #CPU核心平均温度(单位°C)
        "cpuUsage":30.5,                #CPU核心占用率(单位%)
        "cpuMemory":30.5,               #CPU内存使用率(单位%)
        "cpuFrequency":100.5            #CPU平均核心频率(单位MHz)
    }
}
```

②实时广播类信息类型(rt/slam_info)：定位信息

```
{
    "type": "pos_info",  #数据类型 pos_info(定位过程)/mapping_info(建图过程)
    "errorCode":0,       #错误码，0为正常
    "sec": 123456789,    #时间戳
    "nanosec": 987654321,
    "info":XXX,          #描述信息
    "data":
      {
        "currentPose": { #当前位姿
          "x": 1.5,    
          "y": 1.5,
          "z": 1.5,
          "q_x": 0.0,
          "q_y": 0.0,
          "q_z": 0.0,
          "q_w": 1.0
          },
         "pcdName": "test"                    #当前定位使用的地图名
         "address": "/home/unitree/test.pcd"  #当前定位使用的地图地址
      }
}
```

③实时广播类信息类型(rt/slam_info)：控制信息

```
{
   "type": "ctrl_info", #数据类型
    "errorCode":0,      #错误码，0为正常
    "sec": 123456789,   #时间戳
    "nanosec": 987654321,
    "info":"XXX",       #描述信息
    "data":
    {
      "targetNodeName": 9999,
      "is_arrived": false,
      "startPose": {
        "x": 1.1,
        "y": 1.2,
        "z": 1.3,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 1.2
      },
      "targetPose": {
        "x": 1.1,
        "y": 1.2,
        "z": 1.3,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 1.2
      },
      "stateMachine": {
        "state":"follow",      # 当前状态机
        "isOpenPlan":false,  
        "isBack":false,     
        "isClimbStairs":false, 
        "isRotate":false,    
        "isPause":false,       # 是否时暂停控制状态
        "ctrName":"pid",       # 当前控制器
        "vx": 1.1,
        "vy": 1.2,
        "vyaw": 1.3
      },
      "obsInfo":{
        "state":false,         # 有无遇到障碍
        "time":0,              # 遇到障碍的时间 单位 s
      },
      "progress": {
        "used_time": 12.3,
        "last_time": 23.3,
        "completion_percentage": 0.12
      }
    }
}
```

④执行情况反馈信息(rt/slam_key_info)：单次任务执行反馈

```
{
   "type": "task_result",     #数据类型
    "errorCode":0,            #错误码，0为正常
    "sec": 123456789,         #时间戳
    "nanosec": 987654321,
    "info":"XXX",             #描述信息
    "data":
    {
      "targetNodeName": 9999, #任务目标点
      "is_arrived": false     #是否完成执行
    }
}
```

## 五、功能测试参考例程

功能测试例程与ROS2存在二进制冲突

Unitree SDK2及功能测试例程（包含unitree_slam，mid-360或xt16驱动、key_demo）需要占用CycloneDDS，无法在初始化了ROS/ROS2环境中启动。
若您在拓展坞中使用本套程序，请在进入Terminal选择ROS环境时直接按下回车，不选择ROS环境。

(1)在拓展坞PC中安装unitree sdk2，下载地址：
[unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)

(2)更新unitree_slam模块，参考 `应用开发->拓展坞配置->模块更新`

(3)将拓展坞PC的Power mode设置为0:MAXN
![](https://doc-cdn.unitree.com/static/2024/9/20/37102f7cd0f9497ebb3ff71a26e9ec67_274x204.png)

(4)修改数据收发缓冲区(只用执行一次)

```
sudo su
echo "net.core.rmem_max=52428800" >> /etc/sysctl.conf
echo "net.core.wmem_max=52428800" >> /etc/sysctl.conf
sysctl -p
```

(5)修改可执行文件权限

```
sudo chmod 777 -R /unitree/module/unitree_slam
```

(6)修改雷达类型和YSN参数
雷达参数的配置文件地址为/unitree/module/unitree_slam/config/slam_interfaces_server_config/param.yaml，根据实际使用的雷达型号(mid360/xt16)和机器人型号(Go2/Go2_W)，修改param.yaml中对应的 `lidar_type`和 `lidar_ysn`参数。(若不知道YSN请联系销售或技术支持)
![](https://doc-cdn.unitree.com/static/2025/9/2/29eb63dd204f4bd1be65d83768b9ab7b_1156x677.png)

(7)修改对应雷达的外参数
对应外参文件的地址为/unitree/module/unitree_slam/config/gridmap_config/config.yaml,找到对应机型（Go2/Go2_W）的参数 **T_Dog2lidar** ,根据雷达型号使用对应的参数（默认mid360）
![](https://doc-cdn.unitree.com/static/2025/8/6/d52f981072314609b0b832a003d177c2_1066x736.png)

(8)运行按键测试程序

```
#开启unitree slam服务
cd /unitree/module/unitree_slam/bin
./unitree_slam
```

```
#开启雷达
cd /unitree/module/unitree_slam/bin
./mid360_driver       #or ./xt16_driver
```

```
#开启按键测试
cd /unitree/module/unitree_slam/bin
./keyDemo eth0
```

`注意`：
1.keyDemo项目源文件目录为/unitree/module/unitree_slam/example，可供参考。

2.建图时遥控机器狗的速度请勿 `过快`。

3.rviz2配置文件目录为/unitree/module/unitree_slam/rviz2，可通过rviz2界面中File->Open Config选择对应的配置文件，查看建图和定位过程。

4.考虑到拓展坞计算资源有限，不建议在使用SLAM时开启其他 `消耗资源的进程`，如rviz2等。

5.使用时请关闭避障模式，此时头部灯光应为 `蓝色`。

6.长时间或高温条件下运行，拓展坞CPU可能出现 `降频`现象，导致定位异常，建议连续使用该接口功能不超过30分钟，待CPU核心温度降至正常后继续使用。
