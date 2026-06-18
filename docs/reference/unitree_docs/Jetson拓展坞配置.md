拓展坞配置

![]()更新时间：2026-04-01 17:33:39

# Jetson模组规格对比

|              | Jetson Orin Nano 8GB                                                        | Jetson Orin NX 16GB                                                                        |
| ------------ | --------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------ |
| AI性能       | 40 TOPS                                                                     | 100TOPS                                                                                    |
| GPU          | Tensor Core 的 1024 核NVIDIA Ampere 架构 GPU                                | 搭载 32 个 Tensor Core 的 1024 核 NVIDIA Ampere 架构 GPU                                   |
| GPU最大频率  | 625 MHz                                                                     | 918 MHz                                                                                    |
| CPU          | 6 核 Arm® Cortex®-A78AE v8.2 64 位 CPU 1.5MB L2 + 4MB L3                  | 8 核 Arm® Cortex® A78AE v8.2 64 位 CPU 2MB L2 + 4MB L3                                   |
| CPU 最大频率 | 1.5 GHz                                                                     | 2 GHz                                                                                      |
| DL 加速器    | -                                                                           | 2x NVDLA v2                                                                                |
| DLA 最大频率 | -                                                                           | 614 MHz                                                                                    |
| 视觉加速器   |                                                                             | 1x PVA v2                                                                                  |
| 显存         | 8GB 128 位 LPDDR5 68 GB/s                                                   | 16GB 128 位 LPDDR5 102.4 GB/s                                                              |
| 存储         | （支持外部 NVMe）                                                           | （支持外部 NVMe）                                                                          |
| 视频编码     | 1080p30，由 1-2 个 CPU 核心提供支持                                         | 1x 4K60 (H.265)``3x 4K30 (H.265)``6x 1080p60 (H.265)``12x 1080p30 (H.265)                  |
| Video Decode | 1x 4K60 (H.265)``2x 4K30 (H.265)``5x 1080p60 (H.265)``11x 1080p30 (H.265)`` | 1x 8K30 (H.265)``2x 4K60 (H.265)``4x 4K30 (H.265)``9x 1080p60 (H.265)``18x 1080p30 (H.265) |
| 功耗         | 7 瓦 - 15 瓦                                                                | 10 瓦 - 25 瓦                                                                              |

# 连接显示屏

将 Type-C 转 HDMI 转接头插入拓展坞 Type-C 全功能接口，使用显示屏连接线连接显示屏。
Go2 拓展坞的网络 IP 为：192.168.123.18。拓展坞的系统用户名为 unitree，密码是123。

![](https://doc-cdn.unitree.com/static/2023/12/4/a8815fef546b4d269d5e0d8f3c822ede_5329x2588.png)

连接成功后，打开浏览器您可以使用以下地址访问拓展坞：

```text
IP:192.168.123.18
user name：unitree
password：123
```

注意:

* 推荐使用绿联科技，CM475 型号 Type-C 转 HDMI。
* 拓展坞在使用的时候，注意降温，避免温度过高损坏拓展坞。

# 模块更新

1. 使用 SSH 连接方式登录到拓展坞内部（PS：在登陆前检查，SSH 登陆端口与拓展坞是否在同一个局域网内，且 SSH 登陆端口的网络IP地址必须是192.168.123.xxx）, SSH 登陆命令如下：
   `ssh unitree@192.168.123.18`
2. SSH 连接需要输入密码，密码默认是：123
3. 从官网或销售获取.zip拓展坞更新包。可对拓展坞相关服务进行升级，如 SLAM 服务、里程计服务等。
4. 通过网线连接主机电脑和 RJ45 拓展坞以太网口（在拓展模块后侧），并确保主机电脑处于192.168.123.xx网段。

![](https://doc-cdn.unitree.com/static/2024/1/4/a33bd756cb124c718ec7a0932aa2fd71_1417x1075.png)

6. 打开浏览器，输入http://192.168.123.18，会出现以下界面：

![](https://doc-cdn.unitree.com/static/2024/1/4/f0dc77693ddf4af19cf69849e7030431_1540x1383.png)

点击![0](https://doc-cdn.unitree.com/static/2023/12/5/15f3581171c647778565d90edca028f1_758x671.png)选择需要的更新包，

点击![0](https://doc-cdn.unitree.com/static/2023/12/5/1096887efc244450b280cf2b24eafe65_668x670.png)上传文件至拓展模块。然后选择所需要的更新包，

点击![0](https://doc-cdn.unitree.com/static/2023/12/5/f9ac4ddfdcae49e39818c8abc6584971_266x304.png)开始更新，更新进度会显示在右侧窗口。

点击![0](https://doc-cdn.unitree.com/static/2023/12/5/dcc695f17cfd4530984c5a8ca5f0010a_307x359.png)可删除上传的更新包。

点击![0](https://doc-cdn.unitree.com/static/2023/12/5/68655b0905df481f80aaab796ad8bdc4_2944x549.png)可回退至上一版本。

目前暂不支持恢复出厂。

# 拓展坞模块更新包

请按照上述升级流程，下载最新拓展坞固件，并及时更新。

| 日期       | 更新说明                                             | 下载地址                                                                                |
| ---------- | ---------------------------------------------------- | --------------------------------------------------------------------------------------- |
| 2025-06-06 | 里程计服务。                                         | [点击下载](https://firmware-cdn.unitree.com/tool/GO2_SLAM20250606.zip)                     |
| 2025-09-02 | GO2 SLAM 服务。``1.修复定位异常问题``2.增加YSN校验   | [点击下载](https://oss-global-cdn.unitree.com/static/9bb18494ff4545259103c2ace4440dca.zip) |
| 2025-09-02 | GO2_W SLAM 服务。``1.修复定位异常问题``2.增加YSN校验 | [点击下载](https://oss-global-cdn.unitree.com/static/ed80622f2fad4cfdb2e91558eb77eb18.zip) |
| 2026-04-01 | GO2 SLAM 服务。``1.适配Mid360s雷达                   | [点击下载](https://oss-global-cdn.unitree.com/static/2e44af167ebe4e6a89d35cdeae4705d5.zip) |
| 2026-04-01 | GO2_W SLAM 服务。``1.适配Mid360s雷达                 | [点击下载](https://oss-global-cdn.unitree.com/static/733c1dd4422147f184be6cda92db5b4f.zip) |

# 拓展坞Type-C修复方法

现象描述：部分客户反馈Type-C有无法供电的现象，经过排查有部分客户删除了/etc/rc.local文件，导致Type-C使能失败。下面给出软件使能Type-C的方案和修复方法。

注意：

以下操作均在root权限下进行

Step1: 检查

1. 首先运行下面命令查看是否已经使能。

```
cat /sys/class/gpio/PP.06/value
```

2. 如果命令返回值是1,表明软件运行正常，建议排查硬件。

Step2: 第一步检查不通过，下面是使能USB脚本流程。

1.如果上面检查流程中无法正常得到结果开始下面的操作。

```
cp /lib/systemd/system/rc-local.service  /etc/systemd/system
```

2.修改 `/etc/systemd/system/rc-local.service`，在文件最下方添加如下两行：

```
[Install]   
WantedBy=multi-user.target   
Alias=rc-local.service
```

3. `/etc/`下创建 `rc.local`文件，并输出下面命令。

```
#!/bin/sh
`busybox devmem 0x02430030`
`busybox devmem 0x02430030 w 0x004`
`echo 446 > /sys/class/gpio/export`
`echo out > /sys/class/gpio/PP.06/direction`
`echo 1 > /sys/class/gpio/PP.06/value`
exit 0
```

4. 给 `rc.local`文件可执行权限。

```
chmod +x /etc/rc.local
```

5. 重启，并执行 Step1 的自检流程。

# 解决拓展坞上USB Type-A口被识别为USB2.0的问题

1. 下载脚本文件。
   脚本文件下载地址：[https://doc-cdn.unitree.com/static/2025/10/10/b8afa4618f5f479db1bc94e2c3c166f7.zip](https://doc-cdn.unitree.com/static/2025/10/10/b8afa4618f5f479db1bc94e2c3c166f7.zip)
2. 解压并进入文件夹：

```bash
# 解压文件
unzip b8afa4618f5f479db1bc94e2c3c166f7.zip 
# 进入解压后的文件夹
cd unitree_dt_update/
```

3. 执行脚本文件并根据提示重启系统

```bash
chmod +x unitree_update.sh
sudo ./unitree_update.sh
```

脚本执行后如下所示：

```bash
unitree@ubuntu:~/unitree_dt_update$ sudo ./unitree_update.sh 
Detecting unitree device type...
Found Go 2 NX docking station
Detecting device tree version...
Current device tree version: Mar 19 2023\008:08:40
Target device tree version: Sep 30 2025\017:55:09
Device tree version is incorrect, update is required
Preparing to update device tree...
Creating backup of current device tree...
Installing new device tree...
Device tree update completed, changes will take effect after reboot
Do you want to reboot now? [y/N]
```

**Current device tree version:** `Mar 19 2023\008:08:40`表示当前系统的设备树版本。
**Target device tree version:** `Sep 30 2025\017:55:09`表示需要更新到的设备树版本。

注：设备树版本 `Mar 19 2023\008:08:40`存在将Go2 拓展坞上USB Type-A口识别为USB2.0的问题，目前已在最新版本 `Sep 30 2025\017:55:09`中进行修复。

# 拓展坞系统备份与恢复

须知

拓展坞的系统备份需要您将拓展坞内部的NVME硬盘取出进行操作，若在操作过程中损坏，无法进行免费保修。如果您不确定是否会在操作过程中损坏拓展坞，建议联系技术支持，寄回为您操作。

建议您收到设备后，先进行系统备份，防止后续误操作让系统崩溃。

注：完成以下实验需要一块含有系统的NVME存储设备（或使用拓展坞自带的NVME设备，谨慎使用）、NVME读卡器和一台PC主机，并且以下操作需要在root权限下进行。
![](https://doc-cdn.unitree.com/static/2024/6/12/06341c460e404d34a2dbc8cc0a039fba_631x131.png)

## 系统备份

1. 把拓展坞的NVME存储设备插入主机（借助USB读卡器），`lsblk -f` 查看存储设备的节点，比如存储设备节点是 `/dev/sdc/`,存储设备格式是 `ext4`
2. 把NVME存储设备备份到当前的PC主机 `（不是拓展坞）`上。
   ```
   sudo dd if=/dev/sdc status=progress | bzip2 > nx.img.bz2
   ```

上述命令执行结束后，把系统盘从主机移除。

## 系统恢复

系统备份完毕后，需要恢复出来，就是上述实验的逆过程。

1. 取出拓展坞的NVME储存设备，或者使用新的一块NVME储存设备，插入主机（借助USB读卡器），确认该NVME存储设备的设备节点，比如：`/dev/sdc`，如果存储设备是第一次使用（新的储存设备），需要对该磁盘进行格式化，比如格式化为 `ext4`
   格式化命令如下：
   ```
   sudo mkfs -t ext4 /dev/sdc
   ```
2. 把备份在主机上的系统镜像烧写到第一步的NVME存储设备中，执行如下命令。需要注意，您至少需要预留300GB的空间。
   ```
   # nx.img.bz2是镜像名称，请根据实际情况进行修改
   bzip2 -dc nx.img.bz2 | sudo dd of=/dev/sdc status=progress
   ```

等待烧录结束即可。速度取决于您的连接带宽，4~5小时也是正常的。

如您不熟悉Linux烧写硬盘的相关操作，也可以在Windows上使用 `Rufus`刷入镜像。

## 宇树出厂镜像下载地址

如果您决定不使用个人备份的系统镜像进行恢复，您可以通过以下链接下载宇树科技官方提供的出厂系统镜像：

```bash
# Go2 NX扩展坞镜像名称：go2_nx_Jetpack5.1.1_20250930.img.bz2
# Go2 NANO扩展坞镜像名称：go2_nano_Jetpack5.1.1_20250930.img.bz2
链接: https://pan.baidu.com/s/1GMs-DE8SSHYTSNIVKsoktw?pwd=7riu 提取码: 7riu
```
