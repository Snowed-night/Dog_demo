机器狗网卡名称：enp5s0

enp5s0: flags=4163<UP,BROADCAST,RUNNING,MULTICAST>  mtu 1500
        inet 192.168.123.222  netmask 255.255.255.0  broadcast 192.168.123.255
        inet6 fe80::b91d:9c7b:6e56:450c  prefixlen 64  scopeid 0x20 `<link>`
        ether c4:c6:e6:08:0e:bc  txqueuelen 1000  (以太网)
        RX packets 80  bytes 11211 (11.2 KB)
        RX errors 0  dropped 0  overruns 0  frame 0
        TX packets 58  bytes 6545 (6.5 KB)
        TX errors 0  dropped 0 overruns 0  carrier 0  collisions 0

网络连接测试

ping 192.168.123.161

ssh登入主控电脑 密码123

ssh ubuntu@192.168.123.100

机器狗背部主控名称：eth0

eth0: flags=4163<UP,BROADCAST,RUNNING,MULTICAST>  mtu 1500
        inet 192.168.123.100  netmask 255.255.255.0  broadcast 192.168.123.255
        inet6 fe80::ff:fe20:1a01  prefixlen 64  scopeid 0x20 `<link>`
        ether 02:00:00:20:1a:01  txqueuelen 1000  (Ethernet)
        RX packets 48949  bytes 14953699 (14.9 MB)
        RX errors 0  dropped 0  overruns 0  frame 0
        TX packets 35425  bytes 7446124 (7.4 MB)
        TX errors 0  dropped 0 overruns 0  carrier 0  collisions 0
        device interrupt 14

测试和背部主控通信

cd unitree_sdk/build

./h1_arm_sdk_dds_example eth0

测试机械臂

cd ~/marm_code/build

./test

删除残留进程

ps -ef | grep -E "test|marm" | grep -v grep | awk '{print $2}' | xargs -r sudo kill -9
