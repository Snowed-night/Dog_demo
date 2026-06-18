# GitHub 上传说明

本文说明哪些内容上传 GitHub，哪些内容通过下载或本地恢复。

## 上传内容

这些是本项目自己的代码、配置和文档，可以上传：

```text
README.md
LICENSE
.gitignore
apps/
configs/
data/sim_assets/*/README.txt
docs/
experiments/*/README.md
scripts/
third_party/README.md
```

## 不直接上传内容

以下内容体积大、属于第三方源码或本机运行产物，不直接上传：

```text
third_party/IsaacLab/
third_party/unitree_sdk2/
third_party/Robot_arm/
IsaacLab
Robot_arm
unitree_sdk2
logs/
runtime/
data/maps/*.pcd
data/videos/
*.pt
*.pth
*.engine
```

## 第三方依赖恢复方式

IsaacLab、Isaac Sim、Unitree SDK2、D1 机械臂资源的恢复方式见：

```text
third_party/README.md
```

## 笔记和实验资料

原始 3DGS、YOLO-World 笔记不作为主线代码依赖。当前仓库只保留必要说明和路线判断，详见：

```text
docs/technical_route.md
```

如果需要向导师发送完整复现实验材料，可以单独打包原始笔记，不建议混入代码仓库。
