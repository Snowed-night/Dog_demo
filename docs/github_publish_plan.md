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
experiments/
scripts/
showcase/
third_party/README.md
```

## 视频展厅

展厅的网页、封面、网页播放版本和集锦字幕位于 `showcase/`。主页 README 预览图位于 `docs/video-gallery.jpg`。发布时从仓库根目录执行 `git subtree push --prefix=showcase origin gh-pages`，GitHub Pages 读取 `gh-pages` 分支根目录。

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

原始 3DGS、YOLO-World 和 IsaacLab RL 记录不作为主线代码依赖。相关说明统一放在：

```text
experiments/
```

如果需要向导师发送完整复现实验材料，可以单独打包原始笔记，不建议混入代码仓库。
