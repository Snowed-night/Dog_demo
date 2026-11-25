# Collaborative SemGauss 协作语义高斯地图

将已标定的两路观测蒸馏到同一套三维高斯基元，输出可从新视角渲染、可按视觉原型检索的语义地图。原型使用预先训练好的 3DGS 几何，在独立留出视角验证语义融合。

| 任务 | 入口 |
| --- | --- |
| 训练、渲染与检索三维语义地图 | [prepare.py](prepare.py)、[semgauss.py](semgauss.py)、[query_map.py](query_map.py) |
| 机身相机识别、目标语义清除与长路线巡查 | [run_camera_benchmark.sh](run_camera_benchmark.sh)、[patrol_camera.py](patrol_camera.py)、[annotate_patrol.py](annotate_patrol.py) |
| 水瓶取物与开门取香蕉 | [home_showcase.py](home_showcase.py)、[banana_door_demo.py](banana_door_demo.py)、[render_home_showcase.py](render_home_showcase.py) |
| 空地图启动后自主取水瓶 | [online_fetch_demo.py](online_fetch_demo.py)、[online_slam.py](online_slam.py)、[recognize_fetch_voice.ps1](recognize_fetch_voice.ps1) |
| 慧行伴侣牵绳导盲 | [assistive_guide_demo.py](assistive_guide_demo.py)、[assistive_links.py](assistive_links.py)、[render_assistive_guide.py](render_assistive_guide.py) |
| 位姿偏差、语义载体与移动物体对照 | [run_robustness_study.sh](run_robustness_study.sh)、[semantic_carrier_suite.py](semantic_carrier_suite.py)、[moved_object_demo.py](moved_object_demo.py) |

室内 MuJoCo 任务从多张 RGB-D 观测构建小型对象地图，使用场景内预设物体的颜色和深度。下面的 Replica 像素级语义实验则在固定 3DGS 几何上训练 DINOv3 特征，两类实验共享语义目标检索的思路。

## MuJoCo 环境与外部资产

下文命令在 `Dog_demo/experiments/collaborative_semgauss` 内运行。Linux 复现环境使用 Python 3.10，并按 [requirements-sim.txt](requirements-sim.txt) 安装依赖。渲染视频还需要提供 FFmpeg 和 Noto Sans CJK 字体，Ubuntu 对应软件包为 `ffmpeg` 和 `fonts-noto-cjk`。无桌面环境可用 `MUJOCO_GL=egl`。

- `A1_XML` 指向 MuJoCo Menagerie 的 `unitree_a1/a1.xml`，保留同目录 `assets/`。已核验的模型版本是 [Menagerie fb36886](https://github.com/google-deepmind/mujoco_menagerie/tree/fb36886b3023db08c198264e1e9956ab202c3e3b/unitree_a1)。
- `A1_POLICY` 指向 `src/unitree_guide/logs/policy_act_inference_plane.pt`。已验证的步态策略来自 [SimEnv a46d947](https://gitee.com/guoyulun/SimEnv/tree/a46d947b069f851493275e0b683cd796f570186c)，SHA-256 为 `e886847fe266e3c2f7c08825fceeaecfa75c7eac5f780b25b6d4dca173ff8bef`。
- 原始视频、权重、Replica 数据和模型缓存按原来源保存在仓库外。MuJoCo 室内任务可独立运行，Replica 批量训练与评测另外需要对应数据和 CUDA 环境。

```bash
cd Dog_demo/experiments/collaborative_semgauss
python3.10 -m venv runtime/mujoco
runtime/mujoco/bin/python -m pip install -r requirements-sim.txt
export A1_XML=/path/to/mujoco_menagerie/unitree_a1/a1.xml
export A1_POLICY=/path/to/SimEnv/src/unitree_guide/logs/policy_act_inference_plane.pt
sim_python=runtime/mujoco/bin/python
export MUJOCO_GL=egl OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2
```

## 从空地图自主取水瓶

新任务在有三道错位门洞的长室内场景运行。输入中文语音后，A1 从起点建立 `8 cm` 分辨率的占据地图。里程计先预测位姿，两层水平激光测距与已观测障碍做局部扫描匹配，再更新空闲和占据证据。前沿规划器选择可通行、能增加可见区域的观测位置，靠近静态障碍时额外由局部测距限停。移动手推车的量测用于停车让行复查，仿真中用独立射线组分离动态返回。

前方只有机载 RGB-D 相机参与物品感知。任务根据蓝色瓶盖、深度和跨视角一致性确认水瓶，近桌前重新检测，随后物理闭合双侧夹爪。A1 带瓶沿自主扫描到的空闲区域规划返航，将瓶放到起点一侧的指定托盘上。语义输出保留瓶与杯的观测点、颜色及标签，并以轻量高斯表示存盘。当前仿真支持识别瓶与杯，完整抓取任务针对水瓶。导航定位采用增量里程计与局部扫描匹配，RGB-D 在本场景使用颜色与深度。

在 Windows 的本实验目录里，将中文语音转写成任务文件。读取麦克风时省略 `-Audio`。复现实验音频可额外提供 `-MakeDemoAudio`，由中文离线合成生成 WAV 再经识别器转写。

```powershell
./recognize_fetch_voice.ps1 -Audio ./command.wav -Output ./command.json
```

把 `command.json` 传到运行 MuJoCo 的实验目录。命令也支持以 `--command '去厨房拿水瓶'` 替代语音转写，用于调试。

```bash
out=simulation/online_fetch
"$sim_python" online_fetch_demo.py --a1 "$A1_XML" --policy "$A1_POLICY" --output "$out" --command-file command.json
"$sim_python" render_online_fetch.py --a1 "$A1_XML" --execution "$out"
```

仿真报告 `fetch_mission.json` 记录出发和返回距离、扫描匹配、停车与接触、检测结果、夹持和落点。地图与轨迹在 `online_replay.npz`，RGB-D 对象级高斯在 `online_semantic_gaussians.npz`。视频在同一画面展示第三视角、机身相机和随时间增长的占据地图。把静音视频和 `video_voice_events.json` 传回 Windows 后，可叠加原始指令 WAV 和机器人语音播报：

```powershell
./add_guide_voices.ps1 -Video ./online_fetch_silent.mp4 -Cues ./video_voice_events.json -RequestAudio ./command.wav -Output ./online_fetch.mp4 -Scratch ./runtime/voice
```

## 导盲随行引导演示

模拟使用者说「带我到客厅沙发旁」。机器狗从对象级语义高斯图选中沙发，向目标附近的可走位置引导。使用者左手牵绳，绳的另一端固定在机器狗背带上。仿真根据两端距离模拟绳子收紧，用它触发随行，使用者沿机器人走过的路线前进。在遇到占道手推车或使用者落后时，机器狗停车并播报。右手白杖向身体外侧探路，每个控制周期检查整根白杖与机器狗各部件的保守净空。

```bash
out=simulation/assistive_leash
"$sim_python" assistive_guide_demo.py --a1 "$A1_XML" --policy "$A1_POLICY" --output "$out" --adaptive
"$sim_python" render_assistive_guide.py --a1 "$A1_XML" --execution "$out" --width 1920 --fps 24
```

输出包括 `guide_silent.mp4`、`voice_events.json`、`guide_result.json`、`follow_trace.csv` 和三张关键画面。报告中的 `min_cane_robot_clearance_m` 是白杖与机器狗部件包围球的最小间距下界。人体采用运动学模型，牵绳信号由挂点距离计算。对照运行可去掉 `--adaptive`，并使用独立输出目录。

将静音视频和 `voice_events.json` 带到装有中文 SAPI 语音、FFmpeg 和 ffprobe 的 Windows 环境，在本实验目录运行以下命令合成语音。命令中的路径可以换成实际文件路径。

```powershell
./add_guide_voices.ps1 -Video ./guide_silent.mp4 -Cues ./voice_events.json -Output ./assistive_guide_leash.mp4 -Scratch ./runtime/voice
```

## 输入与坐标

- 3DGS PLY 保存均值、对数尺度、四元数、不透明度的 logit 和球谐颜色。算法保持这些参数固定。
- `transforms_train.json` 和 `transforms_test.json` 采用 NeRF 的 OpenGL 相机约定。脚本将每帧位姿变换为 OpenCV 的正 Z 光轴，再按渲染分辨率缩放内参。每路相机要有各自的内参与同一地图坐标系下的逐帧位姿。
- 可选 `depth/<视角名>.npy` 存与 RGB 对齐的米制光轴深度。缺失或无效位置使用 3DGS 的 alpha 归一化期望深度。可选 `--source-manifest` 指定真实相机来源，文件格式为 `{"帧名": "A", "另一帧名": "B"}`。示例实验按相机 X 坐标中位数划分 Replica 的虚拟两路视角。

## 特征融合与可微优化

1. 用冻结的 DINOv3 ViT-B/16 提取末层图块特征。对 384×384 输入得到 24×24×768 的特征网格。先进行 L2 归一化，再用训练视角拟合的共享 PCA 压到 16 维。预处理保留图像的完整视场，并将特征网格插值到渲染分辨率。
2. 投影高斯中心并双线性采样教师特征。像素覆盖率过低、中心投影出界或深度残差过大时跳过该观测。其余观测使用 `覆盖率 × exp(-0.5 × (深度残差 / 深度容差)²)` 加权，远处容差适度放宽。每路视角内部先求加权均值，然后对实际看见该高斯的来源等权融合并归一化。
3. 每个高斯保存一个 16 维向量。按 3DGS 的近到远透明度合成得到特征图，像素权重为 `T_i α_i`，其中 `T_i = ∏_(j<i)(1−α_j)`。以 `∑ T_i α_i` 归一化合成结果。使用 `1 − cosine(渲染特征, 教师特征) + 0.3 × L1`，在覆盖率大于 0.7 的像素上训练。Adam 只更新语义向量，保留几何和颜色。旧版 gsplat 的 RGB 内核每次渲染三个特征通道，拼接后仍使用同一套投影、遮挡与混合权重。
4. 将训练视角的标注区域映射为视觉类别原型，再用余弦相似度制作二维语义图。可用 `query_map.py` 找出受观测支持的高分高斯，把相邻体素组成三维候选区域，输出中心和包围盒。坐标属于 3DGS 场景坐标系。真实导航应在完成机器人坐标对齐后，由占据地图选择物体附近可达的停靠点。

## 实验设置

所有条件共享几何、PCA、视觉原型、优化步数和留出视角。单路用 32 个 A 视角，双路用 16 个 A 和 16 个 B 视角。分别统计初始化后和梯度优化后的指标。mIoU 只统计实验预先声明且在留出视角有真值的类别，计算时保留指定类别上的错误分类和未覆盖像素。特征覆盖率按渲染覆盖率与特征向量非零判定。共同覆盖特征余弦只在所有条件都覆盖的像素上比较。

补充实验固定以上设置，改用训练视角标签拟合的类别加权岭回归作为二维分类读出。它与视觉原型共用同一组高斯语义特征。可直接对留出视角的 DINOv3 教师特征应用同一读出，测量二维参考成绩，用于观察跨视角渲染带来的差距。

本次实验使用 Replica `apartment_0`、已有 RGB 3DGS 和预先生成的标定图像。3DGS 几何检查点使用该数据的训练视角，并由 Replica 网格采样点初始化。算法评测衡量固定几何上的语义效果。实机多设备标定、动态场景、在线几何更新和自由文本检索需要各自的数据与验证。标注只用于构建共有的视觉类别原型和留出视角计分，特征融合和渲染优化使用图像教师特征。

## 复现 Replica 语义训练

`run_hxbl.sh` 默认复用实验机的 `fqec` 和 `drsplat` 环境及只读资产。在其他主机上，通过 `SEMGAUSS_FEATURE_ENV`、`SEMGAUSS_RENDER_ENV`、`SEMGAUSS_SCENE` 和 `SEMGAUSS_GEOMETRY` 指定 Conda 环境、标定数据目录和 3DGS PLY。渲染已验证 PyTorch 2.2.1+cu121 与 gsplat 0.1.11，依赖对应的 CUDA 编译工具链。特征环境使用 PyTorch 2.5.1+cu121。

将 [DINOv3 官方源码](https://github.com/facebookresearch/dinov3) 放在 `third_party/dinov3/`，并将 [ViT-B/16 LVD-1689M](https://huggingface.co/facebook/dinov3-vitb16-pretrain-lvd1689m) 的 `model.safetensors` 放在 `weights/`。特征脚本将权重映射到官方实现并校验名称和形状。`SEMGAUSS_REUSE_CACHE=1` 读取已有缓存，缓存路径可用 `SEMGAUSS_CACHE` 指定。Replica 批量实验还依赖事先准备好的标定视图和 RGB 3DGS 检查点。

```bash
OMP_NUM_THREADS=4 bash run_hxbl.sh results_apartment
SEMGAUSS_REUSE_CACHE=1 OMP_NUM_THREADS=4 bash run_hxbl.sh results_apartment_rerun
SEMGAUSS_REUSE_CACHE=1 SEMGAUSS_DECODER=linear OMP_NUM_THREADS=4 bash run_hxbl.sh results_apartment_linear
~/miniforge3/envs/drsplat/bin/python query_map.py results_apartment/semantic_gaussians.npz table
```

`metrics.json` 含视角列表、实验协议、分组指标、逐视角指标和训练进度。`semantic_gaussians.npz` 含几何、高斯语义向量和类别原型，`semantic_points.ply` 是便于点云软件打开的彩色高斯中心预览。每张 PNG 包含原图、3DGS 颜色、人工语义标签、单路和双路结果，以及桌子原型相似度叠图。

## 四足仿真任务

任务输入为类别 `sofa`。`sim_navigation.py` 读取已有的语义地图，运行 `query_map.py` 的三维聚类检索。在相邻的可行走栅格选择停靠位姿，按净空加权的八邻域 Dijkstra 规划路线。MuJoCo 里的 Unitree A1 使用 SimEnv 的平地 TorchScript 步态策略和关节 PD 电机力矩执行路径。跟踪器读仿真位姿，录制物理步行、碰撞和终点日志。Replica NavMesh 提供静态可行走几何，仿真碰撞由栅格合并形成的代理盒表示。运行后，`verify_navigation.py` 用 Replica 的独立实例标注，在机器人实际终点位姿离线渲染参考图。

以下命令沿用上面的 A1 模型和 MuJoCo 环境。实验机提供已经安装 Habitat-Sim 的 `replica_py39` 环境和 Replica 场景。如在其他主机运行，请替换 `storage` 与 `habitat`。

```bash
storage="$HOME/fqec_workspace/storage"
scene="$storage/data/replica_v1/apartment_0/habitat"
habitat="$storage/envs/replica_py39/bin/python"
out=simulation/sofa_rerun
"$habitat" prepare_navigation.py "$scene/mesh_semantic.navmesh" simulation/nav_grid.npz
MUJOCO_GL=egl OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 "$sim_python" sim_navigation.py \
    --grid simulation/nav_grid.npz --semantic-map results_apartment/semantic_gaussians.npz \
    --a1 "$A1_XML" --policy "$A1_POLICY" --output "$out"
EGL_PLATFORM=surfaceless "$habitat" verify_navigation.py \
    --mission "$out/mission.json" --scenario "$scene" --grid simulation/nav_grid.npz
```

`mission.json` 中的终点误差是机器人基座到规划停靠点的距离。`goal_verification.json` 记录沙发实例在起点和终点参考视野中的面积。实例标签只用于运行后核对。

## 机身 RGB-D 相机评测

将上面的 `out` 设为 `simulation/camera_benchmark`，给 `sim_navigation.py` 增加 `--record-camera` 后重跑。MuJoCo 每 0.4 秒保存机身固定相机的实际光学位姿和时间戳。Habitat-Sim 用这批位姿渲染相同场景的 RGB、深度和独立实例标注。评测只把实例标注用于计分和核对待编辑的预测 ID。

```bash
out=simulation/camera_benchmark
EGL_PLATFORM=surfaceless "$habitat" capture_robot_camera.py \
    --poses "$out/camera_poses.npz" --scene "$scene" --output "$out/frames"
bash run_camera_benchmark.sh "$out"
```

识别时复用冻结 DINOv3、训练视角 PCA 和类别原型。地图只在渲染深度与当前 RGB-D 深度一致时参与分数融合。二维预测连通区域由深度反投影到三维，按类别与位置跨帧关联。符合条件的物体至少在两个相隔 0.12 米或 10 度的视角中可见，每帧至少有 300 个实例像素。实例识别要求同一预测轨迹满足类别与掩膜 IoU 阈值。墙、地板、天花板不进入物体计数。

编辑从预测轨迹掩膜反投影三维表面，结合多帧投影投票和同类高斯空间邻近性选择写入范围。地图副本将选中高斯的语义特征清零。用同一批机载相机位姿重新渲染，要求编辑前目标类别标签覆盖至少 15% 的真值区域，编辑后目标类别像素减少至少 80%，在该真值区域的残留不超过 10%。另外逐元素核对高斯几何、透明度及未选中高斯的语义向量。`benchmark.json` 记录对象级识别、编辑前后计数与非目标区域的渲染标签变化。

迁移采集结果时将 `frames.json`、RGB 图片和 `rgbd_ground_truth.npz` 放在同一目录。评测会优先从采集目录读取图片，也兼容旧版清单。复用其它语义图时，可用 `SEMGAUSS_CAMERA_MAP`、`SEMGAUSS_CACHE` 与 `SEMGAUSS_CAMERA_LOOKUP` 指定地图、PCA 缓存与实例计分文件。

参考资料 [3DGS](https://repo-sam.inria.fr/fungraph/3d-gaussian-splatting/) · [DINOv3](https://arxiv.org/abs/2508.10104) · [Replica](https://github.com/facebookresearch/Replica-Dataset)

## Dog_demo 完整取物仿真

`dog_fetch_demo.py` 复现 Dog_demo 的固定室内取物流程。MuJoCo 中的 A1 依次走到桌前、用机身 RGB-D 相机估计蓝色瓶盖位置、对齐夹爪、夹住瓶体并抬起、倒退脱离桌沿、带载转身及返航，然后将瓶放在起点旁的绿色区域。腿部复用 SimEnv 已有步态策略，手臂用四轴轻量模型和两个可控夹爪模拟 D1 的任务功能。桌位和停靠位置为场景配置，导航读取仿真位姿。视觉使用颜色分割与深度反投影，瓶体是自由刚体，夹持和放置由接触求解器计算。真值瓶体位姿用于结果核验。

```bash
"$sim_python" dog_fetch_demo.py \
    --a1 "$A1_XML" --policy "$A1_POLICY" --output simulation/dog_fetch_rerun --video
```

`fetch_mission.json` 记录阶段事件、实测搬运高度、夹持接触和放置结果。`fetch_trace.csv` 记录逐步机器人、瓶体和夹爪坐标。放置验收检查瓶底中心落点、瓶体直立、最终一秒的稳定性和底面支承。`bottle_detection.png` 显示机身相机定位的目标区域，`fetch_raw.mp4` 是原始录像。

## 长路线机身相机物品识别

`patrol_camera.py` 在几何可行走区域选多处观察点，从实际 A1 仿真位姿采样。`capture_robot_camera.py` 复用这些相机位姿渲染 Replica RGB-D。`annotate_patrol.py` 用已有 Grounding DINO Tiny 的文本词表给 RGB 帧画中文物品名和检测框，再以独立 Replica 实例标签评测。框评测与此前 SemGauss 的掩膜 IoU 单独报告。后者复用 `camera_benchmark.py --recognition-only` 运行长路线对照。

```bash
storage="$HOME/fqec_workspace/storage"
scene="$storage/data/replica_v1/apartment_0/habitat"
detector=/path/to/grounding-dino-tiny
out=simulation/house_patrol_rerun
OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 "$sim_python" patrol_camera.py \
    --grid simulation/nav_grid.npz --a1 "$A1_XML" --policy "$A1_POLICY" --output "$out"
EGL_PLATFORM=surfaceless "$storage/envs/replica_py39/bin/python" capture_robot_camera.py \
    --poses "$out/camera_poses.npz" --scene "$scene" --output "$out/frames" --width 576 --height 384
HF_HUB_OFFLINE=1 "$sim_python" annotate_patrol.py --capture "$out/frames" \
    --model "$detector" --output "$out/annotated" \
    --lookup "$scene/info_semantic.json" --verified-only
```

核验要求类别正确、框 IoU 至少 0.50，且同一真值物体在另一相隔至少 0.12 米或 10 度的视角也通过同一条件。`--verified-only` 用于让画面只显示通过核验的预测框，评测仍读取完整预测。`--real` 接收实拍 JPEG 序列并显示模型预测，无实例真值时不计算这些指标。

标注程序还用到 `transformers` 和 `torchvision`，以及本地的 [Grounding DINO Tiny](https://huggingface.co/IDEA-Research/grounding-dino-tiny) 模型目录。

## 双来源位姿偏差鲁棒性研究

`robustness_protocol.json` 固定六个 Replica 场景、留出视角、扰动等级、三组扰动种子和主比较。数据准备独立渲染 RGB-D 深度，并用与融合及测试均分离的训练视角拟合标签读出。`registration_robustness.py` 将第二路点云对齐至可信来源，使用未参与配准的深度视角检查修正。`robustness_study.py` 比较单来源、均匀、深度门控、未经验证 ICP、经验证 ICP 和干净位姿参考。

```bash
out=simulation/pose_robustness_rerun
bash run_robustness_study.sh "$out"
"$HOME/miniforge3/envs/fqec/bin/python" summarize_robustness.py --study "$out" --output "$out/summary"
```

`SEMGAUSS_STUDY_PHASE=prepare` 只准备缓存，`SEMGAUSS_STUDY_PHASE=evaluate` 只评测。每次运行保存协议哈希。汇总器要求每个场景的预定条件与方法全部完成，先在场景内平均扰动种子，再对独立场景做配对重采样。

## 公寓语义取物演示

场景先从六张 RGB-D 观测建立物品地图，再输入“去厨房拿水瓶，然后带回来”。地图检索返回目标位置，机器人根据可通行栅格选择观察点，进入厨房用机身相机复核，之后按物理接触完成水瓶的夹取、返航和放置。已入图的四个物品为苹果、香蕉、水瓶和水杯。识别使用演示物品的颜色与深度，物理夹取参数适配本轮水瓶。双视角画面从同一条物理状态轨迹同步渲染。

```bash
run=simulation/home_task_rerun
"$sim_python" home_showcase.py \
    --a1 "$A1_XML" --policy "$A1_POLICY" --output "$run" \
    --command '去厨房拿水瓶，然后带回来。'
"$sim_python" render_home_showcase.py \
    --a1 "$A1_XML" --execution "$run" --width 1920 --fps 24
```

同一套架构也支持“打开客厅门，拿香蕉回来”的独立演示。门的电机在夹爪接触实体按钮并压下滑动关节后才启动。机器人等门开到位再通行，按房间选择客厅的香蕉，夹取和放置仍由接触求解。夹住长形香蕉后先倒退出门洞再转身。

```bash
run=simulation/banana_door_rerun
"$sim_python" banana_door_demo.py \
    --a1 "$A1_XML" --policy "$A1_POLICY" --output "$run"
"$sim_python" render_home_showcase.py \
    --a1 "$A1_XML" --execution "$run" --width 1920 --fps 24
```

## 六个语义地图对照

`semantic_carrier_suite.py` 复用 `pose_robustness_r1` 已准备好的六场景缓存。比较当前 RGB、二维关键帧、外置体素和内嵌高斯，分开汇总完整留出集、近视角与远视角、中心 RGB 缺失区域。运行使用 `run_robustness_study.sh` 的 drsplat CUDA 环境。`instance_map_demos.py` 读取 `banana_door_02` 实测地图和轨迹，复核跨房间同名查询及单实例语义清除。

```bash
root=simulation/six_semantic_tests
"${SEMGAUSS_RENDER_ENV:-$HOME/miniforge3/envs/drsplat}/bin/python" semantic_carrier_suite.py \
    --study simulation/pose_robustness_rerun --output "$root/carriers"
"$sim_python" instance_map_demos.py --execution simulation/banana_door_rerun \
    --a1 "$A1_XML" --output "$root/instances"
"$sim_python" moved_object_demo.py \
    --a1 "$A1_XML" --policy "$A1_POLICY" --output "$root/moved_refresh"
"$sim_python" render_home_showcase.py \
    --a1 "$A1_XML" --execution "$root/moved_refresh" --third-only
```

给 `moved_object_demo.py` 加 `--old-map-only` 并改用 `moved_old` 输出目录，可跑出依赖旧坐标的抓取对照。在本场景中遇到抓取失败是预期结果，记录保存在输出目录。`moved_comparison_still.py` 用两个物理分支的回放生成直观对比图。
