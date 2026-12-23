# 基于 ROS2 的动态环境感知与智能自适应调度的实验楼巡检机器人系统

面向高校实验楼与设备机房等动态室内场景的 ROS2 自主巡检机器人系统：集成 **SLAM 在线建图、Nav2 自主定位与导航、C++ 任务级受阻状态感知、Python 学习型自适应任务调度** 以及 **前置相机设备二维码视觉核验闭环**。面对走廊行人短时穿行时保持等待不误切换；面对维修推车长时封堵机房门洞时主动暂缓当前目标、先完成其他站点，待通道恢复后自动重访并标记 `recovered`。

**动态调度升级**　使用 `strategy:=dqn` 启用 Dueling Double DQN。遇到受阻时，模型在等待、沿 Nav2 可通行路径绕行和切换巡检站之间选择，保留原有策略作对照。详见[动态调度、复现实验与限制](docs/动态调度.md)。

[Gazebo 八场景复测](docs/调度复测.md)中，修复后的 DQN 通过了 32 次站点核验。平均耗时从 138.91 秒降至 122.84 秒，原规则为 132.21 秒。每场景每组仅测一次，平均优势主要来自慢速横穿。默认策略仍为 `learned`，复现时请显式加载重训权重。

[虚拟机运行建议、模型说明与实测记录](docs/建模与验收.md)

![实验楼走廊中的巡检机器人，绿色灯带表示任务进行中](docs/models/robot.jpg)

## 核心功能与亮点

- **真实感实验楼多房间仿真**：包含网络机房、配电间、电子实验室、设备维修间与公共走廊，内置设备模型、站位标识与四个资产二维码（`NET-R01`、`PWR-C01`、`LAB-E01`、`ENV-S01`）。详细验收说明见 [实验楼设备巡检](docs/实验楼设备巡检.md)。
- **视觉核验巡检闭环**：自定义轻量化机器人外壳与前置高位单目相机（`/inspection/camera/image_raw`），到站后 6 秒内通过 `cv_bridge + pyzbar` 实时解码比对设备资产号，匹配即记为 `verified`，未识码或错码自动触发重试并写入结构化台账。
- **C++/Python 异构解耦架构**：
  - `task_state_node`（C++17）：10 Hz 融合激光雷达前向扇区净空与 4 s 位移进度窗口，采用迟滞累加/衰减滤波识别短时干扰与持续受阻；
  - `scheduler_node`（Python 3）：维护任务队列、执行多策略评分与自适应阈值切换、完成视觉扫码验收、发布 RViz 可视化标记与事件日志。
- **基于真实导航采样的学习型通行代价预测**：在第二版实验楼仿真中实采 Nav2 真实通行耗时（20 条有效轨迹），提取 8 维栅格地图几何特征，经 5 折交叉验证比较岭回归、回归树与随机森林，**非线性回归树以 MAE 0.888、RMSE 1.178、排序正确率 0.717 胜出**，融合任务优先级与暂缓惩罚实现智能调度。
- **完整建图与导航链路**：支持 `slam_toolbox` 在线异步建图（已适配第二版实验楼）、`map_server` 地图加载与 Nav2（AMCL + NavFn + DWB）自主导航。

## 系统架构

```text
Gazebo (/scan, /odom, /cmd_vel, /inspection/camera/image_raw)
        │
        ▼
slam_toolbox ──/map──► map_server ──► Nav2 (AMCL / NavFn / DWB)
        ▲                                      ▲
        │                                      │ NavigateToPose
        │                                      │
  task_state_node (C++) ──/inspection/task_state──► scheduler_node (Python)
        ▲                                      │     (ML调度 + QR核验)
        └──/inspection/current_task(_id)───────┘
                                               │
                        scenario_manager ◄─────┴──/inspection/event
```

| 功能包 | 语言 | 说明 |
| --- | --- | --- |
| `inspection_interfaces` | ROS2 IDL | 自定义消息 `TaskState`、`TaskEvaluation` |
| `inspection_state` | C++17 | 任务级受阻状态感知与障碍位置估计节点 |
| `inspection_scheduler` | Python 3 | 多策略调度、二维码核验、动态障碍管理、真实数据采样与模型训练 |
| `inspection_bringup` | C++ / Launch / URDF / SDF | 实验楼仿真世界、轻量化机器人与相机模型、地图、Nav2/SLAM/RViz 配置 |

## 环境依赖

- Ubuntu 22.04 LTS + ROS2 Humble + Gazebo Classic 11
- ROS2 依赖：`ros-humble-gazebo-ros-pkgs`、`ros-humble-gazebo-dev`、`libgazebo-dev`、`ros-humble-navigation2`、`ros-humble-nav2-bringup`、`ros-humble-slam-toolbox`、`ros-humble-xacro`、`ros-humble-robot-state-publisher`、`ros-humble-cv-bridge`
- Python 依赖：`python3-pyzbar`、`python3-numpy`、`python3-scipy`、`python3-pil`、`python3-yaml`、`python3-matplotlib`（无头批跑建议安装 `xvfb`）
- 底盘网格资源：`wpr_simulation2`（位于 `~/ros2_ws/src/wpr_simulation2` 并已完成编译）

## 快速开始

在仓库根目录（英文路径下）编译：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
colcon build --base-paths src --symlink-install
source install/setup.bash
```

### 一轮展示等待、绕行和切站

启动脚本默认选择轻量版 `demo`，同时打开 Gazebo 与 RViz，自动使用 Dueling Double DQN 和包内的 `calibrated_ddqn.npz`。脚本会先调用 `stop_all.sh` 清理已有仿真进程。要保留其他 ROS 进程，请使用[综合演示说明](docs/综合演示.md)中的独立启动命令。

```bash
bash scripts/start_demo.sh
```

在 4 vCPU、约 12 GB 内存、128 MB VMSVGA 的 VirtualBox 上，建议先只打开一个窗口。同一时刻运行一条启动命令。

```bash
# 看三维外观，使用标准模型
bash scripts/start_demo.sh quality:=standard gui:=true rviz:=false

# 看地图和前置相机，使用轻量模型
bash scripts/start_demo.sh quality:=lite gui:=false rviz:=true

# 在加载了 ROS 工作空间的另一个终端测量仿真速度及传感器频率
python3 scripts/check_sim_rate.py
```

也可以单独指定场景和策略。

```bash
bash scripts/start_demo.sh
bash scripts/start_demo.sh scenario:=demo_pair strategy:=learned
bash scripts/start_demo.sh scenario:=clear strategy:=fixed
bash scripts/start_demo.sh scenario:=crossing strategy:=learned
bash scripts/start_demo.sh scenario:=maintenance strategy:=rule

# 在虚拟机上查看 DQN 决策、可用动作和障碍物跟踪
bash scripts/start_demo.sh scenario:=mixed strategy:=dqn quality:=lite gui:=false rviz:=true

# 手动随机放置/移除障碍物演示（不自动生成障碍）
bash scripts/start_demo.sh scenario:=clear
```

综合演示中，机器人在前往 A 站的走廊上依次遇到行人、箱子和维修推车。观察 RViz 中的 `WAIT`、`DETOUR` 和 `SWITCH A -> D`，再看 D 站核验和 A 站重访。障碍按位置触发，动作由模型在线选择。原双障碍演示可用 `scenario:=demo_pair`，八场基准中的 `mixed` 保持不变。直接运行实验楼 launch 且不指定场景时，默认仍是 `maintenance` 和 `learned`。

手动放障模式下，调度器会在受阻后 12 秒重试，单轮最多重试 5 次并自动进入最多 3 轮恢复，重新出发前清理代价地图；AMCL 定位异常时会被拦截并通过里程计位姿自动拉回，避免落入封闭区域反复规划失败。

启动第二版实验楼在线 SLAM 建图：

```bash
ros2 launch inspection_bringup slam.launch.py
```

停止所有仿真与导航进程：

```bash
bash scripts/stop_all.sh
```

## 实验楼多策略对比结果（历史实验）

下表保留结题报告的实验数据。新模型的回归结果见[建模与验收](docs/建模与验收.md)。

| 场景 | 策略 | 核验完成 | 总耗时 (s) | 行驶里程 (m) | 切换 / 恢复 | 关键表现 |
| --- | --- | --- | --- | --- | --- | --- |
| `crossing`（行人短时横穿 4 s） | `fixed` | 4/4 | 155.0 | 27.27 | 0 / 0 | 固定顺序完成，A 于 45.8 s 核验 |
| `crossing`（行人短时横穿 4 s） | `rule` | 4/4 | 114.3 | 18.84 | 0 / 0 | 纯就近最快，但高优先级机房 A 拖至 112.3 s 才完成 |
| `crossing`（行人短时横穿 4 s） | `learned` | **4/4** | **149.5** | **25.84** | **0 / 0** | 0 误切换，高优先级机房 A 最快（41.4 s）核验完成 |
| `maintenance`（推车封堵机房 58 s） | `fixed` | 4/4 | 205.8 | 26.60 | 0 / 0 | 门外死等重试 3 次，耗时最长 |
| `maintenance`（推车封堵机房 58 s） | `rule` | 2/4 | 245.3 | 17.74 | 5 / 0 | 遇封堵后在 A/D 间震荡切换 5 次，A、D 均失败 |
| `maintenance`（推车封堵机房 58 s） | `learned` | **4/4** | **159.5** | **25.10** | **1 / 1** | 1 次暂缓→先完成 B/C→解封后恢复 A→D，耗时比 `fixed` 降 **22.5%** |

![实验楼地图与扫码站点](results/figures/map_points.png)

![多策略实验对比](results/figures/comparison.png)

![学习策略任务时间线](results/figures/timeline.png)

![真实导航样本 5 折交叉验证](results/figures/model_cv.png)

## 文档索引

- [结题报告](docs/结题报告.md)
- [复现手册](docs/复现手册.md)
- [虚拟机建模与验证](docs/建模与验收.md)
- [实验楼设备巡检验收说明](docs/实验楼设备巡检.md)
