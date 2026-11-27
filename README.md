# 基于 ROS2 的动态环境感知与智能自适应调度的室内巡检机器人系统

在 Gazebo 仿真楼宇中完成多点巡检的 ROS2 机器人系统：自主建图、定位、导航，并在通道被动态障碍占用时调整任务顺序——短时干扰继续等待，持续受阻则暂缓当前目标、转去其他巡检点，等障碍解除后再返回完成。

实验楼演示设有 A–D 四个扫码站点，分别是网络机柜、配电柜、实验室入口和走廊环境监测终端。机器人到站后用相机识别对应设备的二维码，检查结果与任务切换写入同一次运行记录。启动方式和验收流程见[实验楼设备巡检](docs/实验楼设备巡检.md)。

## 功能特性

- **完整导航链路**：SLAM Toolbox 建图、AMCL 定位、NavFn 全局规划、DWB 局部控制
- **任务级状态感知**：C++ 节点融合激光雷达、里程计与目标位姿，输出距离、进度、前方净空、受阻时长与持续受阻标志
- **三种调度策略**：
  - `fixed`：固定顺序，不切换任务
  - `rule`：就近选择，持续受阻超过 8 s 暂缓
  - `learned`：地图几何特征预测通行代价，结合优先级、距离与暂缓惩罚评分，阈值随优先级与重试次数自适应
- **暂缓与恢复**：被暂缓任务进入冷却队列，障碍解除后可重新派发并标记 `recovered`
- **动态障碍场景**：通过 Gazebo 服务在门洞动态放置/移除障碍箱，支持按任务触发或按绝对仿真时刻触发
- **可复现实验**：决策日志 CSV、汇总 JSON、策略对比图、任务时间线图、模型交叉验证图

## 系统结构

```text
Gazebo (/scan, /odom, /cmd_vel)
        │
        ▼
slam_toolbox ──/map──► map_server ──► Nav2 (AMCL/NavFn/DWB)
        ▲                                   ▲
        │                                   │ NavigateToPose
        │                                   │
  task_state_node (C++) ──/inspection/task_state──► scheduler_node (Python)
        ▲                                   │
        └──/inspection/current_task(_id)────┘
                                            │
                     scenario_manager ◄─────┴──/inspection/event
```

| 包 | 说明 |
| --- | --- |
| `inspection_interfaces` | 自定义消息 `TaskState`、`TaskEvaluation` |
| `inspection_state` | C++ 任务状态分析节点 |
| `inspection_scheduler` | Python 调度、场景控制、学习模型与实验工具 |
| `inspection_bringup` | 仿真世界、机器人模型、地图、Nav2 配置与 launch |

## 环境依赖

- Ubuntu 22.04
- ROS2 Humble
- Gazebo Classic 11
- Python 3.10（numpy、scipy、Pillow、PyYAML、matplotlib）
- `wpr_simulation2`（机器人模型来源，需位于 `~/ros2_ws/src/wpr_simulation2`）

## 快速开始

源码位于中文路径，`rosidl` 生成会失败，因此通过 ASCII 符号链接构建：

```bash
mkdir -p ~/.cache/inspection_ws
ln -sfn "/home/fyx/桌面/机器人大作业/src" ~/.cache/inspection_ws/src
cd ~/.cache/inspection_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
colcon build
```

一键启动（默认 `learned` 策略，打开 Gazebo 与 RViz，约 4 分钟跑完四个巡检点）：

```bash
bash "/home/fyx/桌面/机器人大作业/scripts/start_demo.sh"
```

切换策略或启用封堵场景：

```bash
bash "/home/fyx/桌面/机器人大作业/scripts/start_demo.sh" strategy:=rule
bash "/home/fyx/桌面/机器人大作业/scripts/start_demo.sh" strategy:=learned auto_block_at:=15.0 auto_block_name:=door_a auto_clear_at:=180.0
```

停止所有进程：

```bash
bash "/home/fyx/桌面/机器人大作业/scripts/stop_all.sh"
```

自动演示封堵与恢复（加障 → 观察 120 s → 撤障 → 等待恢复，脚本实时打印调度事件）：

```bash
bash "/home/fyx/桌面/机器人大作业/scripts/demo_scenario.sh"
```

## 实验场景

| 场景 | 封堵位置 | 封堵时段（仿真时间） | 考察点 |
| --- | --- | --- | --- |
| S1 短时干扰 | 西房间门洞 `door_b` | 任务 B 开始后 45 s 内 | 短时占用是否值得等待 |
| S2 长时封堵 | 东房间门洞 `door_a` | 15 s 至 180 s | 持续受阻能否切换并恢复 |

## 实验结果

| 场景 | fixed | rule | learned |
| --- | --- | --- | --- |
| S1 短时干扰 | 2/4，312.0 s，58.12 m | 4/4，238.8 s，42.96 m | 4/4，237.5 s，43.00 m |
| S2 长时封堵 | 3/4，409.5 s，62.33 m | 4/4，342.5 s，60.61 m，1 切换/1 恢复 | 4/4，337.3 s，60.50 m，1 切换/1 恢复 |

![策略对比](results/figures/comparison.png)

![任务时间线](results/figures/timeline.png)

学习型通行评估在 120 条地图几何样本上做 5 折交叉验证，岭回归 MAE 0.050、RMSE 0.064、R² 0.994、排序正确率 0.994，被选为运行时模型。

![模型交叉验证](results/figures/model_cv.png)

运行界面：

![RViz 运行界面](results/figures/rviz_runtime.png)

## 文档

- [结题报告](docs/结题报告.md)
- [复现手册](docs/复现手册.md)

## 目录结构

```text
├── src/
│   ├── inspection_interfaces/      自定义消息
│   ├── inspection_state/           C++ 状态分析节点
│   ├── inspection_scheduler/       Python 调度、场景控制、学习与实验工具
│   └── inspection_bringup/         仿真场景、地图、Nav2 配置与 launch
├── scripts/                        构建、采集、实验与一键启动脚本
├── results/                        实验日志、数据集、图表
└── docs/                           报告与复现手册
```

## 说明

- 学习模型当前使用由地图几何生成的代理标签训练（真实导航采样在 4 核虚拟机上稳定性不足），预测值反映几何通行难度；补采真实样本后可重新训练。
- 仓库不包含开题报告等课程材料。
