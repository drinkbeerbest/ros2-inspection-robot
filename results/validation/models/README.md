# 实验楼建模回归数据

[运行与模型说明](../../../docs/建模与验收.md) · [本轮汇总](runs.csv) · [早期对照](initial/runs.csv)

在 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11.10.2、Xvfb 和 Mesa 软件渲染环境中运行。云端容器有 2 个逻辑 CPU 的计算配额和 8 GiB 内存上限。所有巡检运行均使用 `gui:=false rviz:=false`，包括前置相机渲染、真实激光消息、Nav2 和扫码。容器时钟用于记录时间戳。这里没有 VirtualBox 的界面帧率数据。

本目录的测试以主分支 `dffcf33` 的受阻判定和激光失效保护为基础，测试内容对应建模提交 `7c58632`。无障碍场景使用固定顺序，动态场景使用学习型策略。每个名称对应一份事件 CSV 和一份汇总 JSON，日志中的临时绝对路径已替换为同目录的文件名。

- `verified_order` 按实际核验时间排列。资产编号以汇总中 `expected_asset_id`、`observed_asset_id` 和 `status` 为准。
- `sim_duration_s` 是调度器从启动任务到结束的仿真秒数。仿真第 15 秒开始巡检。
- `median_rtf` 取 `gz stats -p` 在第 20 到 140 仿真秒内未暂停样本的中位数。另一个指标 `interval_rtf` 使用首末样本的仿真时间差除以现实时间差。
- `standard_crossing_solo` 独立运行。其余本轮任务存在并发窗口，最多有三个不同 ROS 域的仿真实例共享计算资源。不能用这些单次记录推断两档的相对加速比。
- `standard_crossing_stress` 保留了异常样本。行人清除后仍出现多次规划与恢复失败，最后只核验了 D 和 A。该次不能算作四站通过。

[独立运行的 RTF 样本](standard_crossing_solo_rtf.csv)保留了原始三列数值。[CPU 与内存样本](standard_crossing_resources.csv)从启动后约 60 秒起每秒记录一次，共 45 次。Linux psutil 对同一组 17 个启动进程及子进程采样，CPU 按一个逻辑核心为 100% 计，内存使用比例分摊共享页的 PSS。平均 CPU 为 75.8%，平均合计 PSS 为 719.8 MiB。采样未包含 Gazebo 图形客户端、RViz、Xvfb 和操作系统本身。

早期对照目录包含原始提交 `b55feab` 的无障碍基线与合入主分支新判定逻辑前的模型测试。轻量版横穿并发样本有一次误切换，单独复测时横穿阶段没有其他巡检实例，之后别的测试开始运行。早期对照和本轮使用了不同版本的受阻逻辑，需分开解读。

复测时在仓库根目录加载工作空间，选择一个场景，等到 `run_end` 后再终止并启动下一次。无桌面时可按下例运行。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a ros2 launch inspection_bringup lab_inspection.launch.py \
  gui:=false rviz:=false quality:=standard scenario:=crossing strategy:=learned \
  log_dir:=/tmp/inspection_standard_crossing
```
