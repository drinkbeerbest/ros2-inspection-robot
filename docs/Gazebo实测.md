# Gazebo 动态调度实测

## 运行设置

使用实验楼轻量模型、Gazebo Classic 11.10.2、ROS 2 Humble、Nav2 和原有二维码核验流程。用 Xvfb 提供相机渲染，关闭 Gazebo 客户端和 RViz。测试在云端 Linux 主机的独立运行环境中完成，和个人电脑上的 VirtualBox 性能可能不同。受磁盘容量限制，运行库、构建产物和原始日志均放在内存盘。各组按场景串行运行，最多同时运行两个正式对照实例，分别隔离 ROS 与 Gazebo 网络。没有加速物理时钟。

每个场景从起点重新启动。时间从调度器开始巡检到任务队列结束，以仿真秒计，不含 ROS 和 Gazebo 启动。每一轮必须满足以下条件才能计入耗时对比。

- A、B、C、D 四站全部完成，实际扫描的二维码均与期望资产号一致。
- 场景触发次数正确，畅通为 0 次，混合为 2 次，其余各 1 次。
- 没有降级到其他策略，且保存了任务摘要。

没有要求神经网络必须选某个动作才算成功。记录的 WAIT 和 DETOUR 是决策请求次数，实际暂缓任务见 `switches`。绕行仍由 Nav2 执行。场景已触发不代表一定挡住机器人，未采取动作也不等于漏检。

## 从校准数据到复测

初次排查发现，使用最新 TF 代替扫描时刻的 TF，会在转向时把静止墙面误判为移动障碍。宽推车按圆形处理还可能把相邻通道一起判为不可通行。校准后使用带时间戳的扫描队列，按实际观测到的表面到路径的距离判断受阻，保留原控制器和安全保护。

- [校准用无障碍路线](../results/gazebo/calibration/clear.csv)依次到达 B、C、A、D。用四段静态路径长度和到站时间拟合 `行驶秒数 = 3.65283 + 4.7618 × 路程（米）`，最大相对残差约 8.18%，扫码用时中位数 0.2 秒。固定项合并了转向、加减速和到站等开销。
- 取每帧雷达点到静态障碍物距离的第三大值，因为聚类至少需要 3 个点。用 [1,195 帧残差](../results/gazebo/calibration/residuals.csv)的第 99 百分位，将静态地图过滤距离从 0.15 米调至 0.25 米。该参数用于实验楼，靠墙的小障碍可能因此更难分辨。Nav2 仍直接订阅原始扫描。
- [原版诊断记录](../results/gazebo/before/runs.csv)中，畅通场景出现两次误绕行。原版维修场景在清障后继续等待，发生目标超时，结束时只核验了三站，未形成完整摘要。该轮只用于排查，未纳入前后耗时均值。调试时有一轮相机插件未加载及一轮因 TF 降级，均未当作正式结果。运行环境切换中断的局部封堵和混合场景从头重跑，不拼接片段。
- 训练仍在 Gymnasium 事件环境进行。单一随机种子 412，训练 10,000 轮，独立验证集选出第 7,400 轮。训练过程约 423 秒，与仿真并发运行。[训练记录](../results/gazebo/retrained/learning.csv)中 `seconds` 表示验证集平均巡检耗时，不是训练墙钟时间。
- 同一校准环境的 400 轮留出测试中，[原权重](../results/gazebo/original.csv)平均 118.404 秒，[新权重](../results/gazebo/retrained/compare.csv)平均 118.417 秒，均完成全部站点。两者几乎持平。不能将旧报告中 133.91 秒与这里的 118 秒直接相减作为收益，仿真计时模型已经改变。

## 复现

在项目根目录，先按 [动态调度说明](动态调度.md) 准备 Python 训练环境。仓库自带用于拟合的数值数据。以下命令在独立目录复算，避免覆盖已发布的记录。

```bash
out=/tmp/inspection-retrain
mkdir -p "$out"
python3 training/calibrate.py results/gazebo/calibration/{clear.csv,residuals.csv} > "$out/calibration.json"
cmp "$out/calibration.json" results/gazebo/calibration/calibration.json
python3 training/train.py --calibration "$out/calibration.json" --output "$out"
python3 training/compare.py --calibration "$out/calibration.json" --model "$out/weights.npz" --output "$out/compare.csv"
```

如需重新采集无障碍路线，启动时加上 `record_scans:=true` 和 `scenario:=clear`。使用新的事件 CSV 和同名 .scan 文件运行 `python3 training/calibrate.py 事件.csv 残差.csv --scans 事件.scan`。雷达记录只用于校准，默认关闭。新拟合的 `map_clearance_m` 需在目标地图上复核后再更新跟踪器，脚本不自动改写安全参数。

加载 ROS 和项目工作空间后，按以下方式运行单个场景。原来的默认调度策略仍为 `learned`，单独指定 `strategy:=dqn` 时仍使用原版网络。以下命令显式选用重训权重。

```bash
weights="$PWD/src/inspection_scheduler/models/calibrated_ddqn.npz"
ros2 launch inspection_bringup lab_inspection.launch.py quality:=lite strategy:=dqn scenario:=maintenance dqn_weights:="$weights" gui:=false rviz:=true
```

单独批跑时关闭其他仿真实例。在两个独立目录分别运行基线与候选策略，每次运行在目录下生成带时间戳的子目录。可将 `--repeats` 提高至 5 以观察运行波动。

```bash
root="$(mktemp -d)"
weights="$PWD/src/inspection_scheduler/models/calibrated_ddqn.npz"
python3 scripts/benchmark_scheduling.py --strategies rule --repeats 1 --output "$root/rule"
python3 scripts/benchmark_scheduling.py --strategies dqn --dqn-weights "$weights" --repeats 1 --output "$root/candidate"
python3 scripts/summarize_scheduling.py "$root/rule" "$root/base"
python3 scripts/summarize_scheduling.py "$root/candidate" "$root/new"
python3 scripts/compare_gazebo.py "$root/base/runs.csv" "$root/new/runs.csv" "$root/pairs.csv"
python3 scripts/plot_gazebo.py "$root/pairs.csv" "$root/durations.svg"
python3 scripts/verify_gazebo_decisions.py "$root/new/events.csv" "$weights" --compare src/inspection_scheduler/models/dueling_ddqn.npz
```

最后一条命令逐次复算可选动作、Q 值和实际选择。用另一份权重计算相同输入的动作只能说明两者在这些时刻是否作出不同选择，无法推断另一条完整路线的耗时。
