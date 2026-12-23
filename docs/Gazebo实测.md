# Gazebo 动态调度实测

本文保留首次实测，作为后续修复的基线。当前代码的结果见[调度修复后复测](调度复测.md)。

## 八个场景的结果

**三类调度行为均已在 Gazebo 中运行，重训组没有取得整体耗时优势。** 原规则和重训 Dueling Double DQN 各跑 8 轮，各通过 32 次站点扫码，场景均按预期触发，无策略降级。每场景每组只有一轮，结果用于检查功能和定位问题，无法据此判断长期成功率或统计显著性。

| 指标 | 原规则 `rule` | 重训 `dqn` | 差值 |
|---|---:|---:|---:|
| 平均完成时间（仿真秒） | 132.21 | 138.91 | +6.70 |
| 平均路程（米） | 18.950 | 18.385 | −0.565 |
| 总切站次数 | 8 | 5 | −3 |
| 完成轮数 | 8/8 | 8/8 | 0 |

![各场景两组四站完成时间对比](../results/gazebo/durations.svg)

重训组在 3 个场景更快、1 个持平、4 个更慢。逐场景时间差的中位数为 +0.25 秒，平均时间增加 5.07%。宽挡板和行人中途停留合计增加 60.5 秒，其余六个场景合计节省 6.9 秒。两组在慢速横穿中都耗时较长。若仅作敏感性分析，去掉这一对后，重训组平均多用 8.49 秒，切站总次数从规则组的 4 次增加到 5 次。切站减少的结论依赖这一次慢速横穿。

可下载[逐场景配对表](../results/gazebo/pairs.csv)、[原规则汇总](../results/gazebo/rule/runs.csv)和[重训组汇总](../results/gazebo/candidate/runs.csv)。差值统一用重训组减原规则组。原规则使用最近站选择与 8 秒受阻阈值，神经网络同时参与选站和受阻决策。两组使用相同的 Nav2 路径规划配置。

## 对照日志看三类动作

下列时刻均取自[重训组事件](../results/gazebo/candidate/events.csv)，用的是仿真时钟。每轮调度从第 15 秒开始。可按场景和时间对照[规则组事件](../results/gazebo/rule/events.csv)。

- **等待**　快速横穿时，模型在 88.3 秒和 90.3 秒选择 WAIT。行人于 91.3 秒离开，92.3 秒重新发出 A 站目标，全程没有切站。
- **绕行**　局部封堵时，85.0 秒的掩码不允许绕行，模型先等待。87.0 秒 Nav2 给出了可用路径，模型选择 DETOUR 并恢复前往 A 站。全程 18.98 米，比规则组短 0.07 米，耗时多 1.2 秒。
- **切站和重访**　维修车于 94.8 秒挡住 A 站门口，95.5 秒模型暂缓 A，先完成 D。返回时门仍被堵住，随后等待至可通行，166.4 秒完成 A。两组都用时 151.5 秒，重训组少切换一次，少走 0.80 米。

## 两处明显的时间损失

**宽挡板**　重训组全程 32 次决策中，28 次发生在受阻期间，均未开放 DETOUR。与此相对，[事件环境的留出测试](../results/gazebo/retrained/heldout.csv)在这个场景下平均每轮绕行 1 次。训练环境为宽挡板预设了绕行代价，Gazebo 运行时还需通过路径检查。机器人在 93.3、107.0、128.8 秒依次从 A 切到 D、切回 A、再切到 D。两个目标都要经过同一处受阻通道，换站后依然走不通。挡板于 140.1 秒撤除，机器人随后完成两站。规则组在挡板撤除前就完成了巡检。重训组少走了 2.05 米，却多用了 36.5 秒。需要先检查路径可行性筛选和两条路线共有的受阻路段。只训练网络无法让它选中被屏蔽的动作。

**行人中途停留**　两组在 58.8 和 59.0 秒发出 A 站目标。重训组依次请求等待、绕行、等待、等待。行人于 97.1 秒离开后，导航进度仍然很慢，110.3 秒又触发一次等待，此时跟踪置信度为零。规则组和重训组分别于 106.0 和 130.0 秒核验 A 站。整轮 24 秒差距集中在这段路，单凭日志无法将全部差距归因于等待。

## 权重与运行环境的影响

在重训组记录的 126 次决策上，按当时的状态和动作掩码复算，全部选择与日志一致，Q 值在记录精度内吻合。换用原权重后仅 5 次选择变化，全部发生在宽挡板场景。本机 NumPy 单次推理耗时中位数为 0.11 毫秒，第 95 百分位为 0.50 毫秒。这里只计网络计算和动作选择，不包含感知、规划、渲染与通信。

为区分感知修正和重训的影响，另用同一套修正后的感知代码和原权重各跑了以下五个场景。五轮均通过四站核验，未计入前面的八组均值。[原权重汇总](../results/gazebo/control/runs.csv)和[事件记录](../results/gazebo/control/events.csv)保留了这组对照，88 次决策均通过复算。

| 场景 | 原权重（秒） | 重训权重（秒） |
|---|---:|---:|
| 快速横穿 | 109.8 | 110.8 |
| 局部封堵 | 110.8 | 111.5 |
| 维修封门 | 151.0 | 151.5 |
| 宽挡板 | 160.3 | 159.0 |
| 慢速横穿 | 247.5 | 193.0 |

前四个场景相差均不超过 1.3 秒。宽挡板出现后，原权重在 84.8 秒就切到 D 站，重训组等到 93.3 秒才切站。两轮都在 A 和 D 之间切换了三次，重训未消除重复切站。

**慢速横穿**　重训组在 97.6 秒清障后又请求等待 5 次，193.4 秒才核验 A 站，整轮耗时 193.0 秒。规则组在清障后切站 4 次，整轮耗时 198.8 秒。在另一次使用原权重的运行中，A 站目标在 209.8 秒超时，系统先完成 D 再返回 A，整轮耗时 247.5 秒。该次超时重试不计作主动切站。两份权重在重训组的慢速横穿输入上选择相同，不能把这 54.5 秒差异直接解释为训练带来的提升。

后续建议优先记录绕行路径被拒绝的原因，判断备选站是否共用受阻路段，并检查清障后反复取消目标是否中断了 Nav2 的恢复流程。沿用相同场景做多次独立复测，同时报告超时、切站、完成时间和路程，再决定是否替换默认策略。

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
- [原版诊断记录](../results/gazebo/before/runs.csv)中，畅通场景出现两次误绕行。原版维修场景在清障后继续等待，发生目标超时，结束时只核验了三站，未形成完整摘要，外层运行脚本退出时也报错。该轮只用于排查，未纳入前后耗时均值。调试时有一轮相机插件未加载及一轮因 TF 降级，均未当作正式结果。运行环境切换中断的局部封堵和混合场景从头重跑，不拼接片段。
- 训练仍在 Gymnasium 事件环境进行。单一随机种子 412，训练 10,000 轮，独立验证集选出第 7,400 轮。训练过程约 423 秒，与仿真并发运行。[训练记录](../results/gazebo/retrained/learning.csv)中 `seconds` 表示验证集平均巡检耗时，不是训练墙钟时间。
- 同一校准环境的 400 轮留出测试中，[原权重](../results/gazebo/original.csv)平均 118.404 秒，[新权重](../results/gazebo/retrained/compare.csv)平均 118.417 秒，均完成全部站点。两者几乎持平。不能将旧报告中 133.91 秒与这里的 118 秒直接相减作为收益，仿真计时模型已经改变。

## 复现

在项目根目录执行以下命令，可直接复核已发布数据。需要 Python 3.10 或以上版本和 NumPy，无需启动 Gazebo。

```bash
python3 -m unittest discover -s tests -p test_calibration.py -k test_published_gazebo_results
python3 scripts/verify_gazebo_decisions.py results/gazebo/candidate/events.csv \
  src/inspection_scheduler/models/calibrated_ddqn.npz \
  --compare src/inspection_scheduler/models/dueling_ddqn.npz
```

重新训练前，先按 [动态调度说明](动态调度.md) 准备 Python 训练环境。仓库自带用于拟合的数值数据。以下命令在独立目录复算，避免覆盖已发布的记录。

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

单独批跑时关闭其他仿真实例。在不同目录分别运行基线与候选策略，每次运行在目录下生成带时间戳的子目录。可将 `--repeats` 提高至 5 以观察运行波动。

```bash
root="$(mktemp -d)"
weights="$PWD/src/inspection_scheduler/models/calibrated_ddqn.npz"
python3 scripts/benchmark_scheduling.py --strategies rule --repeats 1 --output "$root/rule"
python3 scripts/benchmark_scheduling.py --strategies dqn --dqn-weights "$weights" --repeats 1 --output "$root/candidate"
# 原权重的五个补测场景
python3 scripts/benchmark_scheduling.py --strategies dqn --repeats 1 --output "$root/control" \
  --scenes crossing partial_block maintenance long_detour slow_crossing
python3 scripts/summarize_scheduling.py "$root/control" "$root/original"
python3 scripts/summarize_scheduling.py "$root/rule" "$root/base"
python3 scripts/summarize_scheduling.py "$root/candidate" "$root/new"
python3 scripts/compare_gazebo.py "$root/base/runs.csv" "$root/new/runs.csv" "$root/pairs.csv"
python3 scripts/plot_gazebo.py "$root/pairs.csv" "$root/durations.svg"
python3 scripts/verify_gazebo_decisions.py "$root/new/events.csv" "$weights" --compare src/inspection_scheduler/models/dueling_ddqn.npz
```

最后一条命令按记录的状态和动作掩码逐次复算 Q 值与选择。它不重新判断当时哪些路线可行。用另一份权重计算相同输入的动作只能说明两者在这些时刻是否作出不同选择，无法推断另一条完整路线的耗时。
