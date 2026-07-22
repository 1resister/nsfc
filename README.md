# 三轴机床 NURBS 轨迹规划与 NSGA-II 多目标优化系统

## 项目概述

本项目已由原来的 SR5 五轴机器人轨迹优化系统重构为三轴机床 XYZ 轨迹规划系统。新的流程保留 NSGA-II 多目标优化框架和 NURBS 曲线思想，删除机器人逆运动学、DH 参数、关节空间规划和关节输出，改为直接基于三维路径点进行轨迹光顺、速度规划和多目标优化。

优化目标为：

- 总加工时间 `Time`
- 最大轮廓误差 `Error`
- 振动指标 `Vibration`，采用 XYZ 跃度 RMS

同时支持最大轮廓误差约束：当 `Error` 超过配置阈值时，程序会对三个目标同时增加罚值，使超限解在 NSGA-II 非支配排序中处于劣势。

## 新流程

```text
CSV离散路径点
  -> 离散点预处理
  -> 五次 NURBS 全局光顺
  -> 弧长重参数化与等弧长采样
  -> 曲率、切向、法向计算
  -> 速度约束生成
  -> Forward / Backward 速度前瞻
  -> 七次多项式速度规划
  -> XYZ 速度、加速度、跃度分解
  -> NSGA-II 三目标优化
  -> Pareto Front 与 CSV/图形输出
```

## 主要文件

| 文件 | 作用 |
|---|---|
| `SR5NURBS/SR5NURBS/main_function.m` | 主入口，负责配置、NSGA-II 调度，并生成 Pareto 前沿候选解 |
| `trajectory_config.m` | 统一配置速度、加速度、跃度、采样密度、NURBS 和 NSGA-II 参数 |
| `evaluate_objective.m` | NSGA-II 目标函数入口，返回 `[Time, Error, Vibration]` |
| `evaluate_trajectory.m` | 单条染色体的完整轨迹评价流程 |
| `list_pareto_candidates.m` | 从最终种群中提取 rank=1 的 Pareto 前沿候选解 |
| `export_selected_solution.m` | 根据选定的 `solution_id` 导出该解的轨迹、CSV 和图形 |
| `nurbs_global_smoothing.m` | 五次 NURBS 全局光顺，支持权重和节点分布优化 |
| `arc_length_parameterization.m` | 弧长重参数化和等弧长采样 |
| `compute_curvature.m` | 曲率、半径、切向、法向计算 |
| `generate_velocity_constraints.m` | 路径速度、XYZ 轴速度和曲率速度约束生成 |
| `forward_backward_scan.m` | 前向/后向速度前瞻 |
| `velocity_planning_7th.m` | 七次多项式速度规划 |
| `xyz_motion.m` | XYZ 速度、加速度、跃度分解 |
| `export_results.m` | 导出 CSV |
| `visualization.m` | 自动生成轨迹、曲率、速度、加速度、跃度和 Pareto 图 |
| `NSGA2.m` 等 | 原 NSGA-II 框架，继续保留 |
| `NURBS/` | 原 NURBS 工具箱，继续保留 |

## CSV 离散点输入

默认输入文件为：

```text
SR5NURBS/SR5NURBS/5stars.csv
```

CSV 必须包含三列 `X,Y,Z`，第一行可以保留表头：

```csv
X,Y,Z
75.1,75.1,85
85,85,85
95,95,85
105,105,85
```

如果要更换输入文件，把新的 CSV 放到 `SR5NURBS/SR5NURBS/` 目录下，然后修改 `trajectory_config.m`：

```matlab
cfg.files.input_csv = fullfile(project_root, 'your_points.csv');
```

注意：CSV 至少需要两行有效三维点，坐标单位应与 `trajectory_config.m` 中的速度、加速度、跃度约束保持一致。

## 决策变量

染色体长度仍为 35，便于复用原 NSGA-II 框架：

| 变量 | 数量 | 默认范围 | 含义 |
|---|---:|---|---|
| `x(1:20)` | 20 | `[0.2, 1.0]` | NURBS 权重 |
| `x(21:35)` | 15 | `[0.6, 1.8]` | 时间/速度节点倍率 |

## 轮廓误差约束

最大轮廓误差约束在 `trajectory_config.m` 中设置：

```matlab
cfg.constraints.max_contour_error = 1.0;
cfg.constraints.contour_error_penalty = 1e6;
```

说明：

- `max_contour_error` 是允许的最大轮廓误差，单位与 CSV 坐标一致。
- `contour_error_penalty` 是罚因子，超限越多，三个目标 `Time/Error/Vibration` 增加的罚值越大。
- 若要临时关闭该约束，可设置：

```matlab
cfg.constraints.max_contour_error = Inf;
```

## 使用流程

### 第一步：运行优化

在 MATLAB 中切换到项目主目录：

```matlab
cd('C:\Users\22953\Desktop\codex_test\SR5NURBS\SR5NURBS')
main_function
```

运行完成后，程序会生成最终种群文件：

```text
chromosome_final.txt
```

同时会在 `output/` 目录生成 Pareto 前沿候选解表：

```text
output/pareto_candidates.csv
```

### 第二步：查看并选择前沿解

打开 `pareto_candidates.csv`，根据三目标指标选择需要导出的解：

- `Time` 越小，加工时间越短
- `Error` 越小，NURBS 光顺轨迹越贴近原始离散点
- `Vibration` 越小，XYZ 跃度 RMS 越小，运动越平稳

每一行都有一个 `solution_id`。例如你决定选择第 3 个前沿解，则记下：

```text
solution_id = 3
```

### 第三步：导出指定解

不需要重新运行 NSGA-II，直接执行：

```matlab
export_selected_solution(3)
```

其中 `3` 替换为你实际选择的 `solution_id`。

导出结果会生成在：

```text
output/solution_003/
```

如果希望每次运行 `main_function` 后自动导出某个解，也可以在 `trajectory_config.m` 中设置：

```matlab
cfg.selection.selected_solution_id = 3;
```

保持为 `NaN` 时，`main_function` 只生成候选解表，不自动导出单个解。

## 输出文件

运行 `main_function.m` 后，会先生成最终种群和 Pareto 前沿候选表：

```text
SR5NURBS/SR5NURBS/output/
```

包含：

- `pareto_candidates.csv`
- `pareto_front.csv`

`pareto_candidates.csv` 中每一行都是一个可选前沿解，主要列为：

- `solution_id`
- `Time`
- `Error`
- `Vibration`
- `weight_1 ... weight_20`
- `time_node_1 ... time_node_15`

选定某个 `solution_id` 后，指定解的结果会放到：

```text
SR5NURBS/SR5NURBS/output/solution_003/
```

其中 CSV 文件包括：

- `smooth_path.csv`
- `velocity.csv`
- `acceleration.csv`
- `jerk.csv`
- `curvature.csv`
- `path_motion.csv`
- `selected_solution.csv`
- `constraint_status.csv`

各 CSV 含义：

| 文件 | 内容 |
|---|---|
| `smooth_path.csv` | NURBS 光顺后的 XYZ 轨迹点 |
| `velocity.csv` | `time, S, Vx, Vy, Vz` |
| `acceleration.csv` | `time, S, Ax, Ay, Az` |
| `jerk.csv` | `time, S, Jx, Jy, Jz` |
| `curvature.csv` | `S, kappa, radius` |
| `path_motion.csv` | `time, S, path_velocity, path_acceleration, path_jerk` |
| `selected_solution.csv` | 当前导出解的编号、目标值和染色体变量 |
| `constraint_status.csv` | 当前导出解的原始目标值、最大轮廓误差阈值、超限量、罚值和可行性 |

说明：`velocity.csv` 中的 `Vx,Vy,Vz` 来自路径速度沿切向方向的分解。程序会先根据 `trajectory_config.m` 中的 `Vmax`、`xyz_vmax`、曲率约束生成局部速度上限，再在七次多项式速度规划中逐点校核，保证最终路径速度和三方向速度不超过对应约束。

实际速度不一定贴近 `xyz_vmax`。它还会同时受到路径最大速度 `Vmax`、曲率法向加速度 `Acmax`、最大加速度 `Amax`、最大跃度 `Jmax`、起终点零速度边界，以及所选 Pareto 解中时间节点变量的影响。若速度明显偏低，可优先检查所选解的 `Time` 是否较大，或适当放宽 `Amax/Jmax/Acmax`。

图形文件包括：

- `trajectory.png`
- `curvature_vs_arc_length.png`
- `velocity_vs_time.png`
- `acceleration_vs_time.png`
- `jerk_vs_time.png`
- `xyz_velocity_vs_time.png`
- `xyz_acceleration_vs_time.png`
- `xyz_jerk_vs_time.png`
- `pareto_front_selected.png`

图形含义：

| 图形 | 内容 |
|---|---|
| `trajectory.png` | 原始离散点与 NURBS 光顺轨迹三维对比 |
| `curvature_vs_arc_length.png` | 曲率 `kappa` 与弧长 `S` |
| `velocity_vs_time.png` | 路径速度与时间 |
| `acceleration_vs_time.png` | 路径加速度与时间 |
| `jerk_vs_time.png` | 路径加加速度/跃度与时间 |
| `xyz_velocity_vs_time.png` | X/Y/Z 三方向速度与时间 |
| `xyz_acceleration_vs_time.png` | X/Y/Z 三方向加速度与时间 |
| `xyz_jerk_vs_time.png` | X/Y/Z 三方向加加速度/跃度与时间 |
| `pareto_front_selected.png` | 最终种群三目标分布，并高亮当前选择解 |

## 运行方式

1. 打开 MATLAB R2023a 或更高版本。
2. 切换到 `SR5NURBS/SR5NURBS` 目录。
3. 运行优化：

```matlab
main_function
```

4. 查看 `output/pareto_candidates.csv`，选择 `solution_id`。
5. 导出所选解，例如：

```matlab
export_selected_solution(3)
```

所有参数可在 `trajectory_config.m` 中统一修改。

## 运行性能优化

项目已加入几项默认优化，减少 NSGA-II 多次目标函数评估时的额外开销：

- CSV 离散点在目标函数中自动缓存，同一输入文件不会反复读盘。
- `chromosome_iter.txt` 不再每一代都写入，默认每 10 代保存一次。
- Pareto 图默认每 20 代刷新一次，减少绘图等待。
- 前瞻速度平滑后会重新夹回原始速度上限，避免局部约束被平滑抬高。
- 导出的 CSV 均带表头，便于后续分析。

保存与绘图频率可在 `trajectory_config.m` 中调整：

```matlab
cfg.nsga.save_interval = 10;
cfg.nsga.plot_interval = 20;
```

如果希望每代都保存，可设为 `1`；如果希望关闭迭代保存或中间绘图，可设为 `0`。

## 跃度尖峰调节

XYZ 方向跃度由三轴加速度继续数值微分得到，对局部曲率变化和离散采样很敏感。如果 `xyz_jerk_vs_time.png` 中出现明显尖峰，可在 `trajectory_config.m` 中调节：

```matlab
cfg.smoothing.enable_xyz = true;
cfg.smoothing.window = 21;
```

`window` 越大，三方向速度、加速度、跃度曲线越平滑；过大则可能削弱局部动态特征。关闭平滑可设为：

```matlab
cfg.smoothing.enable_xyz = false;
```
