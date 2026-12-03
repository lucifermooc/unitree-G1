# Nav2 数据流详解（对照代码与公式）

Oct 27, 2026 · @肖遥

## 结论：G1 用的是「改过很多的 Nav2」，坑几乎都出在 Nav2 默认假设和 G1 不符的地方

G1 的导航栈是 jazzy 版 Nav2，配置全在 `aid_navigation2/param/nav2_params.yaml`（launch 不改写参数，`ros2 param get` 能对上）。Nav2 默认假设「差速底盘 + 2D 激光 + 有 odom TF + 能倒车 + 任意小速度都能执行」，G1 五条全不满足，所以调参的本质是把这五个差异一个个补上。

| Nav2 组件 | 你们用的插件 / 节点 | 和默认相比的关键改动 | 依据（CLAUDE.md） |
| --- | --- | --- | --- |
| TF / 里程计 | 定位直接发 `map→base_link`，`/odom` 只给速度 | 没有 `odom` 帧；collision\_monitor 的 `odom_frame_id` 也写成 map | 1.1、2.5 |
| Costmap 障碍层 | STVL ×2（D435 层、MID360 层）+ 自研 KeepoutLayer | 2D obstacle\_layer 全部换成 3D 体素；标记 / 清除分源；D435 层关自清 | 3.3 |
| 膨胀 | InflationLayer，`robot_radius 0.50`，`inflation_radius 0.75` | robot\_radius 被拿来覆盖 D435 盲区，而不是机身尺寸 | 3.3.5 |
| 全局规划 | SmacPlanner2D，`cost_travel_multiplier 2.0`，`tolerance 0.125` | 试过 Hybrid-A\*（DUBIN）后退回 2D | 3.4 |
| 局部控制 | Regulated Pure Pursuit（MPPI 参数保留为 `FollowPathMPPI` 备份） | `allow_reversing false`；起步 / 到点原地转 | 3.4.4 |
| 到点判定 | SimpleGoalChecker，xy / yaw 0.10，`stateful: true` | 容差就是到点误差下限 | 3.4.3 |
| 行为树 | 只在路径失效时重规划 + 恢复 | 删掉 BackUp，只剩清图 / Spin / Wait | 2.1 |
| 速度链 | velocity\_smoother → （collision\_monitor，默认关）→ `g1_cmdvel_to_sport` | 减速度加大到 −2.0；桥接把小速度抬到 G1 能执行的最小值 | 2.6、3.4.2 |

踩过的坑里有三个最有代表性：MPPI 在目标附近「抄近路」、costmap 残影清不掉、桥接的抬速规则把 Nav2 的减速段变成全速。三个都不是 Nav2 的 bug，而是它的数学假设在 G1 上不成立——这正是这份文档要从公式层面讲清楚的东西。

## 全局数据流总览

一帧点云从传感器到 G1 迈腿要经过 6 个阶段。阶段 ①\~⑤ 每个控制周期都跑一遍，⑥ 行为树决定什么时候调规划、什么时候调控制、失败了怎么恢复。

&#91;embedded content: Nav2 数据流 · 6 个阶段，3 处根因集中区\]

读图方法：先顺着左列从上往下走一遍，每一级都问「它的输入是什么、它假设了什么」。三个红框里的坑，都是上游给出的东西被下游按错误的假设使用：costmap 把「另一层说空」当成能清除，MPPI 在目标附近不看路径形状，桥接把控制器的减速当成可以抬速。

## 阶段 1：输入——TF、里程计、导航点云

Nav2 的每个层、每个控制周期都在做「把某时刻的数据换到 map 系」。这一段错了，后面的 costmap 会画出假障碍，控制器会追错路。

### 1.1 数据入口

- MID360：`/lightning/registered_scan`（LIO 去畸变单帧，frame = `mid360_link`，stamp = 该帧 `lidar_end_time`）→ `g1_nav_bridge/scan_range_filter`（剔除离雷达 0.25 m 内、base\_link 水平 0.5 m 内的点）→ `/lightning/registered_scan_nav`，两张 costmap 的 MID360 源都吃它。
- D435：原始点云 → `d435_mark_filter`（4 邻域一致性、`min_depth 0.40`、剔除「手」的高度带）→ `/camera/camera/depth/mark_points` 只用来标记；原始点云另做清除源。
- 本体：`/odommodestate` → `sport_to_odom` → `/odom`，**不发 TF**，只给 controller\_server 当速度反馈。
- 位姿：lightning 发 `map→base_link`（平面，z 恒为 0）和 `base_link→body_link`（躯干倾斜），传感器挂在 body\_link 下。

### 1.2 坐标变换与时间戳

costmap 的 ObservationBuffer 用点云自己的 stamp 查 TF，把每个点换到 map 系，再按 map 系高度裁剪：

```latex
p^{map} = T_{map,base}(t_s)\; T_{base,body}(t_s)\; T_{body,sensor}\; p^{sensor}, \qquad h_{min} \le z^{map} \le h_{max}
```

平面模式下地面 z = 0，所以 `min_obstacle_height 0.15` 就是离地 15 cm。若 t\_s 用错（比如拿高频外推位姿、差 Δt），转向时距离 r 处的点会被横向甩开：

```latex
e_{\perp} \approx r\,\omega\,\Delta t
```

例：ω = 0.6 rad/s、Δt = 0.3 s、r = 3 m → e ≈ 0.54 m，这就是「转向时墙点被甩成满屏假障碍」的来源（CLAUDE.md 2.5）。`transform_tolerance 0.20` 允许 TF 比数据晚 0.2 s，超了这帧直接丢。

### 1.3 为什么没有 odom 帧也能跑

Nav2 的典型链是 `map→odom`（AMCL，低频、会跳）+ `odom→base_link`（轮速计，高频、连续）。G1 的腿式里程计和 LIO 比平移误差 p95 28 cm、原地踏步估不准位移，不配当连续帧；而 LIO 本身就是 10 Hz 连续位姿，所以直接把 costmap 的 `global_frame` 都设成 map。代价是：定位一跳，local costmap 里的障碍也跟着跳。

`velocity_smoother` 是 `OPEN_LOOP`，不用 `/odom`；RPP 关了按速度缩放前视距离，所以 `/odom` 的误差基本不影响控制。

### 1.4 这一段踩过的坑

- `/odom` 一直没有发布者（3.5.1）：Python 节点被直接装成可执行文件，缺 `__main__` 守卫，启动即以 0 退出。教训：节点「启动了」不等于在发布。
- 点云走网线（2.4）：没 source `dds_env.sh` 时同机点云走组播，被交换机限在 \~10 MB/s，costmap 和定位一起掉帧。
- STVL 没有 `obstacle_min_range`（3.3.2）：不先剔除机身回波就会在脚下标致命格，所以才有 `scan_range_filter` 这个节点。

### 1.5 本阶段动手核对

- [ ] 在 Thor 上 `ros2 run tf2_ros tf2_echo map mid360_link`，认出 TF 树里谁发了哪一段；确认没有 `odom` 帧。
- [ ] 用 `ros2 topic info -v` 查 `/odom`、`/lightning/registered_scan_nav` 的发布者和订阅者，画出谁吃谁。
- [ ] 用 e = r·ω·Δt 算一下：`transform_tolerance` 放到 0.5 s 会允许多大的点云错位？这就是不能随便加大它的理由。

## 阶段 2：Costmap——分层、STVL 衰减、膨胀代价

costmap 是规划和控制唯一看得见的世界。你们 09-21\~24 的残影、近身噪点问题都在这里，而且根因都不是「传感器坏了」，而是「层与层怎么合并、体素何时消失」没想清楚。

### 2.1 数据流

1. 每个层按 `update_frequency`（local 10 Hz、global 5 Hz）从自己的 ObservationBuffer 取点，先清除、再标记，写进自己的格子。
2. 按 `plugins` 顺序合并到主图。local：`keepout → stvl(D435) → mid360 → inflation`；global：`static → stvl(D435) → mid360 → keepout → inflation`。
3. STVL 的 `combination_method: 1` = 取最大值：主图每格 = max(各层)。**一层说「空」清不掉另一层的「占」**。
4. InflationLayer 最后跑，对每个 254 格按距离染代价。
5. 规划器、控制器在进程内直接读主图；网页 / RViz 看到的是 `publish_frequency` 发出的副本（要复核请订阅 `*_raw`）。

### 2.2 STVL：体素什么时候消失

STVL 不做射线清除，而是给每个体素记「最后一次被标记的时刻」。`decay_model: 0`（线性）下，视野外的体素活 `voxel_decay` 秒；在清除视锥里但没再被打到的体素加速衰减，当 t 满足下式时删除：

```latex
t + \frac{a}{6}\,t^{3} \;\ge\; T_{decay}
```

a = `decay_acceleration`。代入你们的参数（YAML 注释里的 1.21 s / 2.47 s 就是这样算的）：

| 层 / 源 | T\_decay | a | 视锥内存活 |
| --- | --- | --- | --- |
| local MID360（`livox_clear`） | 1.5 s | 1.0 | 1.21 s |
| global MID360 | 5.0 s | 1.0 | 2.47 s |
| local D435（`realsense_clear`） | 1.5 s | 15.0 | 约 0.69 s |
| 假设 MID360 用 a = 2 | 1.5 s | 2.0 | 约 1.08 s |

这就是「`livox_clear.decay_acceleration` ≤2」的来历：MID360 非重复扫描，同一格重访间隔 p95 1.0 s。若视锥内存活短于重访间隔，真障碍会在两次被打到之间消失、闪烁。D435 是稠密深度图，每帧都重访，所以能用 15。

### 2.3 膨胀代价公式

`nav2_costmap_2d/inflation_layer.hpp` 的 `computeCost`（d = 到最近致命格的距离，r = `robot_radius`，k = `cost_scaling_factor`）：

```latex
c(d) = \begin{cases} 254 & d = 0 \\ 253 & 0 < d \le r \\ \lfloor 252\, e^{-k(d - r)} \rfloor & r < d \le R_{infl} \\ 0 & d > R_{infl} \end{cases}
```

代入 local（r = 0.50，k = 8，R = 0.75）：0.55 m → 168，0.60 → 113，0.65 → 75，0.70 → 50，0.75 → 34，再外一格直接掉到 0。global 的 k = 6，边界是 56。

要理解的三件事：

- r 一个数同时决定三件事：碰撞阈值（中心格 ≥253 即碰撞）、253 不可通行带的厚度、STVL 的足迹自清半径。你们把它从 0.30 加到 0.50，是为了覆盖 D435 的近场盲区，所以 D435 层必须关自清（`update_footprint_enabled: false`），否则半径内的真障碍会被当成自身点抹掉。
- 通道净宽 < 2r = 1.0 m 就完全过不去；要走在「白色」里需要 > 2R = 1.5 m。
- YAML 里 inflation 注释的数字（「0.45→76」「边界 51」）是按旧的 r = 0.30 算的，10-14 已按上面的公式订正（提交 96a6a96）。

### 2.4 你们的改动为什么有效

- **残影清不掉（3.3.1）**：人走过侧带时 MID360 标了格，人走后那片落进 MID360 前方盲区（头挡住 ±30°），2D 射线到不了；D435 看见已空，但它在另一层，max 合并清不掉。另外 ObservationBuffer 先按高度裁点再清除，地面点永远成不了射线端点。解决：D435 做只清除源（`min_obstacle_height -0.30`），再把 MID360 整个迁到 STVL，用衰减代替射线。结果：前方残影 89 格/帧、最长 174 s → 0。
- **清除距离 ≤ 补标距离**：2D 射线会从人腿间、桌下穿过，把真物体擦掉，所以加了 `realsense_mark_tall`（0.7\~1.8 m、2.5 m 内）同帧补回。
- **近身噪点分来源处理（3.3.3）**：D435 飞点、走路时前摆的手（5 min 41 次 → 0）、MID360 机身回波、地面回波（`min_obstacle_height` 0.10 → 0.15）各有各的证据和解法。方法比结论更值得复用：先把每个 254 归到哪一层，再查它的支撑点。
- **矮障碍仍有缺口（4.8，用户决定暂不做）**：global 对 1.5 m 外、低于 0.7 m 的矮障碍看不全。

### 2.5 本阶段动手核对

- [ ] 用上面的公式手算 global（k = 6）的代价曲线，和网页上 local costmap 的颜色对照。
- [ ] 订阅 `/global_costmap/*_raw`，把一帧里的 254 归到「静态 / D435 / MID360 / 不明」（CLAUDE.md 5.4 的做法）。
- [ ] 用 `tools/nav2_debug/replay_costmap.sh walkby_s2_0923 ... --set mid360_voxel_layer.livox_clear.decay_acceleration=5` 回放，看真障碍是否开始闪烁，验证 2.2 的推导。
- [ ] 读 `test_g1_direct_config.py`，列出哪些 costmap 参数被测试守着、各自对应哪次实测。

## 阶段 3：全局规划——SmacPlanner2D

全局规划只管「从哪走」，不管「怎么走」。你们在这里的关键教训是：规划器的运动模型要和机器人真实能力一致，而「G1 不能原地转」这个假设是错的，它拖着规划器从 2D 换到 Hybrid-A\* 又换回来。

### 3.1 数据流

1. BT 里 `RateController 1 Hz` 包着 `ComputePathToPose`，但前面有 `IsPathValid` + `GlobalUpdatedGoal`：只有路径失效或目标更新才重规划。
2. planner\_server 在 global costmap（5 cm）上跑 8 邻域 A\*。
3. Smac 内置平滑（`GridBased.smoother`）后发 `/plan`。`smoother_server` 配了，但 BT 里没有 `SmoothPath` 节点，实际没用。
4. RPP 从 `/plan` 上取前视点；网页叠加的三条线就是 `/plan`、`/received_global_plan`、`/lookahead_collision_arc`。

### 3.2 公式

A\* 展开 f = g + h。Smac 2D 每一步的代价（ℓ = 1 或 √2 格，α = `cost_travel_multiplier`，c = 目标格 costmap 代价）和启发式：

```latex
g(n') = g(n) + \ell\left(1 + \alpha\,\frac{c(n')}{252}\right), \qquad h(n) = \lVert n - n_{goal} \rVert_2
```

节点合法条件：c < 253，且 `allow_unknown: false` 时 c ≠ 255。代入 α = 2：离障碍 0.60 m（c = 113）的格子每步代价是 1.9 倍，0.55 m（c = 168）是 2.3 倍，所以路径会被推到走廊中线。α = 0 就是贴墙走的朴素 A\*。

`tolerance 0.125`：目标格不可达时，接受 0.125 m 内最近的可达格。它跟 goal\_checker 的 0.10 是两回事，前者管「终点放哪」，后者管「何时算到」。

### 3.3 2D 路径没有朝向：调头问题的来龙去脉

2D A\* 的状态只有 (x, y)，路径点的朝向只是前进方向；`use_final_approach_orientation: false` 时终点朝向取目标朝向，中间的调头交给控制器。Hybrid-A\* 的状态是 (x, y, θ)，用半径 R\_min 的圆弧做运动基元，终点朝向由规划保证，代价是调头要画圆圈。

| 时间 | 规划器 | 为什么换 | 结果 |
| --- | --- | --- | --- |
| 10-06 起 | SmacPlanner2D | 实测 G1 能原地转，调头交给 RPP 原地转 | 均 12.9 cm（配容差 0.10） |
| 10-06 | Hybrid-A\* + RPP | 换掉 MPPI | 前台调头空间不够：连续 4 次 "exceeded maximum iterations"，单程 46 s |
| 10-03 | Hybrid-A\*（DUBIN，R = 0.40） | 以为 G1 不能原地转，要由规划给朝向 | 路径对，但 MPPI 在调头圈里抄近路（见阶段 4） |
| 10-03 前 | SmacPlanner2D + MPPI | — | 终点调头被桥接改成圆弧，偏 \~0.5 m |

硬约束：不能用 REEDS\_SHEPP 这类会规划倒车的模型（2.1）。

### 3.4 重规划策略带来的限制

BT 只在路径失效时重规划，RPP 又只会停车不会绕障，所以「有人挡路」时的行为是：停车 → 等障碍进 global costmap 让路径失效 → 重规划。这条链有多慢、会不会卡住，**还没有实测过**（CLAUDE.md 4.4）。

10-26 更新：两棵行为树都加了 `PathExpiringTimer 2 s`，每 2 s 必定重规划，规划后才看到的障碍不再被忽略；Orin 30524 的控制器已换成远处 MPPI 的 shim，会局部绕障。带背包的 G1 仍是 RPP，上面的限制对它只缓解了一半。数据和仿真见下文"Orin 30524 导航问题"。

### 3.5 本阶段动手核对

- [ ] 拿一条 1.6 m 宽的走廊，用 3.2 的公式算贴一侧走和走中线每米的 g 差多少，理解 α 的作用。
- [ ] 在网页上同时勾选 `/plan` 和 `/received_global_plan`，确认 RPP 只在跟全局路径的一小段。
- [ ] 读 `navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml`，画出一次导航从接到目标到调用 planner 的节点执行顺序。

## 阶段 4：局部控制——RPP 与 MPPI

到点误差从 \~0.5 m 降到平均 12.9 cm，靠的不是调细参数，而是看懂了两个控制器各自的数学在目标附近做什么。这是整个 Nav2 里最值得对着公式读的一段。

### 4.1 一个控制周期的数据流（10 Hz）

1. controller\_server 取当前位姿（map→base\_link）和 `/odom` 速度。
2. RPP 裁剪全局路径：只在上次最近点往前 `max_robot_pose_search_dist 1.0` m 内找最近点（防止路径绕回目标附近时跳到末段），发 `/received_global_plan`。
3. 取前视点（carrot）：路径上第一个距离 ≥ L\_d = 0.6 m 的点。
4. 判断是否原地转 → 算曲率 → 调节速度 → 碰撞预测 → 发 `cmd_vel_nav`。
5. goal\_checker 判断是否到点；progress\_checker 要求 15 s 内至少移动 0.10 m。

### 4.2 RPP 的公式

carrot 在机器人系下为 (x\_c, y\_c)，L² = x\_c² + y\_c²。纯追踪的圆弧曲率和角速度：

```latex
\kappa = \frac{2\,y_c}{L^{2}}, \qquad \omega = v\,\kappa
```

「Regulated」指按曲率和剩余距离降速（R = 1/|κ|，d\_g = 到终点的路径长度）：

```latex
v_1 = \begin{cases} v_d \dfrac{R}{r_{min}} & R < r_{min} \\ v_d & \text{otherwise} \end{cases}, \quad v_2 = \max(v_1, v_{reg,min}), \quad v = \min\!\left(v_2,\ \max\!\left(v_2 \frac{d_g}{d_{app}},\ v_{app,min}\right)\right)
```

你们的值：v\_d = 0.40、r\_min = 0.9、v\_reg,min = 0.25、d\_app = 0.6、v\_app,min = 0.05。原地转：carrot 方向偏差 > `rotate_to_heading_min_angle 0.785`（45°）时 v = 0、ω = ±0.6；进入 xy 容差后同样以 ±0.6 转到目标朝向。碰撞预测按当前 (v, ω) 前推至多 1.0 s，足迹压到不可通行格就停车报 "collision ahead"，交给 BT 恢复。

要理解的两个推论：

- **容差就是误差下限**：进 xy 容差就停下原地转，转进 yaw 容差就停。所以 0.20 时前台 5 次都提前 0.14\~0.2 m 停，航向固定差 6\~8°；收到 0.10 后才到平均 12.9 cm。剩下的主要是原地转时身体被甩出的 5\~17 cm（CLAUDE.md 4.3）。
- **进点减速在 G1 上基本不生效**：代入上式，d\_g < 0.6 × 0.3 / 0.4 = 0.45 m 时 v 就低于 0.3，但桥接会把它抬回 0.3（阶段 5）。所以最后 0.45 m 实际是 0.3 m/s 匀速冲进容差圈，这就是「`min_vx 0.3` 没有实测依据」值得验证的原因（4.6）。

### 4.3 MPPI 为什么在目标附近抄近路

MPPI 每周期采样 K = 2000 条控制序列（`time_steps 40` × `model_dt 0.1` = 4 s 视野），每条由各 critic 打分 S\_k，再按代价加权平均（λ = `temperature 0.5`）：

```latex
w_k = \frac{\exp\!\left(-\frac{1}{\lambda}(S_k - S_{min})\right)}{\sum_j \exp\!\left(-\frac{1}{\lambda}(S_j - S_{min})\right)}, \qquad u^{*} = \sum_k w_k\, u_k
```

S\_k 是各 critic 之和，关键在于哪些 critic 在什么距离生效：离目标小于 `threshold_to_consider` 时，GoalCritic 开始按「轨迹末点到目标的距离」打分，PathFollow / PathAlign 停用。于是在这个半径内，**路径形状已经不在代价里**，最优解就是直奔终点。Hybrid-A\* 的调头圈整个在 1.4 m 内，所以被整个抄掉，以差 150\~230° 的朝向到点，再原地转——而当时桥接把原地转改成圆弧，甩出 0.3\~0.4 m。阈值降到 0.3 后，前台的调头圈去程就贴着目标（0.45 m），仍被抄。结论：MPPI + 带调头圈的路径无解，列入「别再试」。

另一个常见误解：`collision_margin_distance` 在 ObstaclesCritic 里只是 `cost += (margin − dist)` 的软惩罚，不是硬安全圈。

### 4.4 到点精度的演进

| 配置 | 站稳误差 | 根因 |
| --- | --- | --- |
| SmacPlanner2D + MPPI，桥接强制转向时 vx ≥ 0.2 | \~0.5 m | 原地转被改成圆弧；减速段被抬速，多转 15\~27° |
| Hybrid-A\* + MPPI | 均 0.31 m、最大 0.42 m | MPPI 在 1.4 m 内抄近路 |
| 同上，MPPI 阈值 0.3 | 0.21 / 0.37 m | 调头圈贴着目标，仍被抄 |
| Hybrid-A\* + RPP | 0.13 / 0.18 m | 窄处调头规划失败、碰撞停车，46 s |
| SmacPlanner2D + RPP 原地转，容差 0.20 | 均 0.18 m | 容差即误差下限 |
| **同上，容差 0.10（v1.0.0）** | **均 12.9 cm、最大 19.8 cm、航向 ≤2.8°** | 剩下原地转的身体位移 |

测量方法同样关键：到点误差必须按激光核对的真实位置算（`goal_err.py` + `fit_watch.py`），否则会被定位误差污染。10-06 早上那一轮就是。

### 4.5 本阶段动手核对

- [ ] 用 4.2 的公式算：carrot 在 (0.5, 0.3) 时的 κ、R、v、ω，再对照桥接规则算 G1 实际收到的指令。
- [ ] 用 `ana.py` / `runplans.py` 看 `goal_err_1006b` 一轮：「最近路径点序号」在哪里跳变，就是 MPPI 在哪里抄近路。
- [ ] 想清楚：如果把 `yaw_goal_tolerance` 收到 0.05，而桥接把ω 抬到 0.6 rad/s，控制周期 0.1 s 内会转多少度？会不会振荡？

## 阶段 5：速度链——从 cmd\_vel 到 G1 迈腿

Nav2 的控制器假设发出去的速度会被原样执行。G1 不是：小于最小有效速度就走不动，桥接只好把小速度抬上去。这个「抬速」是一个非线性环节，控制器完全不知道它的存在，很多「停车多转一截」「进点冲过头」都出在这里。

### 5.1 数据流

1. controller\_server → `/cmd_vel_nav`。
2. velocity\_smoother（10 Hz，`OPEN_LOOP`）→ `/cmd_vel`。
3. `use_collision_monitor:=true` 时：collision\_monitor（0.70 m 停车圆，吃 `/lightning/registered_scan`）→ `/cmd_vel_safe` → 桥接；为 false 时桥接直接订阅 `/cmd_vel`。
4. `g1_cmdvel_to_sport`：负 vx 钳为 0 → 抬速 → `LocoClient::SetVelocity(vx, 0, wz, duration 0.5)`。

注意：`robot.launch.py` 里 `use_collision_monitor` 默认是 **false**，`g1_autostart.env` 的 `G1_ROBOT_ARGS` 为空，所以按仓库里的配置，开机自启的栈**没有跑 collision\_monitor**，CLAUDE.md 1.1 和 4.12 已按此订正。实机是否另有覆盖还未核对，在 128.146 上 `ros2 node list | grep collision` 一查便知。

### 5.2 velocity\_smoother 的公式

每周期（Δt = 0.1 s）对每个轴先限加减速、再限幅：

```latex
v_{k+1} = \operatorname{clip}\big(\operatorname{clip}(v^{cmd},\ v_k + a_{dec}\Delta t,\ v_k + a_{acc}\Delta t),\ v_{min},\ v_{max}\big)
```

制动距离 d = v² / (2|a\_dec|)。代入旧参数：从 0.7 m/s、a\_dec = −0.35 停住要 2.0 s、走 0.70 m，而传感器正前 0.40 m 是盲区。角速度同理：按 0.6 rad/s² 从 0.6 降到 0.15 要 0.75 s，但这段时间桥接一直把ω 抬回 0.6，实际多转 0.6 × 0.75 = 0.45 rad ≈ 26°——正好是实机「停车后多转 15\~27°」的量级。所以 `max_decel` 加大到 \[−2.0, −0.35, −5.0\]，让减速段一两个周期就穿过抬速阈值。

### 5.3 桥接的抬速规则

`cmdvel_to_sport.cpp` 的 `ApplyMinimumVelocity`（先做 vx < 0 → 0）：

```latex
(v_x, \omega) \mapsto \begin{cases} \big(\max(v_x,\ v_{turn}),\ \operatorname{sgn}\omega\,\max(|\omega|,\ \omega_{min})\big) & |\omega| \ge \omega_{stop} \\ (0,\ 0) & |\omega| < \omega_{stop},\ v_x < v_{stop} \\ \big(\max(v_x,\ v_{min}),\ \omega\big) & \text{otherwise} \end{cases}
```

参数：v\_turn = `turn_min_vx` 0、ω\_min = 0.6、ω\_stop = 0.15、v\_stop = 0.05、v\_min = 0.3。对照公式能读出几件事：

- `turn_min_vx` 曾是 0.2：任何原地转都被改成带 0.2 m/s 前进的圆弧。这个「G1 不能原地转」的假设 09-28 写进桥接时没有实测，10-06 遥控实测推翻——它是到点误差的头号根因。
- 转弯分支里 vx 不抬到 0.3：RPP 弯道降到 0.25 m/s、同时 |ω| ≥ 0.15 时，G1 收到的就是 0.25。这和「直行 vx < 0.3 走不动」的说法是否矛盾，正好可以和 4.6 的低速实测一起做。
- 直行时 |ω| < 0.15 的小航向修正原样下发；但 vx 也 < 0.05 时就被整体置零，所以到点后剩下的小航向误差靠不了小ω 慢慢修。

### 5.4 绝对禁止后退：四道防线

G1 收到负 vx 会摔倒。RPP `allow_reversing: false` → 备用 MPPI `vx_min: 0.0` → velocity\_smoother `min_velocity[0]: 0.0` → 桥接硬钳 vx ≥ 0；BT 里 BackUp 已删。各有 `test_never_reverse` 等测试守着，建议顺便看一遍这些测试是怎么断言的。

### 5.5 本阶段动手核对

- [ ] 用 `plan_rec.py` 录一次导航，对照 `/cmd_vel_nav`、`/cmd_vel` 和桥接日志里的 "cmd\_vel lifted"，找出抬速发生在哪些阶段。
- [ ] 用 5.2 的公式算：当前 `max_decel[2] = −5.0` 下，ω 从 0.6 降到 0.15 需要几个周期？多转多少度？
- [ ] 在实机上确认 collision\_monitor 是否在跑、桥接订阅的是哪个话题。

## 阶段 6：行为树、到点判定与生命周期

前五段是每周期跑的数据流，这一段是把它们串起来的「调度层」。问题不在算法，而在「什么时候重规划、什么时候算到、参数有没有真正生效」。

### 6.1 行为树的执行顺序

`navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml`（bt\_loop\_duration 100 ms）：

1. `PipelineSequence` 并行推进两支：规划支（1 Hz，路径仍有效且目标未变就跳过 `ComputePathToPose`；规划失败先清 global costmap 重试 1 次）和跟踪支（`FollowPath`，失败先清 local costmap 重试 1 次）。
2. 整体失败后进 `RoundRobin` 恢复：清两张图 → `Spin 1.57` → `Wait 5`，轮流使用，最多 6 次。
3. 没有 BackUp。但 `behavior_server` 的 `behavior_plugins` 仍加载了 `backup`、`drive_on_heading`，只是 BT 不调用——有人直接调 `/backup` action 时只剩桥接那道钳位抦着。

Nav2 没有「被困」检测：被困时只会在清图 / 转 / 等之间循环。

### 6.2 到点判定与 stateful

`SimpleGoalChecker` 的逻辑：

```latex
\text{reached} = \big(\lVert p - g \rVert < \epsilon_{xy}\ \lor\ \text{latched}\big)\ \land\ |\theta - \theta_g| < \epsilon_{yaw}
```

`stateful: true` 时一旦进入 ε\_xy 就锁存（latched），后面原地转时不再检查位置。对 G1 很关键：原地转会把身体甩出 5\~17 cm，大于 ε\_xy = 0.10；不锁存就会反复「出圈 → 要往回走 → 又不能慢速微调（min\_vx 0.3）→ 绕圈」。这就是用户实测 `stateful: false` 到不了点的原因（2.6，别再提）。

另外两个检查器：`progress_checker` 要求 15 s 内移动 ≥ 0.10 m；controller\_server `failure_tolerance 0.3` 允许控制器短暂失败不立即 abort。

### 6.3 生命周期与「参数到底生效了没有」

- 参数只有一份：`nav2_params.yaml` 就是运行值，launch 只按 `use_keepout` / `use_realsense_obstacles` 删层。核对用 `ros2 param get`，而且要先 source `dds_env.sh`，否则 param 服务全部超时。
- 有些参数不在动态回调里（如 STVL `update_footprint_enabled`、`obstacle_range`），改了必须重启整套栈。
- 重启只用 `g1_service.sh restart`。`mode_set idle/patrol` 只重启 Nav2，其它进程是旧状态，参数半新半旧会误判实验（2.3）。
- install 里的参数文件被就地改过（3.5.8）：10-03 的 `stateful: false` 试验残留在 128.146 上。部署前用 md5 对比 install 与本地。
- planner\_server 段错误（3.5.3）：禁行区掩码重发时 `KeepoutLayer::maskCallback()` 释放了 global costmap 正在遍历的数组。自己写 costmap 插件时，回调线程和 `updateCosts()` 必须持同一把锁。
- kill launch 父进程会留孤儿节点（3.5.5），和新实例同名冲突。

### 6.4 本阶段动手核对

- [ ] 读 nav2\_behavior\_tree 里 `IsPathValid` 的实现，说清它用什么代价阈值判失效，再推算「人站在路径上」时多久会触发重规划。
- [ ] 给 128.146 的 install 和本地 `nav2_params.yaml` 做一次 md5 对比。
- [ ] 想一想：如果要加「转完补一小段位置修正」（4.3），应该改 BT、goal\_checker 还是控制器？各自的代价是什么？

## Orin 30524 导航问题（10-24\~10-27）

结论：无 Thor 背包的 G1 和前面六个阶段假设的带背包 G1 运动特性差很多，导航"走得差"的主因依次是蟹行、半径被人改小、不重规划和 RPP 不会绕障。对应改法全部已部署：换成 shim 控制器后，实机到点从 31/38 升到 49/50，collision ahead 从 468 次降到 4 次。最后一项（换动作前站稳）还没实机测。

只给 Orin 的值都在 `tools/deploy/orin_docker/*.local.yaml`；下表"仓库默认"的几项会随部署带到 Thor。详细记录在 CLAUDE.md 2.6、3.7、4.16。仿真都在 `src/test/nav_goal_sim/`，用的是 Orin 实测模型（死区、增益、蟹行、原地转漂移、延迟）。

| 日期 | 阶段 | 现象 | 根因 | 解决 | 状态 |
| --- | --- | --- | --- | --- | --- |
| 10-26\~27 | 4 控制 + 5 速度链 | 急停后 0.1 s 就原地转、转完 0.5 s 就起步，重心前倾 / 偏一侧有摔倒风险；到点转身冲过头 \~9° | 动作之间没有过渡，G1 速度只有"≥0.3"和"0"两档 | shim 加 `settle_time` + `final_rotate` | 10-27 已部署，未实机测、未提交 |
| 10-26 | 4 控制 | 障碍逼近不会让、走走停停 | RPP 只按碰撞预测停车，不会局部绕障 | 控制器换 shim：远处 MPPI、近目标 RPP | 10-26 17:25 生效，实机明显变好 |
| 10-26 | 3 规划 + 6 BT | 路径离障碍 0.4\~0.5 m，同一处急停 5 次 | 规划后才看到的障碍只要没压进 253，旧 BT 就不重规划 | BT 加 `PathExpiringTimer 2 s`（仓库默认） | 10-26 已部署 |
| 10-26 | 5 速度链 | 弧线上步态不稳 | 主因是 collision ahead 急停再起步，不是弧线本身 | 试过 `walk_max_wz`，已撤回 | 由上两行解决 |
| 10-25 | 2 Costmap | 跟线变好后仍总卡障、路径贴墙 0.6 m | 网页"避障半径"设 0.4 时把膨胀联动改成 0.6 | 网页只改 robot\_radius；仓库 robot\_radius 0.40、膨胀 0.85 | 已部署 |
| 10-25 | 5 速度链 + 4 RPP | 一直偏路径一侧 \~9 cm，直线越走越左、卡进障碍 | 只发 vx 时实际行进方向偏左 9.5°（蟹行） | A + B + 航向补偿帧 `base_link_nav` | 10-25 21:10 部署，xte p50 0.015 m |
| 10-25 | 3 规划 | 转弯切内角，原地转一甩就进 253 | `cost_travel_multiplier 2.0` 时路径贴膨胀带内侧 | 改 10.0（仓库默认）；原地转 0.9 | 已部署 |
| 10-25 | 5 速度链 | 只原地转、不走弧线的尝试 | 用户觉得弧线容易摔 | 部署 20 min 后用户要求撤回 | 已撤回，别再提 |
| 10-24 | 5 速度链 + 6 到点 | 到点前绕圈 50 s\~2.5 min | 原地转指令 ≤ 0.29 是硬死区，身体还绕右侧 0.28 m 的点画圈 | min\_wz 0.32；容差 0.10 → 0.3 | 已部署，到点精度 \~0.25 m |
| 10-24 | 6 BT | 贴墙被困 | 没有后退 | 该机实测能退，放开 BackUp 脱困 | 已部署，未验证 |

### 速度链：死区、走路转向与蟹行补偿（A/B 方案）

跟线一直偏一侧 \~9 cm 的根因是蟹行，不是转向死区；只改速度桥（A）改不了，加上航向补偿帧后实测横向偏差 p50 0.015 m。

**Orin 实测的执行特性**（直接调 `SetVelocity`，不经过桥）：

| 动作 | 实测 | 对导航的影响 |
| --- | --- | --- |
| 原地转（10-24） | 指令绝对值 ≤ 0.29 完全不转，0.30 起转，是硬死区；实际 / 指令 0.7\~0.8 | 桥的 min\_wz 不能低于 0.30，取 0.32 |
| 原地转漂移（10-25，转 120°） | 逆时针 0.6 → 0.22\~0.33 m、0.8 → 0.15\~0.20、1.0 → 0.08\~0.10；顺时针 0.06\~0.15 | 转得越快漂得越少，原地转改 0.9（smoother 上限） |
| 走路转向（10-25，vx 0.4） | 没有死区，基本线性：wz 0.10 → 0.054\~0.066、0.20 → 0.13、0.30 → 0.21\~0.23 | 走路时不该抬 wz |
| 只发 vx 直走（10-25） | 实际行进方向比机体航向偏左 \~9.5°（定位 +9.2°、`/odommodestate` +9.8°、motion\_test +10.3\~11.1°） | RPP 跟线偏一侧 |
| 后退（10-24） | −0.1 不动；−0.2 退 0.12 m / 1.5 s；−0.3 退 0.25 m，没摔 | 该机可放开 BackUp（阶段 5.4 四道防线的例外） |

**为什么蟹行会让 RPP 偏一侧**。阶段 4.2 的纯追踪按机体航向算曲率。机器人正好在路径上且航向沿路径时，RPP 给 wz = 0，但实际往左偏了 α = 9.5°，于是一直漂到右修正和蟹行相抵的位置。前视点在前方 L\_d 处时，平衡点的横向偏差约为：

```latex
e_{\perp} \approx L_d \tan\alpha = 0.6 \times \tan 9.5^\circ \approx 0.10\,\text{m}
```

这正是实机"一直偏 9 cm"。转向死区、桥抬速都不影响这个平衡点，所以只改 A 无效。另外每步上身左右晃 ±7 cm 是步态本身，遥控时也有，导航去不掉。

**排查中讨论过、没做的**：按步态周期平滑定位航向（会晚 \~0.5 s）；把桥的每个速度都加上死区值（走路转向本来就没死区）。

**改法**（`g1_nav_bridge`，10-25 21:10 部署）：

- **A**：走路时 wz 原样透传（`walk_min_wz 0`），`wz_stop 0.15` 只决定原地时多小的 wz 算停。
- **B**：原地转 `rotate_to_heading_angular_vel 0.9`。
- **航向补偿**：新节点 `g1_crab_comp_frame` 发布 `base_link → base_link_nav`，走路时把航向加上蟹行角，停下 / 原地转时与 base\_link 重合：

```latex
\psi_{\text{nav}} = \psi + g\,\alpha,\quad g = \operatorname{clamp}\!\left(\frac{|v| - 0.10}{0.10},\ 0,\ 1\right),\quad \alpha = 10^\circ,\ \tau = 0.3\,\text{s},\ 20\,\text{Hz}
```

只有 local costmap 的 `robot_base_frame` 改成 `base_link_nav`（controller 和 goal\_checker 取的位姿都来自这里）；global costmap、planner、behavior\_server、bt\_navigator 仍用 base\_link。

**仿真**（`run_track_test.py`，2 种子 × 9 段，横向偏差按定位位姿、到点误差按骨盆真实位置）：

| 方案 | 横向偏差 p50 / p95 / 带符号均值 (m) | 到点误差 (m) | 锁死段 |
| --- | --- | --- | --- |
| 现状（抬速 0.32、原地转 0.6、容差 0.3） | 0.105 / 0.25 / +0.11 | 0.24 | 1/18 |
| A | 0.100 / 0.24 / +0.10 | 0.22 | 2/18 |
| A+B | 0.103 / 0.25 / +0.11 | 0.20 | 0/18 |
| A+B+航向补偿 | 0.064 / 0.19 / ±0.03 | 0.18 | 0/18 |
| A+B+航向补偿+容差 0.15 | 0.068 / 0.195 / +0.01 | 0.10 | 0/18 |

锁死都发生在往西走、蟹行把机器人推向南墙时，加补偿后 0 次。单独收紧容差 0.15 会多出锁死，必须和补偿一起收。

**实测**：10-25 21:3x 直线跟线 xte p50 0.015 m / p95 0.09 m，补偿方向对。容差 0.15 还没收；换 shim 后 MPPI 也用 `base_link_nav`，补偿配 MPPI 的效果还没单独评估。别再试 `wz_stop 0.05`：那轮跟线更差（p95 0.21 → 0.25 m）。

### Costmap 与规划：切内角、半径被改小、不重规划

路径贴障有三个相互独立的原因，分别在阶段 3.2 的代价权重、阶段 2.3 的半径 / 膨胀、阶段 3.4 的重规划策略上；三处都改了仓库默认值，还没部署到 Thor。

**1. 转弯切内角（10-25）**

- 现象：转弯时总卡进障碍物层。原地转把身体甩出去（Orin 13\~41 cm），就进了 253 内切带，RPP 和 Spin 都报 collision。
- 根因：阶段 3.2 里 g(n') = g(n) + ℓ·(1 + α·c/252) 的 α = `cost_travel_multiplier`。α = 2.0 时贴着膨胀带内侧走的代价不够高，转弯路径离障碍只有 0.6\~0.7 m，而 RPP 严格沿路径走。
- 解决：α 2.0 → 5.0（实测路径贴在膨胀带外沿 0.84\~0.90 m）→ **10.0**；`inflation_radius` 0.75 → **0.85**（local / global / MPPI critic 同改）；该机原地转 0.35 → 0.9（上一节，转得越快漂得越少）。

**2. 网页"避障半径"把膨胀也改小了（10-25）**

- 现象：跟线变好后仍总卡障，路径贴墙 0.6 m 走；planner 报 "no valid path found"。
- 根因：有人在网页把避障半径设成 0.4，网页按"膨胀 = 半径 + 0.20"联动改成 0.6。阶段 2.3 的代价梯度带宽 = inflation − r，只剩 0.2 m，规划器感觉不到离墙远一点的好处。从 3 个包反推当时的 r / inflation 分别是 0.4/0.85、0.4/0.6、前 0.5/0.85 后 0.4/0.6，说明一直有人在改。
- 解决：当场 `ros2 param set` 改回；网页改成**只改 robot\_radius、膨胀只读**，膨胀 < r + 0.10 时拒绝。仓库默认 robot\_radius 0.50 → 0.40（窄道能挤进去，膨胀不动，路径离障碍不变）；MID360 足迹剔除和 D435 手部剔除仍是 0.50；collision\_monitor 停车圈 0.70 → 0.60。
- 经验：排查卡障先 `ros2 param get` 两张 costmap 的 `robot_radius` 和 `inflation_layer.inflation_radius`，别先怀疑规划器。

**3. 规划后才看到的障碍不触发重规划（10-26）**

- 现象：路径有时离障碍只有 0.4\~0.5 m（10-25 21:54 "2 号点 S 弯贴南墙"）；网页截图里 `/plan` 的起点在机器人身后，说明是很久以前规划的。
- 排除平滑：按 jazzy 源码复现 SmacPlanner2D（A\* + 内置平滑），干净的 S 弯 / 直角弯里平滑只往内拉 2 cm，A\* 守在膨胀外沿 0.85 m。
- collision ahead 归因（3 个包 30 次）：29 次是实物（前后持续、D435 和 MID360 都标），机器人离路径 ≤0.1 m，路径离障碍 0.38\~0.73 m。jazzy RPP 的足迹压到 254 就判撞，r = 0.4 时中心离障碍 \~0.45 m 就会停。三类来源：① 规划时走廊中间有 1\~4 格临时障碍，路径被挤到离南墙 0.41 m，之后 11\~26 s 不重规划，同一处急停 5 次；② 走廊中间有地图里没有的实物；③ A\* 贴着 0 代价区边缘走（弯道内侧），而实时传感器看到的墙比地图上的墙近 0.1\~0.3 m。
- 根因：阶段 3.4 写的限制。旧行为树只在路径进 253 时重规划，规划后才看到、离路径 0.4\~0.8 m 的障碍不会让它改道。
- 解决：两棵行为树都加 `PathExpiringTimer 2 s`，每 2 s 必定重规划。
- 仿真（`run_replan_test.py`，走廊里只有传感器看得到的箱子）：旧树一条路径走到底，机器人离箱子 0.43\~0.65 m，2/6 次各触发 9 次 collision ahead；新树 2 s 内改道，0.76\~0.86 m，0 次。障碍一开始就在 global costmap 里时，规划器自己走中线（0.83 m）。
- 状态：10-26 已部署 Orin。很快又换了 shim，所以下一节的实机数据已经包含新 BT，单独的效果没有统计。

**顺带查清的一件事：弧线步态不稳（10-26）**。速度曲线里加减速本身是线性的（vx 0.035 / 拍、wz 0.06 / 拍）。走路 226 s 里"走着急停"40 次，32 次是 RPP collision ahead（vx、wz 同时清零，站 1\~2 s 再起步），88% 在弧线上；躯干横滚 / 俯仰在弧线和直线上几乎一样。所以"不稳"主要是急停再起步。试过的 `walk_max_wz`（走路转向上限 0.35）管不到急停，已撤回；velocity\_smoother 的 `CLOSED_LOOP` 会静止起步死锁（仿真 40 s 位移 0），不能用。

### 控制器 RPP → shim：远处 MPPI、近目标 RPP

照轮式参考机 128.23 的结构写了自己的 shim 控制器，10-26 17:25 在 Orin 生效后实机明显变好；10-27 又给它加了"换动作前站稳"和"到点转身"，已部署、还没实机测。

**为什么换**。轮式机 128.23 用同一个 SmacPlanner2D，路径不贴障、障碍逼近会让。对照下来主要差在控制器：它用自研的 `aid_pure_pursuit_shim_controller`，而 G1 用 RPP。阶段 4.2 的 RPP 只沿路径追前视点，碰撞预测一报就停车；阶段 4.3 的 MPPI 每周期采样几千条轨迹，由 ObstaclesCritic / CostCritic 打分，会当场把轨迹往低代价侧推。MPPI 的问题是离目标近时会抄近路（阶段 4.3），所以近目标要交给 RPP。轮式机另外还有 robot\_radius 0.225、local costmap 在 odom 系、360° 2D 激光射线清除。nav2 自带的 RotationShimController 只管起步原地转、不管终点；轮式机的 .so 是 humble 编的，G1 跑 jazzy，都不能直接用。

**结构**（新包 `aid_nav_shim_controller`，切换规则每个控制周期判一次）：

1. 新目标起步时，若朝向与前方路径方向差 > 45°，先原地转到 < 0.3 rad（0.9 rad/s）。
2. 离目标 ≥ 0.6 m：交给 MPPI（参数照搬仓库里保留的 `FollowPathMPPI`）。
3. 离目标 < 0.6 m：交给 RPP，退出有 0.3 m 滞回，避免在边界上来回切。
4. 卡住检测：MPPI 阶段 10 s 内沿路径剩余长度没缩短 0.25 m 就报失败，而且要一直报到 controller\_server 中止，否则会被 `failure_tolerance` 吞掉、行为树恢复不了。

部署方式：`/opt/G1/nav2_params.shim.local.yaml` 是一份完整的覆盖，`nav_controller_switch.sh rpp|shim` 只改 local.env 指向哪份，切完重启 g1-robot；原 RPP 配置没动，验证不过可以切回去。

**仿真**（`run_shim_test.py`，7 个障碍场景）：迎面来人 RPP 两次都撞、shim 不撞；窄道两者都基本过不去，属于 robot\_radius 的问题。

**实机对比**（同一场地、同一套目标点，RPP 16:12 包 vs shim 17:34 包）：

| 指标 | RPP | shim |
| --- | --- | --- |
| 到点成功 | 31/38 | 49/50（最后 1 趟是手动取消） |
| collision ahead 停车 | 468 次 / 45 段 | 4 次 / 3 段 |
| 卡住总时长 | 437 s | 10 s |
| 恢复行为 / BackUp 失败 | 57 / 18 | 0 / 0 |
| 单程用时中位数 | 19.4 s | 19.5 s |
| 速度跳变（每分钟 / 每趟） | 24.9 / 12.7 | 21.8 / 7.4 |

RPP 那次最大的问题：到点原地转把机器人挪进墙 0.4 m 内，接着 RPP、BackUp、Spin 全判碰撞，一卡 30\~40 s。shim 还剩：33 次 Optimizer fail（集中在 7 段、每段 0.5\~2 s，临时障碍贴到 0.40\~0.6 m，都靠重规划自己恢复）；控制循环掉帧 22 次 / 17 min（多为 7\~9.7 Hz，最低 5 Hz，Orin 负载 \~14、MPPI batch 2000）。两者暂不改。

**新发现的问题：换动作不等站稳**。用户反馈急停后重心前倾、再起步容易摔，转弯时重心偏一侧、停住再转也有风险，S 弯和进出发点那段最不稳。shim 包 50 次到点的统计（中位数）：

| 时刻（相对到点） | 发给 G1 | 机器人实际 |
| --- | --- | --- |
| 停步 | vx 0.30 一步到 0，0.1 s 后开始原地转 | 身体还以 0.27 m/s 往前冲 |
| 开始转的 1.5 s 内 | 转向中断或反向（D 点 9/17、C 点 8/16、B 点 7/16 次） | RPP 先转向路径方向、再转向目标朝向，两者常相反 |
| 到位 | 0.9 rad/s 一步到 0 | 还在转 0.6 rad/s，站稳后航向误差从 4° 变成 9° |
| 下一个目标 | 0.5 s 后起步 vx 0.30 | 身体刚停稳 |

根子不在 shim，RPP 那份包也一样。阶段 5.3 的桥把 0.05\~0.3 的 vx 抬到 0.3，发给 G1 的速度只有"≥0.3"和"0"两档，没法渐变停车，只能在动作之间插等待。

**改法**（shim 输出端，不动桥、不动 G1 参数）：

- `settle_time 0.6`：在走、后退、左转、右转之间切换，或停下后再动时，先发 0；至少站 0.6 s，且 odom 降到 |vx| < 0.15、|wz| < 0.3（最多等 1.2 s）才放行。动作类别按发给桥之前的指令判。
- `final_rotate true`：进到 xy 容差内后不再交给 RPP，由 shim 原地转向目标朝向；方向一开始定下（误差 > 2.6 rad 时不换向）；按下式减速（Δψ 是剩余角度，ε\_ψ 是 yaw 容差），进容差边界时只剩 0.35 rad/s；身体漂出 xy 容差就交回 RPP。

```latex
\omega = \min\!\left(\omega_{\max},\ \sqrt{\omega_{\min}^2 + 2\,a\,\left(|\Delta\psi| - \varepsilon_\psi\right)}\right),\qquad \omega_{\max} = 0.9,\ \omega_{\min} = 0.35\,\text{rad/s},\ a = 1.5\,\text{rad/s}^2
```

代码默认是开的，覆盖文件里显式写出；删掉这几行不等于关。要关：在 `nav2_params.shim.local.yaml` 的 `controller_server.FollowPath` 下写 `settle_time: 0.0`、`final_rotate: false`。

**仿真**（按 10-26 实机目标顺序回放 + 7 个障碍场景）：

|  | 旧 shim | 新 shim |
| --- | --- | --- |
| 到点成功 | 75/76 | 114/114 |
| 走路直接变原地转 / 原地转直接起步 | 88 / 107 次 | 1 / 1 次 |
| 身体没停稳就换动作（每趟） | 3.2 | 0.05\~0.2 |
| 停稳后航向误差 | 9.4° | 4.1° |
| 每趟用时中位数 | 18.6 s | 20.5 s |
| 7 个障碍场景 | 12/14 | 12/14，离障距离不变 |

状态：10-27 09:50 已部署（旧版备份 `/opt/G1/backup_1027_settle/`），待实机看急停后起步、S 弯、到 D 点转身是否稳，每趟多 \~2 s 能否接受；通过后再提交仓库。

## 按实际问题倒推：每个坑在数据流哪一段

从 CLAUDE.md 第 2\~4 章挑出 14 个 Nav2 相关的问题。按数据流归类后，一半在 costmap 和速度链，而且几乎都是「Nav2 的假设和 G1 不符」，不是 Nav2 本身的 bug。最后两行还没解决。

| 现象 | 数据流位置 | 根因 | 涉及的知识点 |
| --- | --- | --- | --- |
| 人走后致命格挂 174 s（3.3.1） | Costmap 合并 | MID360 盲区射线到不了；层间取 max；先裁高度再清除 | 射线清除 vs 衰减清除、层合并规则 |
| 导航时「随时都是障碍物」（3.3.3） | Costmap 输入 | D435 飞点、前摆的手、机身 / 地面回波 | 按来源归因、自身点过滤 |
| 贴家具走时判当前位姿已碰撞（3.3.2） | Costmap 自清 | STVL 自清开关是整层的 | robot\_radius 的三重作用 |
| 转向时满屏假障碍（2.5） | 输入 TF | 用高频外推位姿摆扫描，差 0.1\~0.5 s | 时间戳与 TF 查询 |
| `/odom` 没有发布者（3.5.1） | 输入 | Python 节点缺 `__main__` | 节点存活 ≠ 在发布 |
| 到点偏 \~0.5 m、停车多转 15\~27°（3.4.2） | 速度链 | `turn_min_vx 0.2` 把原地转改圆弧；减速段被抬速 | 执行器非线性、平滑器公式 |
| Hybrid + MPPI 均偏 0.31 m（3.4.2） | 局部控制 | GoalCritic 阈值内路径形状不计分 | MPPI critic 的作用距离 |
| Hybrid + RPP 单程 46 s（3.4.2） | 全局规划 | 窄处调头圈规划失败 | 运动模型与可行性 |
| 容差 0.20 时提前停 0.14\~0.2 m（3.4.2） | 到点判定 | 进容差就原地转，容差 = 误差下限 | goal checker 与控制器的配合 |
| `stateful: false` 到不了点（2.6） | 到点判定 | 原地转位移 > 容差，又不能慢速微调 | 锁存逻辑 |
| 切巡逻模式 planner\_server 段错误（3.5.3） | Costmap 插件 | 掩码回调和更新线程竞争 | 插件线程模型 |
| 改了参数结果对不上（2.3 / 3.5.8） | 生命周期 | 局部重启、install 被就地改 | 参数加载与核对 |
| 进点冲过头（4.6，未解决） | 速度链 | `min_vx 0.3` 吃掉 RPP 进点减速（推断） | RPP approach scaling |
| 有人挡路时的行为（4.4，未测） | 规划 + 控制 | RPP 只停不绕，靠路径失效重规划 | IsPathValid、局部避障 |

### 通用的调试方法（从这些坑里总结）

1. **先问「这个假设实测过吗」**：「G1 不能原地转」拖了一周，遥控转 8 次就推翻了。`min_vx 0.3` 是下一个同类假设。
2. **先分层、再找来源**：订阅 `*_raw`，把每个 254 归到层，再查它的支撑点；RViz 里看到的不算数。
3. **一次只改一个变量**：三项同时跳变无法归因（MPPI ObstaclesCritic 注释里写明了这一条）。
4. **测量要用真值**：到点误差按激光核对的位置算，否则定位误差会混进来。
5. **沿数据流对照每一级的输入输出**：`/cmd_vel_nav` → `/cmd_vel` → 桥接日志，一级级看哪一级改了指令。
6. **结论落到测试里**：每个定下来的参数都有 `test_g1_direct_config.py` 断言和实测理由，改参数要同步改测试。

## 阅读顺序与参考资料

建议 6 周，按数据流从输入到执行。costmap 和控制各占两周，因为坑最多。

| 周 | 内容 | 对照的代码 / 文件 | 产出 |
| --- | --- | --- | --- |
| 1 | 阶段 1 + 6：TF、话题拓扑、生命周期、BT | `g1_navigation_direct.launch.py`、`navigation2.launch.py`、BT xml | 自己画一张节点 / 话题图，和下面的数据流图对照 |
| 2 | 阶段 2 上：层合并、膨胀公式 | `nav2_params.yaml` costmap 段、`inflation_layer.hpp` | 手算代价曲线，改正 YAML 里过时的注释 |
| 3 | 阶段 2 下：STVL、两个过滤节点 | `scan_range_filter.cpp`、`d435_mark_filter.cpp`、STVL 源码 | 用回放台复现一次 walkby 的修复前 / 后 |
| 4 | 阶段 3：Smac 2D / Hybrid-A\* | nav2\_smac\_planner 源码 | 解释为什么 Hybrid 在前台规划失败 |
| 5 | 阶段 4：RPP 与 MPPI | RPP / MPPI 源码、`goal_err_1006*` 数据 | 手推一个控制周期；用 `ana.py` 找出抄近路的位置 |
| 6 | 阶段 5：速度链与桥接 | `cmdvel_to_sport.cpp`、`nav_bridge.yaml`、`nav_goal_sim` | 设计 `min_vx` 低速实测方案（4.6） |

每周的方法一致：先读公式，再在代码里找到对应的变量，最后拿一次实际踩坑的数据验证。开发机是 humble、Thor 是 jazzy，读源码时以 jazzy 分支为准（插件名 `::`、`progress_checker_plugins` 复数等差异见 YAML 开头）。

### 参考资料

以下论文和书目凭记忆列出，未联网核对，标题和年份可能有出入。

- Nav2 官方文档（docs.nav2.org）：Configuration Guide（每个参数的含义）和 Tuning Guide（膨胀、控制器选型）。
- Macenski 等，The Marathon 2: A Navigation System（IROS 2020）：Nav2 整体架构、BT、生命周期。
- Macenski 等，Regulated Pure Pursuit for Robot Path Tracking（Autonomous Robots，2023）：阶段 4 的公式出处。
- Coulter，Implementation of the Pure Pursuit Path Tracking Algorithm（CMU-RI-TR-92-01，1992）：纯追踪原始推导。
- Williams 等，Information Theoretic MPC for Model-Based Reinforcement Learning（ICRA 2017）：MPPI 加权公式。
- Macenski 等，Spatio-Temporal Voxel Layer（IJARS 2020）：STVL 的设计和衰减模型。
- Dolgov 等，Practical Search Techniques in Path Planning for Autonomous Driving（2008）：Hybrid-A\*。
- Macenski 等关于 Smac Planner 的论文（代价感知、运动学可行规划，约 2024）。
- Colledanchise、Ögren，Behavior Trees in Robotics and AI（2018）：阶段 6。
- 本仓库：`lightning_ws/CLAUDE.md` 第 3\~5 章、`src/test/nav_goal_sim/README.md`、`tools/nav2_debug/`。配套的定位侧文档见《Lightning-LM 数据流详解》。
