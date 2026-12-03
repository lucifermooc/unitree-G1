# Lightning-LM 数据流详解（对照代码与公式）

Oct 27, 2026 · @肖遥

## 结论：你在用 Lightning-LM，而且是改过的版本

是的。G1 的建图和定位全部跑在 `lightning_ws/src/lightning-lm` 上，在线入口是 `run_loc_online`（定位）和 `run_slam_online`（建图）。上游是高翔团队开源的 Lightning-LM（对照上游 1325fed），它把 AA-FasterLIO、g2p5 栅格、回环、NDT 定位和轻量优化库 miao 打包在一起。

你们实际用到的模块和改动：

| 模块 | 源码位置 | 是否在用 | 我们改过什么 |
| --- | --- | --- | --- |
| 点云预处理 | `src/core/lio/pointcloud_preprocess.cc` | 建图 + 定位 | 盲区括号 bug（上游就有）、去重比较对象 |
| LIO（ESKF） | `src/core/lio/eskf.*`、`laser_mapping.cc`、`imu_processing.hpp` | 建图 + 定位 | 积压帧补跑、IMU 队列 1000 |
| 回环 + 位姿图 | `src/core/loop_closing/`、`src/core/miao/` | 建图 | 子图 ±20 关键帧、只用 x/y/航向修正 |
| NDT 定位 | `src/core/localization/lidar_loc/`（pclomp） | 定位 | 线搜索符号 bug、epsilon、重力约束、loc\_guard 守护 |
| 定位融合 | `localization.cpp`、`pose_graph/pgo*` | 定位 | 单帧跳变检查、fast\_converge |
| 2D 栅格 | `src/core/g2p5/` | 建图 | 扩容错位修复 |

踩过的坑里有三个是上游自带的 bug（盲区不生效、pclomp 线搜索被关掉、g2p5 扩容错位），不是你们配置错了。这也说明这套代码要按数据流逐段吃透，不能只当黑盒调参。

## 全局数据流总览

一帧数据从 MID360 进来，经预处理、去畸变、LIO，再分成建图和定位两条路。下面各阶段的编号就是图里的 ①\~⑦。

&#91;embedded content: Lightning-LM 数据流 · 7 个阶段，3 处根因\]

定位模式下 LIO 仍在跑，它给 NDT 提供初值，所以①的机身点同时污染了 LIO 和 NDT。下游的 Nav2 只用⑥的 map.pgm 和⑦的 TF。

## 阶段 1：点云与 IMU 预处理——你们最大的坑就在这里

这一段决定了后面所有算法看到的是什么。你们 3 个最严重的问题里有 2 个出在这里：Z 下限填错导致每帧只剩 20 点（3.1.1），盲区括号 bug 让每帧约 40% 机身点进了 LIO 和 NDT（3.2.9）。

### 1.1 数据入口

- MID360 发 `livox_ros_driver2/CustomMsg`，每个点带 `offset_time`（ns，相对帧头）。
- `PointCloudPreprocess::Process(CustomMsg)`：`src/core/lio/pointcloud_preprocess.cc:35`。三道过滤按顺序为：按 `point_filter_num` 抽点 → 雷达系 z 裁剪 `height_min/max` → 去重 + 盲区。
- 点的 `time` 字段单位是 ms（`offset_time / 1e6`，第 64 行），去畸变时又除 1000 变成 s。单位链要自己推一遍。

### 1.2 盲区过滤：一个括号的代价

正确的判定是「与前一点不重合」且「距离超过盲区」：

```latex
\text{valid}_i = \big(|x_i-x_{i-1}|>\epsilon \lor |y_i-y_{i-1}|>\epsilon \lor |z_i-z_{i-1}|>\epsilon\big) \land \big(x_i^2+y_i^2+z_i^2 > d_{\text{blind}}^2\big)
```

上游写成 `a || b || c && 距离>blind`，由于 `&&` 优先级高于 `||`，盲区只和 z 项结合，实际从未生效。修复后 `blind` 从 0.1 改到 0.4 m（机身点 ≤ 0.25 m，0.25\~0.6 m 实测无点）。

要点：理解「机身点」为什么毒。它在机体系里不动，对 LIO 来说是一组「说我没动」的观测，导致走廊 6 m 少算 0.24 m；对 NDT 来说它跟着雷达走，把目标函数的全局最优拉到 1.8 m 外。

### 1.3 IMU 初始化

`ImuProcess::IMUInit`（`src/core/lio/imu_processing.hpp:129`）在静止时做递推均值和方差：

```latex
\bar a_N = \bar a_{N-1} + \frac{a_N - \bar a_{N-1}}{N},\qquad b_g = \bar\omega,\qquad g = -\frac{\bar a}{\|\bar a\|}\,9.81
```

开了 `gravity_align_init` 时，初始旋转取把加计「上」方向转到世界 +z 的最小旋转，地图 z 轴因此对齐重力，定位时 `gravity_constrain` 依赖这个结果。注意当前版本状态只有 12 维（p、R、v、b\_g），加计偏置和外参不再在线估计，所以外参必须填对（3.1.2 的符号问题）。

### 1.4 去畸变（运动补偿）

`ImuProcess::UndistortPcl`（`imu_processing.hpp:189`）先用 IMU 中值积分把状态前向递推到帧尾，记下每个 IMU 时刻的位姿；再把每个点反向变换到帧尾雷达系：

```latex
p^{L_e} = R_{IL}^{\top}\Big( R_{e}^{\top}\big( R_i\,(R_{IL}\,p^{L_i} + t_{IL}) + t_i - t_e \big) - t_{IL} \Big),\quad R_i = R_k\,\mathrm{Exp}(\omega\,\Delta t),\ t_i = p_k + v_k\Delta t + \tfrac12 a_k\Delta t^2
```

这一步要和你们的两个问题对照看：

- `dt > 0.1` 时打 `get abnormal dt` 并中断递推（3.1.3 快转多层墙）。根因是 IMU 断档 0.1\~0.3 s，递推丢了这段旋转，点云被摆错。
- `/lightning/registered_scan` 就是这里的输出，stamp = 帧尾时刻。下游必须按这个时刻查 TF，不能用高频外推位姿。

### 1.5 本阶段动手核对

- [ ] 手推 MID360 倒装、pitch +2.3° 时地面在雷达系的 z（答案约 −1.24），解释为什么 `height_min` 必须为负。
- [ ] 用 `--loc` 录的包统计一帧里距离 < 0.4 m 的点占比，确认修复前后差异。
- [ ] 在 `UndistortPcl` 里画出 `imu_pose_` 的时间轴，弄清楚 `last_imu_` 为什么要接到帧头。

## 阶段 2：LIO 状态估计——迭代误差状态卡尔曼（IESKF）

LIO 是全栈的「相对运动」来源：建图靠它拼图，定位靠它给 NDT 初值。你们实测 LIO 走 85 分钟回起点只差 9 cm，但机身点让单趟走廊少算 4%（修复后 0.8%）。

### 2.1 状态与预测

状态 12 维：x = \[p, R, v, b\_g\]，定义在 `src/common/nav_state.h:24`（`kPosIdx=0, kRotIdx=3, kVelIdx=6, kBgIdx=9`）。预测在 `ESKF::Predict`（`src/core/lio/eskf.cc:38`）：

```latex
\dot p = v,\quad \dot R = R\,[\omega_m - b_g]_\times,\quad \dot v = R\,a_m + g,\quad \dot b_g = n_{bg}
```

```latex
P_{k+1} = F P_k F^{\top} + Q\,\Delta t^2,\qquad F_{v,\theta} = -R\,[a]_\times,\ F_{\theta,b_g} = -I
```

对应代码是 `nav_state.h` 里的 `cov.block(kVelIdx, kRotIdx) = -R * hat(acc)`。先把「误差状态在流形切空间里」这件事吃透，否则后面的 boxplus / boxminus 和雅可比都看不懂。

### 2.2 观测：点到面残差

`LaserMapping::ObsModel`（`src/core/lio/laser_mapping.cc:639`）对每个降采样后的点，在 iVox 里找 5 个近邻、拟合平面 nᵀx + d = 0，残差和雅可比为：

```latex
r_j = n_j^{\top}\big(R\,(R_{IL} p_j + t_{IL}) + t\big) + d_j,\qquad J_j = \big[\; n_j^{\top} \;\big|\; \big((R_{IL}p_j+t_{IL}) \times R^{\top} n_j\big)^{\top} \;\big]
```

代码中 `C = Rt * norm_vec`、`A = point_crossmat * C` 就是上式的旋转部分。还有一条外点剔除规则值得自己推：`p_body.norm() > 81 * pd2 * pd2`，即 |r| < √‖p‖ / 9，距离越远容忍越大。有效平面点少于 20 个就放弃本次更新。

### 2.3 迭代更新

`ESKF::Update`（`eskf.cc:105`）每轮重算观测，用信息矩阵形式求增量：

```latex
\delta x = \big(R\,P^{-1} + H^{\top}H\big)^{-1} H^{\top} r \; + \; (KH - I)\,\delta x_{\text{prior}},\qquad x \leftarrow x \boxplus \delta x
```

这里 R 是标量观测噪声（代码 `P_temp = (P_ / R).inverse()`），HᵀH 和 Hᵀr 在 `ObsModel` 里逐点累加。

三个保护机制要重点看，它们直接对应 glog 里能看到的现象：

- **退化投影**：对 HᵀH 做特征分解，特征值 < 最大值 × 1e-3 的方向不更新。走廊轴向就是典型的弱方向。
- **步长拒绝**：单次更新超过 0.5 m 或旋转上限就打 `Reject ESKF iter update` 并退回。你们 3.1.1 里「拒绝次数 17 → 0」就是这条日志。
- **Anderson 加速**（`use_aa`）：残差不降反升时停止迭代。

### 2.4 关键帧与局部地图

- 关键帧门限：`kf_dis_th 1.0` m 或 `kf_angle_th 10`°（`laser_mapping.cc:308`）。定位只在关键帧跑 NDT（`loc_on_kf: true`），所以这两个数字也决定了定位频率（行走时约 2 Hz）。
- `MakeKF` 里的 `20 / 180 * M_PI` 是整数除法，结果为 0（`laser_mapping.cc:420`）。这是一个值得留意的 C++ 细节。
- 局部地图用 iVox（`src/core/ivox3d/`），分辨率 0.5 m，NEARBY18 邻域。

### 2.5 本阶段动手核对

- [ ] 从 SO(3) 上的扰动模型自己推一遍 J\_j 的旋转部分，和代码逐项对上。
- [ ] 在 glog 里统计 `Reject ESKF iter update` 和 `No enough effective surface points`，对应到当时的场景。
- [ ] 对走廊一帧打印 HᵀH 的 6 个特征值，找出弱方向是不是沿走廊。

## 阶段 3：建图后端——回环检测与位姿图优化

后端只在建图时跑，它把 LIO 关键帧串成位姿图，用 NDT 找回环、用 miao（精简版 g2o）优化。你们 09-19 把回环改成子图 + 4 自由度后，回环 43 → 75 个、离群 2 → 0、墙体单线。

### 3.1 数据流

1. `SlamSystem`（`src/core/system/slam.cc`）把 LIO 的关键帧送进 `LoopClosing::AddKF`（`src/core/loop_closing/loop_closing.cc:69`）。
2. `DetectLoopCandidates`（第 101 行）按 ID 间隔和距离筛候选：每 20 帧查一次、候选至少隔 50 帧、距离 < 20 m。
3. `ComputeForCandidate`（第 173 行）：用候选帧前后各 20 帧拼子图做源点云，多分辨率 PCL NDT（不是 pclomp），分数 > 1.3 才收。
4. `PoseOptimization`（第 281 行）：加顶点、相邻 2 帧的运动边、回环边（Cauchy 核），优化 20 步后剔除离群边。
5. 优化后关键帧位姿更新，g2p5 按新位姿重绘 2D 栅格（阶段 5）。

### 3.2 公式

位姿图的目标函数。运动边和回环边都是 SE(3) 相对位姿误差：

```latex
\min_{\{T_i\}} \sum_{(i,j)\in\mathcal{O}} \|e_{ij}\|^2_{\Omega_m} + \sum_{(i,j)\in\mathcal{L}} \rho\big(\|e_{ij}\|^2_{\Omega_l}\big),\qquad e_{ij} = \mathrm{Log}\big(\tilde T_{ij}^{-1}\, T_i^{-1} T_j\big)
```

```latex
\rho_{\text{Cauchy}}(s) = \delta^2 \log\big(1 + s/\delta^2\big)
```

要理解的关键：运动边的观测值是 LIO 的相对位姿 `last_kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose()`，所以 LIO 的系统误差（如机身点导致的 4% 少算）会直接进入地图，回环只能在闭合处把它摊开。

### 3.3 你们的改动为什么有效

- **子图做源点云**（`src_submap_range: 20`）：MID360 单帧稀疏，NDT 容易停在初值附近漏掉 0.3\~0.5 m 的漂移。
- **只用 x/y/航向**（`loop_4dof: true`）：6 自由度回环边带 1\~2.5° 假倾斜，优化后房间被抬高 \~1 m。横滚/俯仰已经被 IMU 重力约束，没必要让一个弱观测去改它们。这是「不要让弱传感器改强传感器已经定住的量」的通用原则。
- 未查证：`SlamSystem::SaveMap` 不等 g2p5 重绘完就取栅格，回环后马上存图可能存到旧位姿画的图。

### 3.4 本阶段动手核对

- [ ] 读 `src/core/miao/core/graph/optimizer.cc` 和 `opti_algo_lm.cc`，对照 g2o 的 LM 写出一次迭代的步骤。
- [ ] 用 `map500d_0919` 离线对比 `loop_4dof` 开 / 关时各关键帧高度的变化。
- [ ] 在 glog 里找 `lc cand ... score` 行，画出分数分布，判断 1.3 这个门限是否合理。

## 阶段 4：NDT 地图定位——漂移问题的主战场

定位输出 = LIO 相对运动 + NDT 对全局地图的小幅修正。你们 09-29 到 10-08 的漂移（沿走廊拉偏 1.46 m、1.9 m），根因是机身点把 NDT 目标函数拉歪 + pclomp 线搜索被关掉后优化器往下坡走。修复后导航 1 h / 483 m，有效核对 27 次全部 0\~4.2 cm。

### 4.1 一帧定位的数据流

1. LIO 产生新关键帧才定位（`loc_on_kf: true`）。入口 `Localization::LidarOdomProcCloud`（`src/core/localization/localization.cpp:208`）。
2. NDT 输入是 `GetProjCloud()`：当前帧 + 最多 5 个历史关键帧各取最早 1001 点，不是纯当前帧。
3. 初值由 LIO 递推：`guess_from_lo = last_abs_pose_ * (last_lo⁻¹ * current_lo)`（`lidar_loc.cc:676`）。
4. `LidarLoc::Localize`（`lidar_loc.cc:1051`）先用 5 m 分辨率粗配，再用 1 m 精配（pclomp 多线程 NDT）。
5. 门控：低分不融合（`track_min_score`）、单帧跳变 > 0.2 m / 3° 不采信（`lidar_loc.cc:824`）。
6. 按 `balance_factor` 只注入 10% 的修正，再经 `loc_guard` 守护审核（`lidar_loc/loc_guard.cc`）。
7. `gravity_constrain` 用 LIO 重力锁定 roll/pitch（`lidar_loc.cc:882`）。
8. 结果进 PGO / 平滑器 / 外推器（`pose_graph/`），发 TF `map→base_link`。

### 4.2 NDT 的数学

目标地图按 1 m 体素分格，每格算均值 μₖ 和协方差 Σₖ。变换参数 p（x, y, z, roll, pitch, yaw）下的得分（Magnusson 2009）：

```latex
s(p) = -\sum_i d_1 \exp\!\Big(-\frac{d_2}{2}\,(x_i' - \mu_k)^{\top}\Sigma_k^{-1}(x_i' - \mu_k)\Big),\qquad x_i' = T(p)\,x_i
```

`d1/d2/d3` 对应代码 `gauss_d1_/d2_/d3_`（`ndt_omp_impl.hpp:94`），由离群比例算出。求解用牛顿法 + More-Thuente 线搜索：

```latex
H\,\Delta p = -g,\qquad p \leftarrow p + \alpha\,\frac{\Delta p}{\|\Delta p\|},\quad \alpha \in [\epsilon/2,\ \text{step\_size}]
```

α 必须满足 Wolfe 条件（充分下降 + 曲率）：

```latex
\psi(\alpha) \le \psi(0) + \mu\,\alpha\,\psi'(0),\qquad |\psi'(\alpha)| \le \nu\,|\psi'(0)|
```

### 4.3 线搜索 bug：为什么走廊会被拉偏

`computeStepLengthMT` 里原本是 `interval_converged = (step_max - step_min) > 0`（PCL 旧版 bug，1.12 改成 `< 0`）。结果循环一次不跑，每步沿牛顿方向盲走、不检查得分升降。修复后在 `ndt_omp_impl.hpp:866`。

为什么走廊特别严重：走廊轴向曲率只有横向的 1/3\~1/6。初值偏 0.3 m 以上时 H 不定，牛顿方向本身就不是下降方向，没有线搜索就沿走廊走出 0.6 m。导出复算：初值得分 1.5\~1.8，NDT 结果 1.07\~1.47，激光最优 1.7\~2.0——优化器反而把分数走低了。

另外三处配套修复也要看懂：线搜索内循环后重算 Hessian、`trialValueSelectionMT` 的除零保护、`UpdateGlobalMap` 里漏设的 `setTransformationEpsilon(0.01)`。

### 4.4 融合：balance\_factor 的一阶滞后

`lidar_loc.cc` 里的融合就一行：`current_pose_esti = guess_from_lo * SE3::exp(ndt_residual.log() * balance)`，即：

```latex
T_{\text{out}} = T_{\text{guess}}\;\mathrm{Exp}\big(\beta\,\mathrm{Log}(T_{\text{guess}}^{-1}\,T_{\text{ndt}})\big),\qquad \beta = 0.1
```

这是一个离散一阶低通。定位间隔 Δt 时时间常数 τ ≈ Δt / β，行走时约 2 Hz → τ ≈ 5\~10 s，这就是「走路时偏 15 cm、停下回 0」的来源。glog 里 `loc using lo guess` 与 `confidence ... t:` 之差是原始残差，实际注入要再乘 0.1。

问题也在这里：每次只注入 10%，但持续的偏差会累积。系统性错误的 NDT 结果会慢慢把输出拉走，单帧门限发现不了。

### 4.5 你们加的防护

| 防护 | 判定 | 解决什么 | 局限 |
| --- | --- | --- | --- |
| 单帧跳变检查 | NDT 结果离 LIO 预测 > 0.2 m / 3° | 走廊轴向错配 | 初值偏差大时会挡住所有正确修正 |
| loc\_guard 一致性守护 | 60 s 或 5 m 窗口内输出与 LIO 相对运动差 > 0.2 m / 5° | 慢漂、老图双解 | 每窗口 < 0.2 m 的慢拉发现不了；冻结后不自动恢复 |
| 重力约束 | roll/pitch 用 LIO 重力 | 静止时 roll 被拉到 −7\~−9° | 依赖建图时 `gravity_align_init` |
| fast\_converge | 分数 ≥ 1.5 时用 0.5 融合 | 初始化慢收敛 | 初始化仍从原点开始（4.2） |

### 4.6 本阶段动手核对

- [ ] 用 `ndt_dump_dir` 导出一帧输入，在 Python 里按上式复算 NDT 得分，画沿走廊轴向的得分剖面。
- [ ] 开 `log_ndt_hessian`，确认走廊条件数 2.5\~6，理解「弱但不奇异」意味着什么。
- [ ] 把 `interval_converged` 改回 `> 0`，用 `--inject_ndt_bias` 注入 1 m 偏差，对比修复前后的收敛帧数（记录值：新版 18 / 10 帧，旧版 50 帧内不收敛）。
- [ ] 推导 β = 0.1、Δt = 0.5 s 时位姿偏差衰减到 1/e 需要多少帧。

## 阶段 5：2D 栅格地图 g2p5——从 3D 关键帧到 map.pgm

g2p5 只影响 2D 栅格（网页显示、Nav2 global 静态层、禁行区底图），不影响定位。你们在用地图 `1790676615248` 的 map.pgm 远处墙偏 0.3\~0.7 m、有多层墙，根因是扩容错位，10-08 已修但旧图不会自己变好。

### 5.1 数据流

1. `G2P5::PushKeyframe`（`src/core/g2p5/g2p5.cc:34`）接收 LIO 关键帧。前端线程增量画，回环后后端线程 `RenderBack` 从空图重绘。
2. `Convert3DTo2DScan`（第 273 行）：估计地面平面，把点按 360 个角度分桶，只保留离地 `min_th_floor 0.30` \~ `max_th_floor 1.0` m 的点当障碍。
3. `SetWhitePoints` 对每个角度射线：端点记 hit、路径记 miss（Bresenham，`g2p5_map.cc:157`）。
4. `UpdateCell`（`g2p5_map.cc:132`）写入子网格。地图是两级：16×16 格的子网格（每格 0.05 m，每块 0.8 m）。
5. `ToROS` 转 `OccupancyGrid`，存图时写 map.pgm。

### 5.2 公式

占据格的标准做法是 log-odds 累加（g2p5 的具体实现在 `g2p5_subgrid.cc` 里，建议对照它确认是计数还是 log-odds）：

```latex
l_t(m) = l_{t-1}(m) + \log\frac{p(m\mid z_t)}{1-p(m\mid z_t)} - l_0
```

扩容错位的公式是这次排查最值得复用的部分。旧代码按整块子网格（B = 0.8 m）搬数据，而新原点只对齐到 0.05 m：

```latex
\text{shift} = \Big|\frac{\Delta}{B} - \mathrm{round}\Big(\frac{\Delta}{B}\Big)\Big|\cdot B,\qquad B = 0.8\ \text{m},\ \ \text{shift} \le 0.4\ \text{m}
```

例：Δ = −1.80 → 0.20 m，Δ = −0.45 → 0.35 m，Δ = −6.40 → 0。包里 11 次扩容的预测与实测全部一致到 5 cm。修复是让新原点始终落在 0.8 m 格点上（`G2P5Map::Resize`，`g2p5_map.cc:54`）。

### 5.3 这次排查方法值得复用

- 先判断是不是刚体变换：整体拟合最优是转 −1.3°，但近处用这个变换反而变差 → 是几块内容各自错位，不是旋转。
- 从建图包抽出 165 条 `/map`，相邻两条互相配准，发现「每次重绘或扩容后整体平移一次」，和位姿、回环无关。
- 写公式预测错位，用实测验证，再写 gtest（`test/test_g2p5_map.cc`）锁住。

### 5.4 本阶段动手核对

- [ ] 读 `g2p5_subgrid.cc`，弄清楚 hit / miss 怎么更新一格，补全 5.2 的公式。
- [ ] 解释为什么 `min_th_floor 0.30` 会让 30 cm 以下的矮障碍不进地图，并和 Nav2 global 矮障碍问题（4.8）对照。
- [ ] 从 global.pcd 重新生成 map.pgm（保留坐标系），对比修复前后的墙体。

## Orin 30524 定位问题（10-24\~10-27）

结论：10-08 修好的机身点和线搜索问题在 Orin 上没有复发，但这台无 Thor 背包的 G1 暴露了四类新问题，只有孤儿进程这一类修好了；初始化和跳变锁死有了方案，LIO 丢航向和地图比例还没查清。

这台机器的两个特点放大了问题：负载常年 14\~20 / 8 核，原地转时身体绕右侧约 0.28 m 的点画圈、位移 13\~41 cm。定位输出、LIO、NDT 的关系见阶段 2 和阶段 4，详细记录在 CLAUDE.md 4.1、4.2、4.13\~4.15。

| 日期 | 阶段 | 现象 | 根因 | 解决 | 状态 |
| --- | --- | --- | --- | --- | --- |
| 10-27 | 4 NDT（初始化） | 机器人没动，两次重启都初始化到错位置：(0.61, 0.04, 0°)、(1.18, −0.38, 11°) | 真值离原点 2.4 m、差 78°，从原点做局部 NDT 只能爬到附近的局部最优；错解的 NDT 分 2.0\~2.5 比门限 1.8 还高 | 全图俯视 FFT 搜索（下文）；方案 A 独立包 `loc_global_init` 发 `/initialpose` | 本地联调通过，未部署 |
| 10-25 | 2 LIO + 4 NDT | 跑一趟后"需要重定位"，输出偏 1.2 m / 7° | LIO 航向丢 \~4°，回到原点附近（约束弱）NDT 收敛到错的局部最优，每帧要拉 0.5 m / 4°，被跳变门限拒 200 多次 | 门限拦下是对的，放大会更糟；要先查 LIO | 未解决 |
| 10-25 | 2 LIO | LIO 比机身 IMU 少转 \~8° | 发生在直走 + 小幅摆头时，不是大转向；不是每次都有 | 有含 livox 原始数据的包，待离线复现 | 根因未定 |
| 10-25 | 4 NDT | NDT 持续要 0.25\~0.45 m 的平移修正 | 疑似地图沿走廊被压短 6\~8%（LIO、腿式里程计都比 NDT 多算） | `scan_vs_map.py` 已拷到机器上，ssh 断开没跑成 | 未证实 |
| 10-24 | 4 NDT（守护） | 误差一旦超过 0.2 m 就永久拒绝 NDT，守护仍报 GOOD，最长卡 25 min | 单帧跳变门限只比较本帧修正量，初值偏了以后正确修正也被当成跳变 | JumpRelock：满足一致性条件时整帧采信 | 10-24 已部署，之后仍出现两次 |
| 10-24 | 2 LIO | 原地转时 LIO 航向丢 \~20°，run\_loc 丢帧 | 停服务清不掉容器里的子 launch，两套导航栈并存，负载 20 → 35，LIO 被抢占 | `service-stop` 自动清残留 | 已部署，停服务路径未单独验证 |
| 10-24 | 1 IMU 初始化 | 切图后满屏噪点、collision ahead | 切定位时机器人在挪步，重力对齐歪 \~8°，`gravity_constrain` 把倾角带进 TF，前方地面被抬高成障碍 | 用户说先不改代码；临时办法：站稳几秒再切 | 未修 |
| 10-24 | 4 NDT（重定位） | `/initialpose` 把准初值带到 1 m 外的错解，3 次落在同一处 | YawSearch 先用 5 m 体素粗匹配，粗匹配把候选移走了 | 试过"每个航向直接精匹配"，用户叫停，已还原 | 不用 |

### 跳变锁死与 JumpRelock

跳变门限在初值已经偏了的情况下会把自己锁死：JumpRelock 给它加了一个有条件的解除口，10-24 已部署，但它解决不了 NDT 本身收敛到错解的情况。

**为什么会锁死**。守护对每帧 NDT 结果和当前输出的差做检查：

```latex
\text{reject} \iff \lVert \Delta t \rVert > 0.2\,\text{m} \;\lor\; |\Delta\psi| > 3^\circ, \quad \Delta T = T_{\text{out}}^{-1} T_{\text{ndt}}
```

门限只看这一帧的修正量。一旦输出偏了 0.2 m 以上（开机 50 帧没收敛、快走、旧图），正确的修正每帧都超门限，全被拒，`balance` 注入为 0，输出只跟 LIO 走。守护这时仍报 GOOD。Orin 上 10-23 17:53 卡在 0.55 m 偏差 25 min，10-24 15:00 偏 0.5 m 一直锁到结束。

**JumpRelock 的解除条件**（`loc_guard.h`，配置 `loc_guard.relock_*`），全部满足才整帧采信 NDT 并重置守护 / PGO：

1. 连续 5 帧被拒，且地图系修正量一致（彼此相差 ±0.15 m / 2° 内）。
2. 这段时间 LIO **净位移** ≥0.5 m：原地转和静止不算，因为起点开阔区本来就有歧义。
3. NDT 分 ≥0.95 × 近 50 帧的中位数。
4. 修正量 ≤1 m / 10°。

采信后 5 帧内又被拒 3 帧，说明 NDT 在相对当前位姿往一个方向拉（09-29 走廊那种），就撤回并停用，直到人工重定位。连续被拒 15 帧或停用时 `need_reloc` = true，前端显示红色"需要重定位"。离线用 `tools/loc_debug/sim_relock.py` 复算 16 段 glog：两次锁死分别在 17:56:43、15:01:05 解除且验证通过，静止 / 原地转的歧义都不解除。gtest 23/23。

**部署后又出现的两次**（地图 1792839199393）：

| 时间 | 经过 | 被拒的修正 | 激光核对 |
| --- | --- | --- | --- |
| 10-25 16:22\~16:25 | 远端 x≈10 原地转一圈多，LIO 位置游走 \~2 m；回程一次转向后 NDT 航向残差 0.2° → 4°；relock 采信一次 0.49 m（方向对），停到原点附近后静止，不再满足净位移条件 | 0.5 m / 4°，拒 200 多次 | 输出 (−0.20, 0.99, 16.4°)，真值约 (0.24, −0.13, 23.5°)，差 1.2 m / 7° |
| 10-25 21:5x | 导航中 NEED RELOC，录了 `r050_1025_2154` + `_livox` | 平移 0.25\~0.45 m、航向 <2° | 跳变门限比较的是同一帧，不是时间错位 |

**为什么不能放大门限**。第一次 NDT 每帧稳定要拉去的 (−0.05, 1.46, 12.5°) 离真值 1.6 m / 11°，比当时的输出还远；那里的 NDT 分 2.06（正常 2.4\~2.5），激光核对在它附近最好的吻合只有 20% / 48%，真值处 47% / 80%。门限把它拦下是对的。根源在前面：LIO 航向丢了，初值偏 1 m 以上，而原点附近 x / y 剖面很平、约束弱，NDT 自己就收敛错了。

### LIO 侧的三个问题

LIO 是定位输出的主干（阶段 4.4：输出 = LIO 递推 + 10% 的 NDT 残差），LIO 一偏，NDT 初值就偏，上一节的锁死和错解都从这里开始。Orin 上查出三个问题，只有第一个修了。

**1. 孤儿导航栈抢 CPU（10-24，已修）**

- 现象：10:39 原点重启后，NDT 在原点开阔区沿 +x 滑了 1.2 m（x 方向无约束，激光核对曲线平）；原地转时 run\_loc 丢帧，LIO 航向丢 \~20°。
- 判断依据：同一时段 `point_filter` 正常 10 Hz，说明雷达数据没断，是 run\_loc 被 CPU 抢占；livox 队列只有 10 帧，处理不过来就丢。
- 根因：ROS 进程在 docker 容器的 cgroup 里，`systemctl stop` 够不着 launch\_manager 起的子 launch。09:18 的整套导航栈和新栈同名并存，负载 20 → 35。
- 解决：`stop_ros_processes.py` 加 `--only / --exclude / --dry-run`，`g1_docker.sh service-stop` 停服务时自动清残留。后来发现它会误杀语义服务的外壳进程，已改为放过。

**2. 直走 + 小幅摆头时丢航向 \~8°（10-25，根因未定）**

- 现象：16:15 那趟 LIO 比机身 IMU 少转 \~8°，发生在远端 x≈8\~10 m 直走并小幅摆头的 12 s（16:22:29\~41），不是那一圈多的大转向。NDT 跟着 LIO 一起偏、残差很小，所以守护看不出来。
- 不是每次都有：同图 13:39 那趟在同一区域来回 24 m、累计转 2637°，只差 2.3°。这次 LIO 也没丢帧，和第 1 个不是同一原因。
- 比较方法的坑：腿式里程计航向静止时也会跳 5\~16°，只能在静止段之间比；转动中比会被两路采样时刻差污染，出现 ±40° 的假跳变。
- 下一步：用 `r050_1025_2154_livox`（含 `/livox/lidar`、`/livox/imu`、`/odommodestate`）在开发机离线回放复现。录包必须带这三个话题，当天另一个包就是漏了 livox 没法用。

**3. 切定位时挪步，重力初始化歪 \~8°（10-24，先不修）**

- 现象：16:5x 走起来满屏噪点、collision ahead。
- 根因：切图后定位重启时 G1 在挪步，1.3 节的静止均值把加速度扰动当成了重力，初始姿态歪 \~8°（LIO z 随位移上涨，坡度 8.3°；平时 0.4\~2.4°）。`gravity_constrain` 又把这个倾角锁进定位输出和 TF，MID360 点云里前方地面被抬高（1.2 m 处高 0.15 m），超过障碍高度阈值。用 `scan_tilt.py` 逐帧拟合 map 系地面得 7.3°。
- 候选修法：IMU 确认静止才对齐重力；LIO 与 NDT 的倾角长期不一致时停用重力约束。用户说先不做。
- 临时办法：站稳几秒再切定位。
- 别误判：建图时 g2p5 报 "floor is not horizontal \~7°" 是雷达自身的安装俯仰，不是地图斜（两张图点云地面 ≤1.3°）。

**另外一个嫌疑：地图被压短（未证实）**。10-25 21:5x NEED RELOC 前后的静止段之间，NDT 测得位移 4.96 / 5.25 m，LIO 多 8.5% / 7.4%，腿式里程计多 4.5% / 6.6%，都是沿前进方向多算。两路独立里程计都比 NDT 长，怀疑地图沿走廊短了 6\~8%，这也能解释 NDT 持续要的平移修正。验证办法是 `scan_vs_map.py`：把原始点云按 NDT 位姿放进 `global.pcd`，看偏差是否随离原点距离线性增长。脚本已拷到 Orin `/opt/G1/scalechk_tmp/`，还没跑。

### 定位初始化：从原点爬坡会错，全图搜索能找到真值

10-27 机器人离原点 2.4 m、转了 78°，两次重启都初始化到错位置；全图俯视 FFT 搜索在开发机上几秒就找到了真值，用户选了不改 lightning-lm 的方案 A，当天已在开发机上与真 lightning 联调通过，还没部署。

**现在的初始化为什么会错**

| 环节 | 现在的做法 | 10-27 的后果 |
| --- | --- | --- |
| 初值 | `run_loc_online.cc:72` 写死 `SetInitPose(SE3())`，原点、航向 0° | 真值 base (2.23, 0.87, 78°) |
| 匹配 | 一次精 NDT（1 m 体素），是从初值往附近爬坡，收敛范围约一个体素、航向十几度 | 78° 远超收敛范围，只能爬到原点附近的局部最优 |
| 判对错 | NDT 分门限 1.8；上游 `Localize()` 不管分数一律返回成功 | 错解的分 2.0\~2.5，比门限还高 |
| 初始化后跟踪 | 快速收敛阶段每帧把 NDT 结果的 50% 加进输出 | NDT 在几个局部最优之间跳（0.5\~1.3 m），输出被带到 (1.18, −0.38, 11°) |

为什么错解的 NDT 分还高：阶段 4.2 的 NDT 分是所有点的高斯似然之和，地面点放在哪里都能对上，分数大半来自地面，再有几面墙偶然对齐就够了。去掉地面、只看墙体时差别很明显：错解 10 cm 内吻合 0.08，真值处 0.41。**NDT 分只能说明局部对得上，判断不了位置对不对。**

**之前试过、不采用的办法**

- 在原点附近铺候选（±1 m、±30°）做粗 NDT 再精 NDT：覆盖不到 2.4 m / 78°；而且跟 10-24 的 YawSearch 一样，5 m 体素的粗匹配会把候选移走，把准初值带到 1 m 外的错解。
- 只看"候选点附近有没有地图点"的全局搜索脚本：会被密集区骗，10-24 给出过 11 m 外吻合 0.99 的假解。

**全图俯视搜索怎么做**

1. 机器人静止时抓 10 帧点云（约 1 s），在 base\_link 系叠在一起，约 5 万点。
2. 地图和激光都只留离地 0.3\~2 m 的点（去地面）。站立时横滚 / 俯仰由重力定、高度由地面定，只需搜 x、y、航向。
3. 地图画成 0.1 m 一格的 2D 占据栅格 M，再膨胀 1 格（允许约 0.15 m 误差）。
4. 每 2° 一个航向（180 个），把激光点转过去画成小栅格 S\_θ，与地图做一次 FFT 互相关，一次得到整张图上每个平移的命中数：

```latex
C_\theta(u, v) = \sum_{i,j} S_\theta(i, j)\, M(i+u,\, j+v) = \mathcal{F}^{-1}\!\left[\, \overline{\mathcal{F}[S_\theta]} \cdot \mathcal{F}[M] \,\right](u, v)
```

5. 取命中率 C/N 最高的 (u, v, θ)，要求它明显高于第二名（10-27：0.57 vs 0.44）；再用 3D 栅格在 ±0.3 m、±6° 内细化，并画 x / y / 航向剖面确认是单峰。

关键在于两点：不需要初值；每个位姿只打分不移动，不做梯度下降，所以不会被局部最优带走。长走廊等对称场景会有多峰，第一名和第二名差距不够就不接受、提示人工重定位。现场和建图时有变化时，真值处吻合会低于正常的 0.8（10-27 只有 0.41），但峰值仍然清晰。

**两个落地方案**

|  | 方案 A：独立包（已选，本地联调通过） | 方案 B：改 lightning-lm |
| --- | --- | --- |
| 做法 | `src/test/loc_global_init`（已有 `bev_search.py`、`pcd_io.py`）：订阅雷达点云 + TF，静止时叠 10 帧 → 读 `global.pcd` 全图搜索 → 通过就发 `/initialpose`，不通过就不发并提示人工重定位 | `run_loc_online.cc:72` 和 `lidar_loc.cc` 初始化分支改成：先全图搜索，再精 NDT，检查分差，搜不到就不初始化 |
| 触发 | 开机、定位进程重启、`need_reloc` 时 | 每次初始化 |
| 好处 | 不碰 lightning-lm，出问题停掉这个节点就回到现状；符合"测试功能单独成包" | 从一开始就不会错 |
| 代价 | lightning 仍会先从原点错初始化几秒再被纠正，这段时间不能发导航目标；`/initialpose` 还会再做 ±15° YawSearch，可把 `init_yaw_search_deg` 设 0（会影响前端手动重定位）；要改 `robot_bringup` 的 launch 拉起它 | 改 C++ 核心流程，要重编 lightning，Orin 上编译和回退都麻烦 |

**方案 A 的实现（`src/test/loc_global_init`，10-27）**

实际实现比上面的离线脚本多了三处：粗搜变粗、候选做非极大抑制、精搜改用 3D。

1. 雷达点按 IMU 重力摆平，地图按 `gravity_up.txt` 摆平；两边各自估地面，只留离地 0.3\~2.0 m 的点。
2. 粗搜：俯视 0.2 m 栅格，航向每 3°，FFT 互相关。
3. 每个航向取局部极大，跨航向做非极大抑制（0.75 m / 10°），留 8 个候选。
4. 精搜：0.1 m 3D 体素（离地高度，膨胀 1 格）上对每个候选做 ±0.3 m / ±4° 网格搜索，再细化一轮。**必须 3D**：俯视 2D 精分在 10-27 数据上错解 0.43 / 真值 0.59，分不开；3D 是 0.17 / 0.60。
5. 判定：最高精分 ≥ `min_score` 0.35，且第二名（离第一名 > 0.75 m 或航向差 > 10°）≤ 0.85 × 第一名，否则拒绝，交给人工重定位。

节点行为（`node.py`）：

- 启动后订阅 `/livox/lidar` + `/livox/imu`，等到 10 帧（\~1 s）期间角速度 ≤ 0.15 rad/s 就叠加搜索，然后**立即取消订阅**：rclpy 反序列化 CustomMsg 很吃 CPU 且占 GIL，常订阅时搜索从 3 s 变成 19 s。
- 结果换成 base\_link 平面位姿后和 lightning 当前输出比：差 ≤ 0.3 m / 5° 就不动（`ok_already`）；否则发 `/initialpose`，等输出进 0.3 m / 5° 并稳住 1 s（`relocalized`），超时最多重试 2 次；核对期间机器人在动就等静止后重采。
- `dry_run:=true` 只算不发；状态发在 `/loc_global_init/status`；`/loc_global_init/trigger` 服务可以重跑。

验证：

| 数据 | 结果 |
| --- | --- |
| 单测（合成房间） | 任意位姿无初值找回 < 0.1 m / 2°；中心对称房间和别的房间的扫描都拒绝 |
| 10-27 Orin 现场数据 | 找回 (2.18, 0.87, 78°)，激光真值 (2.23, 0.87, 78°)；第二名 0.72× |
| 0930b 包，9 个静止时刻 | 全部接受，精分 0.90\~0.96，单次 \~3 s（x86）；与已知的定位偏差结论一致 |
| 本地真 lightning 联调，+700 s（真值离原点 4.7 m） | lightning 原点初始化错 4.5 m；本节点发 `/initialpose`，1.5 s 后 `relocalized`，之后 70 s 稳在 ±5 mm |
| 联调，+672 s（错 5.3 m / 52°） | 2.1 s 后 `relocalized`，误差 0.03 m / 0.2° |
| 联调，+675.5 s（发布后马上起步） | 先判在动、等静止后重采，判 `ok_already`（0.02 m） |
| 联调，+10 s（lightning 本来就对） | `ok_already`，不发 |

状态与待做：**未部署**；Orin 上耗时没测（x86 3.5 s）。从启动到纠正约 13 s（采集 \~8 s 含等数据、搜索 \~4 s），这段时间不能导航，而 Nav2 不知道。还没接 `need_reloc` 自动触发、前端和 `robot_bringup` 的 launch。lightning 收到 `/initialpose` 后自己的 ±15° 航向搜索会带偏 \~0.1 m，目前靠跟踪纠正。顺带一提：Orin 负载高时原来的 `loc_check.py` 120 s 跑不完、被杀时也没输出，核对定位要在机器上只抓点云和 TF、拷回开发机算。

## 按实际问题倒推：每个坑对应哪个知识点

你们在 CLAUDE.md 第 3 章记录的 lightning 相关问题挑出 12 个。按数据流归类后，绝大多数都落在「输入数据是否干净」和「优化器是否真的在下降」两类。

| 现象 | 数据流位置 | 根因 | 涉及的知识点 |
| --- | --- | --- | --- |
| 静止时位姿匀速漂到 z≈1158 m（3.1.1） | 预处理 | Z 下限 1.1，每帧只剩 20 点 | 传感器坐标系、点数监控 |
| IMU 外参符号不自洽（3.1.2） | 预处理 / LIO | `extrinsic_T` 含义理解错 | 外参的方向约定 T\_IL vs T\_LI |
| 快转时多层墙（3.1.3） | 去畸变 | IMU 断档 0.1\~0.3 s | IMU 积分、DDS 队列、实时性 |
| LIO 恒滞后 0.35 s（3.2.4） | 时间同步 | `SyncPackages` 积压不消 | 测量同步、队列设计 |
| 走廊少算 4%（3.2.9） | LIO 观测 | 机身点进入点到面残差 | 静止观测对状态估计的偏置 |
| 回环修正跳动、房间抬高 1 m（3.1.4） | 后端 | 单帧稀疏 + 6DoF 假倾斜 | 位姿图、可观性、鲁棒核 |
| 静止时 roll 被拉到 −7\~−9°（3.2.1） | NDT | 遮挡多，tilt 退化 | NDT Hessian 退化、重力约束 |
| 每帧定位反而漂 7.6 m（3.2.3） | NDT 融合 | 高频融合放大系统滞后 | 一阶低通、偏差累积 |
| 导航时沿走廊拉偏 1.9 m（3.2.6 / 3.2.8 / 3.2.9） | NDT 优化 | 机身点 + 线搜索关闭 | 牛顿法、Wolfe 条件、非凸优化 |
| 非原点重启定位偏 4 m（3.2.7） | NDT 初始化 | 从原点初始化、不看分数 | 全局定位、多假设 |
| 2D 栅格多层墙（3.1.7） | g2p5 | 扩容只对齐到 0.05 m | 数组平移、离散化误差 |
| 定位跳变（3.2.2） | 传输 | 组播 DDS 限 10 MB/s | DDS / 网络配置 |

### 通用的调试方法（从这些坑里提炼）

1. **先录包再调**：`record_nav_bag.sh --loc`，可直接给 `run_loc_offline` 回放。09-21 没录包，很多结论无法复验。
2. **只信激光对地图核对**：NDT 分数不是真值（3.2.6 里分数 1.96 但偏 1.9 m）。用 `loc_check.py`、`stop_fit.py`。
3. **拆分责任**：比较输出 / 纯 LIO / 腿式里程计三路（`walk_attrib.py`），判断是 NDT 错还是 LIO 错。
4. **判断是「目标函数错」还是「优化器错」**：导出 NDT 输入，在初值、结果、真值三处重算得分。结果分低于初值 = 优化器问题；真值分不是最高 = 目标函数问题。
5. **写公式预测，用数据验证，用单测锁住**：g2p5 扩容错位就是这样定位的。
6. **对照上游确认是不是自己改坏的**（CLAUDE.md 6.2）。

## 阅读顺序与参考资料

建议 6 周，按数据流从上游往下游读，每周都用你们自己的包做一次离线验证。顺序依据是：上游数据不干净，下游所有分析都会被污染。

| 周 | 内容 | 对照代码 | 验收产出 |
| --- | --- | --- | --- |
| 1 | 数据流总览 + 坐标系 / TF + 预处理 | `pointcloud_preprocess.cc`、`run_loc_online.cc`、`ros_io.cc` | 画出你们的 TF 树；统计修复前后的机身点占比 |
| 2 | 李群 SO(3) / SE(3) + IMU 积分 + 去畸变 | `nav_state.h`、`imu_processing.hpp` | 手推去畸变公式；解释 `get abnormal dt` |
| 3 | IESKF + 点到面 + iVox | `eskf.cc`、`laser_mapping.cc` | 推出雅可比并和代码对上；走廊帧 HᵀH 特征值 |
| 4 | NDT + 牛顿法 + More-Thuente | `lidar_loc.cc`、`ndt_omp_impl.hpp` | Python 复算 NDT 得分剖面；复现线搜索 bug |
| 5 | 定位融合 + 守护 + 初始化 | `localization.cpp`、`loc_guard.cc`、`pose_graph/` | 设计 4.2（非原点重启）的防呆方案 |
| 6 | 回环 + 位姿图 + g2p5 | `loop_closing.cc`、`miao/`、`g2p5_map.cc` | 用新代码实机建一次图，验证单层墙 |

每周的方法一致：先读公式，再在代码里找到每一项，最后改一个参数或注入一个偏差，用 `run_loc_offline` 回放看结果是否符合预期。

### 参考资料

以下书目凭记忆列出，没有联网核对版本和链接。

- 高翔等《自动驾驶与机器人中的 SLAM 技术》：Lightning-LM 的 ESKF、NDT、回环写法与这本书一脉相承，第 1\~4 周的主教材。
- 高翔《视觉 SLAM 十四讲》：李群、非线性优化、位姿图（第 2、6 周）。
- Solà，Quaternion kinematics for the error-state Kalman filter：误差状态卡尔曼的推导参考（第 2\~3 周）。
- Xu 等，FAST-LIO / FAST-LIO2 论文；白等，Faster-LIO 论文（iVox）（第 3 周）。
- Magnusson，The Three-Dimensional Normal-Distributions Transform（2009 博士论文）：NDT 得分、梯度、Hessian（第 4 周）。
- Moré & Thuente，Line search algorithms with guaranteed sufficient decrease（1994）：线搜索原文（第 4 周）。
- Nocedal & Wright，Numerical Optimization 第 3 章：Wolfe 条件和牛顿法在 Hessian 不定时的问题（第 4 周）。
- Thrun《Probabilistic Robotics》第 9 章：占据栅格（第 6 周）。
- 仓库内：`lightning_ws/CLAUDE.md` 第 3、5、6.2 章是你们自己的一手调试记录，比任何教材都贴近实际。
