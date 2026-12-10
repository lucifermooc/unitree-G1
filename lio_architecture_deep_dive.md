# LIO 经典 SLAM 四层架构深度解析：FAST-LIO2 与 Lightning-LM（算法闭环 × 源码 × 真机排障）

> **阅读前先区分两种视角**：
> - **数据流 / 线程视图**（如 `DATA_FLOW.md`）：回答的是软件工程问题——“消息进哪个队列、开几个线程、回调怎么发 TF”；
> - **本文采用经典 SLAM 四层架构视图**：回答的是**算法与系统架构本质问题**——**① 传感器读取与预处理 ② 前端里程计/状态估计（残差从哪来、滤波器怎么闭环）③ 后端优化与回环/全局融合（目标函数与因子边是什么）④ 建图与地图表示（维护哪几张地图、如何反向闭环支撑前端和后端）**。
>
> 把 **FAST-LIO2**、**LIO-SAM** 和 **Lightning-LM（建图 + 定位）** 全部放进同一套四层 SLAM 架构坐标系里，很多原本零散甚至互相打架的知识点会瞬间连成一张网。

---

## 目录

- [总览：用经典 SLAM 四层架构一把看穿 FAST-LIO2、LIO-SAM 与 Lightning-LM](#总览用经典-slam-四层架构一把看穿-fast-lio2lio-sam-与-lightning-lm)
- [第一层：传感器读取与预处理（Sensor Input & Preprocessing）](#第一层传感器读取与预处理sensor-input--preprocessing)
- [第二层：前端里程计 / 状态估计（Frontend: 紧耦合 IESKF 残差与迭代闭环）](#第二层前端里程计--状态估计frontend-紧耦合-ieskf-残差与迭代闭环)
- [第三层：后端优化与回环 / 全局融合（Backend: Optimization & Loop Closing）](#第三层后端优化与回环--全局融合backend-optimization--loop-closing)
- [第四层：建图与地图表示（Mapping & Map Representation）](#第四层建图与地图表示mapping--map-representation)
- [架构贯通实战：如何从四层架构反推真机故障 & 拆解复杂落地场景](#架构贯通实战如何从四层架构反推真机故障--拆解复杂落地场景)

---

## 总览：用经典 SLAM 四层架构一把看穿 FAST-LIO2、LIO-SAM 与 Lightning-LM

任何一套完整的 SLAM 系统，本质上都围绕以下 **四个架构层面** 展开：
1. **传感器读取与预处理层**：把原始硬件数据清洗、对齐成算法可消费的输入；
2. **前端里程计 / 状态估计层**：利用短时观测估算连续位姿，解决**局部高频精度**（但必然随距离累积漂移）；
3. **后端优化与回环 / 全局融合层**：通过回环检测或先验地图/外部绝对观测构建全局约束并优化，解决**消除累积漂移与全局一致性**；
4. **建图与地图表示层**：以高效数据结构维护局部/全局/导航地图，并**反向闭环喂给前端算残差、喂给后端做全局配准**。

### 图 1：经典 SLAM 四层架构横向解剖（FAST-LIO2 vs LIO-SAM vs Lightning-LM）

![经典 SLAM 四层架构横向解剖](docs/images/fig3_slam_4layer_compare.png)

### 先纠偏一个最高频的架构误解：FAST-LIO2 到底“合并”了什么？
- **❌ 错误理解**：“FAST-LIO2 用 IEKF 合并了 SLAM 的前端 + 后端”。
- **✅ 架构真相**：看上图第三行——**原生 FAST-LIO2 根本没有第三层（无回环检测、无全局位姿图优化后端）**，它不修改历史轨迹，只是一个**纯前端紧耦合里程计**。
- 它真正合并/省去的是 **传统 LOAM 前端内部的“两级拆分”**（先提特征做 `Scan-to-Scan` 粗里程计，再做 `Scan-to-Map` 精配准）——直接拿去畸变后的原始点云与第四层的局部地图做**一步紧耦合 `Scan-to-Map` 状态估计**。

### 图 2：Lightning-LM 经典 SLAM 四层架构全景图（算法模块与数学闭环）

![Lightning-LM 经典 SLAM 四层架构全景图](docs/images/fig2_lightning_lm_slam_arch.png)

---

## 第一层：传感器读取与预处理（Sensor Input & Preprocessing）

> **这一层的架构使命**：确保送进第二层前端的每一帧点云“**时间对齐、无车身脏点、带单点时间戳**”，否则后面算法再高级也会被脏数据带偏。

### 1.1 输入与核心动作（本地源码：[pointcloud_preprocess.cc](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/pointcloud_preprocess.cc#L40-L95)）
1. **多传感器接入**：
   - **IMU（200 Hz）**：角速度 $\omega$、比力加速度 $a$（注意 Mid-360 内置 IMU 单位常为 `g`，需自适应乘 `9.81` 换算为 $\text{m/s}^2$）；
   - **3D LiDAR（10 Hz）**：Livox `CustomMsg`（保留每个激光点相对帧头的纳秒级 `offset_time`，转 ms 存 `point.time`，这是第二层去畸变的必要条件）；
   - **辅助/外部输入（定位模式）**：腿式/轮式 `/odom`（给第三层 `LocGuard` 仲裁投票）、`/initialpose`（给开机全局重定位 `loc_global_init`）；同时前端 `ESKF::ObsType` 原生预留了 `WHEEL_SPEED`、`GPS` 等紧耦合观测接口。
2. **三项点云清洗**：
   - **盲区距离过滤**：$x^2 + y^2 + z^2 > \text{blind}^2$，过滤打在机器人机身/支架上的近距点；
   - **高度 ROI 裁剪**：在雷达系下按 `[height_min, height_max]` 截取有效点云（注意雷达倒装/安装高度导致地面为负值，`height_min` 必须为负，如 `-2.0`）；
   - **抽点降采样与相邻点去重**：按 `point_filter_num` 抽稀降低后续近邻检索算力。
3. **时间同步器（`SyncPackages`）**：保证当前帧点云时间区间 $[t_{\text{beg}}, t_{\text{end}}]$ 被 IMU 队列完全覆盖，再把打包好的 `MeasureGroup` 送入第二层。

### 1.2 这一层出问题长什么样？（真机实证）
- **盲区过滤失效（`pointcloud_preprocess.cc` `||`/`&&` 少括号）**：每帧约 **40% 的机身静止点**（≤0.25 m）混入点云 → 在第二层让 LIO 单趟少算 **4%** 里程，在第三层把 NDT 目标函数拉歪，成为导航沿走廊拉偏 **1.9 m** 的头号元凶（补括号 + `blind: 0.4` + 去重改比 `msg->points[i-1]` 后根治）。
- **Z 下限填成正数 `1.1`**：每帧 20000 点被裁到只剩 20 点，前端退化成纯 IMU 推算，静止时位姿漂到 $z \approx 1158\text{ m}$。
- **底层遗留隐患**：`std::vector<uint> index(plsize - 1)` 未判 `plsize <= 1`，雷达偶发空帧会无符号下溢触发 `std::bad_alloc`；另 `SyncPackages` 曾因积压不补跑导致恒滞后 0.35 s（G1 已修）。

---

## 第二层：前端里程计 / 状态估计（Frontend: 紧耦合 IESKF 残差与迭代闭环）

> **这一层的架构使命**：把高频 IMU 运动学预测与 10 Hz 激光几何观测紧耦合在一起，输出**局部高精度、无运动畸变**的位姿估计（`LO`），并把收敛后的点云写回第四层局部地图。

### 图 3：FAST-LIO2 核心前端架构（单帧紧耦合 IESKF + `ikd-Tree` 闭环）

![FAST-LIO2 核心架构](docs/images/fig1_fastlio2_architecture.jpg)

Lightning-LM 的前端（`LaserMapping`）与上图 FAST-LIO2 的**核心算法闭环完全同源**，只是在“状态维度、局部地图结构、加速与退化保护”上做了四大工程改造。下面按**单帧内部 5 个严格因果步骤**讲透：

### 2.1 Step 1 & 2：IMU 前向传播（预测）→ 反向传播（去畸变）
- **源码**：[imu_processing.hpp](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/imu_processing.hpp#L189-L320)
- **因果铁律（顺序绝不能颠倒）**：
  1. **先做 IMU 前向传播（Forward Propagation）**：开机静止对齐初始重力与陀螺零偏 $b_g$ 后，遍历 $[t_{k-1}, t_k]$ 内每条 IMU，中值积分递推名义状态与误差协方差 $P$ 到激光帧尾 $t_{\text{end}}$，得到预测先验 $\hat{x}_{k|k-1}$，并把每个 IMU 时刻的状态快照记入轨迹表 `imu_pose_`；
  2. **再做点云反向传播去畸变（Backward Undistortion）**：有了 `imu_pose_` 轨迹表，才能倒序遍历按 `offset_time` 排好序的激光点，插值出每个点发射时刻 $t_i$ 的位姿，将整帧点云统一反投影到**帧尾时刻 $t_{\text{end}}$** 的雷达系：
     $$p_i^{L_e} = T_{IL}^{-1} \cdot T_{WI}(t_{\text{end}})^{-1} \cdot T_{WI}(t_i) \cdot T_{IL} \cdot p_i^{L_i}$$
  - **为什么投影到帧尾？** 让紧随其后的观测更新直接修正当前最新时刻 $t_{\text{end}}$ 的状态，消除 100 ms 扫描周期带来的固有更新延迟。

### 2.2 Step 3：ESKF 观测残差到底是怎么来的？（`ObsModel` 核心机制）
- **源码**：[laser_mapping.cc:639-768](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L639-L768)
- 很多人讲 ESKF 时只背公式，却答不出“激光观测的残差 $r$ 和雅可比 $H$ 从哪来”。看图 2 第二层的红色核心框，整个过程只有 4 步：
  1. **投射到世界系**：用当前第 $\kappa$ 次迭代估计的位姿 $(R, t)$，把去畸变点 $p_L$ 变换到世界系：
     $$p_W = R (R_{IL} p_L + t_{IL}) + t = R p_I + t$$
  2. **向第四层局部地图要近邻**：用 $p_W$ 去第四层的 **`iVox`**（FAST-LIO2 为 `ikd-Tree`）检索距离最近的 **5 个地图点**，做最小二乘局部平面拟合 $n_i^\top p + d_i = 0$（检验 5 点到该平面的距离均 $< 0.1\text{ m}$，否则视为非平面点丢弃）；
  3. **构造点到面残差**：理想情况下当前点应恰好落在地图平面上（距离为 0），因此**点到拟合平面的有符号距离就是观测残差**：
     $$r_i = n_i^\top (R p_I + t) + d_i$$
  4. **计算雅可比并累加信息矩阵**：点面残差只依赖 6 自由度位姿误差 $(\delta p, \delta \theta)$，对速度和零偏偏导全为 0，单点 $1\times 6$ 雅可比为：
     $$J_i = \begin{bmatrix} \frac{\partial r_i}{\partial \delta p} & \frac{\partial r_i}{\partial \delta \theta} \end{bmatrix} = \begin{bmatrix} n_i^\top & \big([p_I]_\times R^\top n_i\big)^\top \end{bmatrix}$$
     所有有效点并行累加成一个极小的 **$6\times 6$ 信息矩阵 $H^\top H = \sum J_i^\top J_i$** 和 **$6\times 1$ 信息向量 $H^\top r = \sum J_i^\top (-r_i)$**，交回 ESKF 求解。

### 2.3 Step 4：IESKF 流形迭代更新、Woodbury 降维与退化投影
- **源码**：[eskf.cc:105-295](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L105-L295)、[nav_state.h:102-126](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L102-L126)

1. **为什么叫 ESKF（误差状态）+ IESKF（迭代）？**
   - **ESKF**：把状态拆成 **流形上的名义状态 $x$** + **切空间 0 附近的小量误差状态 $\delta x$**，避免欧拉角万向锁和四元数单位模长破坏，线性化精度高；
   - **IESKF**：在单帧观测更新内部做 **迭代高斯-牛顿重线性化**（等价于以预测为先验、点面残差为观测的 MAP 优化）——每次算完增量注入后，只要未收敛就**回到 Step 3 用新位姿重新投点、重新找近邻平面、重新算残差**（图 2 红色回环箭头），通常迭代 3–5 次收敛。
2. **$SO(3)$ 流形广义加减（必懂）**：
   - 广义加（注入更新）：$R \boxplus \delta\theta = R \cdot \text{Exp}(\delta\theta)$（代码：`rot_ * SO3::exp(dx)`）
   - 广义减（切空间误差）：$R_2 \boxminus R_1 = \text{Log}(R_1^\top R_2)$（代码：`(other.rot_.inverse() * rot_).log()`）
3. **Woodbury 恒等式降维（毫秒级关键）**：
   标准增益 $K = P H^\top (H P H^\top + R)^{-1}$ 需对 $m\times m$（数千点云维）求逆；转为信息形式后：
   $$P_{\text{info}} = \left(\frac{P}{R_{\text{lidar}}}\right)^{-1} + H^\top H, \qquad \delta x = P_{\text{info}}^{-1} H^\top r + \big(P_{\text{info}}^{-1} H^\top H - I\big)(\hat{x}_k^\kappa \boxminus \hat{x}_{k|k-1})$$
   求逆矩阵维度直接压成常数级 **$n\times n$（12×12 或 24×24）**！
4. **Lightning-LM 在更新步独有的四大工程加固**：
   - **12D 状态精简（去 `MTK` 宏）**：对比 FAST-LIO2 **24D**（$S^2$ 重力 23D：`R, p, v, bg, ba, g, R_IL, t_IL`）和 Faster-LIO **18D**（无外参），本地 [nav_state.h:19-28](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L19-L28) 裁剪为 **12D `[pos, rot, vel, bg]`**——删去低速平面下弱可观的 `ba`、初始化后固定 `grav_ = (0,0,-9.81)`、`oplus()` 中注释了 `vel_ += acc * dt` 防短时发散（代价：极度依赖静止初始化，挪步开机重力会歪 ~8°）；
   - **6D 特征值退化零空间投影**（[eskf.cc:199-225](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L199-L225)）：对 $6\times 6$ `HTH` 特征分解，将特征值 $\le 10^{-3}\lambda_{\max}$ 的退化方向投影清零（长走廊轴向回退信任 IMU 先验，并膨胀协方差）；
   - **Anderson Acceleration（安德森加速）**：把 IESKF 视作不动点迭代，利用历史残差组合加速收敛，残差反弹超 1% 自动回退；
   - **单步跳变硬门控**：单次更新平移 $> 0.5\text{ m}$ 或旋转 $> 5^\circ$ 直接拒绝整帧更新回退 `start_x`。
5. **`Q`、`R` 调参物理铁律**：`Q` 管预测模型（IMU）噪声、`R` 管外部观测（激光/RTK）噪声；`P` 和 `K` 是内部递推量绝不手调。**外部观测跳变 → 调大 `R`；输出波形震荡 → 调大 `R` 或调小 `Q`**。

### 2.4 Step 5：前端输出与双滤波器机制（`kf_` vs `kf_imu_`）
- **收敛收尾**：一次性更新后验协方差 $P_k = (I - KH)P_{k|k-1}$，产出 10 Hz 局部里程计 `LO`（`odom` 系），判定关键帧并把当前帧写入第四层 `iVox`；
- **为什么低频 10 Hz 雷达能输出 100–200 Hz 零延迟位姿？** 前端内部同时维护了主滤波器 `kf_`（10 Hz 激光更新）和从滤波器 `kf_imu_`（200 Hz 纯 IMU 预测产生 `DR`）；每当 `kf_` 经激光更新完，立刻执行 **`kf_imu_ = kf_` 重置清零漂移 + 重放 `imu_buffer_` 追平到当前时刻**（[laser_mapping.cc:319-337](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L319-L337)）。

---

## 第三层：后端优化与回环 / 全局融合（Backend: Optimization & Loop Closing）

> **这一层的架构使命**：前端只看局部，走远了必然漂移；后端负责引入**全局约束**（建图时靠回环、定位时靠先验地图），用图优化彻底消除累积漂移。

Lightning-LM 的架构清晰之处在于：**前端建图和定位完全共用，但第三层后端明确拆成两条独立分支**（见图 2 紫色大框），且底层统一采用自研类 g2o 稀疏图优化库 **`miao`**（⚠️ **不是重写 Ceres**）。

### 3.1 分支 A：建图模式后端（`SlamSystem` = 回环检测 + 全局位姿图）
- **源码**：[loop_closing.cc:28-250](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/loop_closing/loop_closing.cc#L28-L250)
1. **回环检测（Loop Closing）**：
   - 每 20 帧检索历史关键帧（空间距离 `< 20 m` 且 ID 间隔 `≥ 50`）；
   - 用候选帧前后各 **20 个关键帧** 拼局部子图（`src_submap_range: 20`），依次跑 `10 m → 5 m → 2 m → 1 m` 多分辨率 NDT 配准；
   - 室内平地开启 **`loop_4dof: true`**：闭环约束只采用 NDT 的 `x, y, yaw`，保持 LIO 重力约束的 `roll, pitch, z`（防止闭环把楼层拉斜、墙体分层）。
2. **回环校正（`miao` 全局位姿图优化）**：
   - **图结构**：节点 = 全图历史关键帧位姿 $X = \{T_1, \dots, T_n\}$；边 = 相邻关键帧 LIO 里程计二元边 + 回环相对位姿二元边；
   - **求解与抗误闭环**：使用 `miao` 的 Levenberg-Marquardt 求解器，为回环边挂载 **Cauchy 鲁棒核** 压低误闭环梯度权重；
   - **闭环联动**：优化完所有历史关键帧位姿后，立刻触发回调通知第四层**重绘 `g2p5` 2D 栅格图**，并在存盘时导出全局一致的 3D 点云与 `TiledMap`。

### 3.2 分支 B：定位模式后端（`LidarLoc` 全局配准 + `LocGuard` 仲裁 + `PGO` 滑窗图优化）
- **源码**：[lidar_loc.cc:579-875](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L579-L875)、[pgo_impl.cc:79-495](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/pose_graph/pgo_impl.cc#L79-L495)、[pgo.cc:28-177](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/pose_graph/pgo.cc#L28-L177)

1. **全局地图配准（`LidarLoc`）**：
   - **初值递推解耦**：绝不直接拿 LIO 绝对位姿，而是只取 LIO 帧间无累计漂移的相对增量叠在上一帧全局锚点上：$T_{\text{guess}} = T_{\text{last\_abs}} \cdot (T_{\text{lo}, k-1}^{-1} T_{\text{lo}, k})$；
   - **1.0 m NDT 配准**：以第四层 `TiledMap` 提供的体素高斯分布为目标，最大化点云似然（采用牛顿法 + More-Thuente 线搜索；G1 实机上 `pclomp` 原版线搜索条件写反为 `> 0` 导致线搜索一次不跑，修回 `< 0` + 重算 Hessian + `a_t==a_l` NaN 保护 + `eps=0.01` 后彻底根治走廊拉偏）；
   - **流形低通与数学代价**：`LidarLoc` 按 $T_{\text{est}} = T_{\text{guess}} \cdot \exp(0.1 \cdot \log(T_{\text{guess}}^{-1} T_{\text{ndt}}))$ 做 0.1 混合，把高频方差压至 $1/19$，但也引入 $9d$ 稳态滞后并把原版 `CheckLidarOdomValid` 灵敏度削弱到 $1/10$（因此外挂了独立守护）。
2. **三源一致性守护与自动解套（G1 核心加固）**：
   - **为什么不能用前端 ESKF 的 $P$ 矩阵或 NDT 标量分判全局对错？** ESKF 的 $P$ 活在局部 `odom` 系，漂了 5 m 协方差依然可以很小；NDT 分数受地面点主导，离真值 2.4 m / 78° 的错解分也能高达 2.0–2.5。
   - **`LocGuard`**：在 **60 s / 5 m** 滑窗内对比“输出相对运动”与“LIO 相对运动”，超 `0.2 m / 5°` 引入 `/odom` 连续 **5 帧** 投票，判 `NDT_SUSPECT` 立即冻结地图修正并回退窗口误差；
   - **`JumpRelock`**：单帧跳变超 `0.2 m / 3°` 拒收；若连续 5 帧被拒且地图系修正一致、期间 LIO **净位移 ≥ 0.5 m**、分值达标，则自动整帧采信解套并重置 PGO；若解套后 5 帧内又被拒 3 帧则自动撤回并报 `need_reloc`。
3. **滑窗位姿图融合与高频输出（`PGO`）**：
   - **目标函数**（滑窗内关键帧 $X = \{T_1, \dots, T_M\}$）：
     $$\min_{X} \sum_{i} \rho_{\text{Huber}}\!\left(\|\log(T_{\text{loc}, i}^{-1} T_i)\|_{\Omega_{\text{loc}}}^2\right) + \sum_{(i,j)} \rho_{\text{Cauchy}}\!\left(\|\log(\Delta T_{\text{lo}, ij}^{-1} T_i^{-1} T_j)\|_{\Omega_{\text{lo}}}^2\right) + \sum_{p} \|\log(T_{\text{prior}, p}^{-1} T_p)\|_{\Omega_p}^2$$
   - 优化结果刷新全局基准锚点 `impl_->result_`，随后高频回调层用第二层 `DR` 增量外推 $\hat{T}_{\text{map}}(t_{\text{now}}) = T_{\text{PGO}}(t_{\text{base}}) \cdot (T_{\text{DR}}(t_{\text{base}})^{-1} T_{\text{DR}}(t_{\text{now}}))$，经 `PoseSmoother(0.01)` 输出 100–200 Hz `map → base_link` TF。
4. **独立开机全局重定位（`loc_global_init`）**：
   - 弥补上游 `run_loc_online` 写死原点 `SE3()` 初始化且 `Localize()` 恒返回 `true` 的短板：静止叠 10 帧去地面（`0.3~2.0 m`）→ **2D BEV-FFT 全图互相关粗搜**（摆脱 Scan Context 对历史关键帧平移的依赖）→ **0.1 m 3D 占据体素精搜** + **`second <= 0.85 × best` 次优比值门控**（防对称走廊多峰误判）→ 发 `/initialpose` 并复验收敛（Orin 耗时 11–14 s）。

---

## 第四层：建图与地图表示（Mapping & Map Representation）

> **这一层的架构使命**：地图不是“最后存盘的副产物”，而是**SLAM 闭环中同时反哺第二层前端和第三层后端的核心基础设施**。

Lightning-LM 在架构上维护了 **三张各司其职的地图**（见图 2 右侧青蓝色大框）：

| 地图类型 | 数据结构与核心机制 | 服务对象（反馈去向） | 关键源码与工程细节 |
| :--- | :--- | :--- | :--- |
| **1. 局部在线地图（`iVox`）** | 稀疏体素哈希表 `unordered_map` + **LRU 双向链表淘汰**（替代 FAST-LIO2 的 `ikd-Tree` 动态平衡树 + Box Delete） | **反向反馈给第二层前端 `ObsModel`**，提供最近 5 点拟合平面以计算 ESKF 点面残差 | [ivox3d.h](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/ivox3d/ivox3d.h#L37-L100)：`NEARBY18` 检索，天然支持 C++17 无锁并行，比 `ikd-Tree` 快 **2–5 倍** |
| **2. 全局 3D 分块地图（`TiledMap`）** | 建图存盘按 100 m 切分瓦片 + `index.txt`；定位期按**双阈值迟滞环**加载（≤200 m 载入，>400 m 卸载防边界抖动） | **反向反馈给第三层定位后端 `LidarLoc`**，提供 1.0 m NDT 体素高斯目标 | [tiled_map.cc:276](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/maps/tiled_map.cc#L276)：后台线程锁外重建 NDT 体素，进锁瞬间**双缓冲原子替换智能指针**，主线程零停顿 |
| **3. 2.5D 导航栅格（`g2p5`）** | 截取离地 `0.5~1.0 m` 点云投影为 2D 占据栅格，监听第三层回环优化回调实时重绘 | 导出 `map.pgm` 与 `/map` 话题，供下游 Nav2 静态层与网页端显示（**不影响 3D 定位**） | [g2p5_map.cc:54](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/g2p5/g2p5_map.cc#L54)：按 **`16 × 0.05 = 0.8 m`** 子网格整块搬移，新原点必须按 `0.8 m` 整数倍对齐（修复前每次扩容错位最多 0.4 m 致 2D 多层墙） |

---

## 架构贯通实战：如何从四层架构反推真机故障 & 拆解复杂落地场景

吃透上面四层之后，遇到任何真机故障或复杂场景，只需按“**定位到哪一层 → 看该层的物理假设与闭环**”直接反推：

### 1. 一眼看清 G1 实机核心改动的四层落点（含精确量化实测）
- **第一层（预处理）**：修 `pointcloud_preprocess.cc` 盲区括号 + 去重，挡住 **40% 机身点** → LIO 里程缩水从 4% 降到 0.8%；
- **第二层（前端）**：修 Z 下限 `-2.0`、IMU 队列 1000 + DDS 单播（8 分钟建图 0 断档）、`kf_imu_` 补锁与 `acc_scale_factor_`、补跑积压消 0.35 s 滞后；
- **第三层（后端/定位）**：修 `pclomp` 线搜索 `< 0` + NaN 保护 + `eps=0.01`，**叠加盲区修复将走廊拉偏从 `1.9 m` 压到 `≤ 2.3 cm`**；128.146 实机 **1 h / 483 m，27 次停稳激光核对全部 `0 ~ 4.2 cm` / 航向 `≤ 0.3°`**（区分于 Nav2 到点精度 12.9 cm）；新增 `LocGuard` + `JumpRelock` + `loc_global_init`；
- **第四层（地图）**：通过“**3D 图单层无重影 → 排除回环后端 → 精准锁死 `g2p5` 3D 转 2D 扩容**”，修复 `16 × 0.05 = 0.8 m` 子网格对齐 Bug。

### 2. 当前代码库仍需留意的底层架构隐患（按四层归类）
- **第一层**：`pointcloud_preprocess.cc:46` 空帧 `plsize - 1` 无符号下溢风险；
- **第二层**：`imu_processing.hpp` 无静止方差检测（`C4`，切定位挪步重力初始化歪 ~8°）；`laser_mapping.cc:420` `20/180*M_PI` 整型除法为 0（`D3`）；Orin LIO 无丢帧偶发丢航向 ~8° 待复现（`CLAUDE.md` 4.13）；
- **第三层**：[pgo_impl.cc:129](file:///home/ap/g1_work/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/pose_graph/pgo_impl.cc#L129) **`// CleanProblem();` 仍被注释**（`P1`，长跑时 `miao` 优化器顶点/边持续累积、边缘化先验未进图，`0.6` 权重阈值错配）；`Localize()` 两分支仍恒返回 `true`（`E4`）；`loc_global_init` 待接入自启。

### 3. 四大复杂工业场景的架构级解法（直接由四层推出）
1. **长走廊退化 vs 车轮打滑仲裁**：第二层看 $H^\top H$ 特征值（确认走廊纵向退化）+ 陀螺仪角速度 vs 轮速角速度 / 电机电流 / 非退化区卡方检验（确认是否打滑，**绝不拿“匀速直线 IMU 加速度为 0”判打滑**）→ 退化方向屏蔽激光由可信轮速接管，若打滑则动态放大轮速观测噪声 `R`。
2. **室内外一体化融合**：坐标链 `LLA（WGS84 经纬高）→ ECEF → ENU（本身即东北天局部笛卡尔系）→ Map`；在**第三层后端因子图**中同时挂载 LIO 相对因子与 GNSS/RTK 绝对先验因子，按 RTK 解状态与协方差自适应加权，室内外无缝平滑过渡（告别固定锚点硬停硬切）。
3. **高动态密集人流（2D/3D 动态过滤）**：在**第一层/第三层配准前**，用第四层**静态先验地图做自由空间一致性过滤**（落入已知 Free Space 且距静墙 $> 0.35\text{ m}$ 的行人点直接剔除/降权）+ 帧间聚类/语义掩膜；重度围堵内点率 $< 25\%$ 时调大 `R` 降级靠 Odom+IMU DR 撑过。
4. **狭小拥挤电梯跨楼层防跳变**：在**第三层定位后端**引入四态闭环状态机——进梯前静墙校准 → **梯内同时锁死激光更新 AND 禁用全局重定位**（防人群围堵触发误重定位瞬移）→ 跨层切图用**电梯井已知坐标强先验 + 极窄局部窗**（绝不全图盲搜）→ 出梯靠 DR 过渡到看到目标层大厅静墙后恢复定位闭环。
