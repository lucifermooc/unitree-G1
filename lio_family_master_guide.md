# LIO（激光惯性里程计与建图）全系技术总纲与工程实战手册

> 面向日常 3D LIO 算法研发、源码改造与系统落地的纯技术参考手册，覆盖 **FAST-LIO1 / FAST-LIO2 / Faster-LIO / Point-LIO / LIO-SAM / Lightning-LM** 的原理演进、数学推导、源码对照与 8 大工程排障清单。

---

## 一、LIO 家族演进谱系与全维对比

相比纯激光里程计（如 LOAM/NDT，剧烈运动易畸变、弱特征易跟丢）与 2D 激光方案，**紧耦合 LIO（LiDAR-Inertial Odometry）** 通过高频 IMU（100–500 Hz）与 3D 激光点云（10–20 Hz）在统一状态空间内联合估计，成为目前室内外移动机器人、人形机器人与无人车的主流基座。

### 1. 两大技术流派
- **滤波派（IESKF 紧耦合）**：代表为 **FAST-LIO1 / FAST-LIO2 / Faster-LIO / Point-LIO / Lightning-LM**。
  - **核心优势**：极低算力消耗（端侧 ARM 如 Orin NX 仅占 0.6–1.5 核）、毫秒级帧率、高频平滑输出，极适合实时前端里程计与嵌入式量产落地。
  - **天然短板**：马尔可夫假设只维护当前状态，**本身不具备全局回环优化能力**，大场景或长航时需外挂后端位姿图（如 `miao` / GTSAM）或先验地图定位模块（如 NDT/定位图块）。
- **图优化派（因子图紧耦合）**：代表为 **LIO-SAM / LIO-Mapping**。
  - **核心优势**：基于滑窗/增量因子图（GTSAM `iSAM2`），可原生、优雅地以因子形式同时融合 **IMU 预积分因子 + 激光里程计因子 + 回环因子 + GPS/RTK 先验因子 + 轮速因子**，全局一致性好。
  - **天然短板**：依赖较强特征提取或关键帧配准，前端对大视角剧烈抖动与非重复扫描固态雷达（如 Mid-360）的直接适配性不如 FAST-LIO2，且算力开销偏高。

### 2. LIO 家族核心框架横向对比

| 框架 | 估计器架构 | 默认状态量维度 | 局部地图数据结构 | 前端配准方式 | 后端回环 / 定位能力 | 核心突破与适用定位 |
| :--- | :--- | :---: | :--- | :--- | :--- | :--- |
| **LIO-SAM** (2020) | 因子图（GTSAM `iSAM2`）+ IMU 预积分 | 15D（`R, p, v, bg, ba`） | 关键帧局部子图（KD-Tree） | 线面特征提取（LOAM 系） | **内置**（欧氏距离+ICP 回环 + 原生 GPS 因子） | 室外带 GPS 的中大型载体、多传感器因子图融合经典范本 |
| **FAST-LIO1** (2021) | IESKF（`MTK` 流形）+ **Woodbury 降维** | 24D（$S^2$ 重力为 23D） | 局部 KD-Tree（需定期重建） | 线面特征提取 | 纯里程计（无后端） | 首次用矩阵恒等式将卡尔曼增益求逆从“观测点数维”降至“状态维”，算力降几个量级 |
| **FAST-LIO2** (2022) | IESKF（`MTK` 流形）+ Woodbury 降维 | 24D（$S^2$ 重力为 23D） | **`ikd-Tree`**（增量动态平衡 KD-Tree） | **去特征直接法**（原始点直接拟合局部平面） | 纯里程计（无后端） | 工业界事实标准基线：免去调特征阈值，天然适配固态/非重复雷达（Livox） |
| **Faster-LIO** (2022) | IESKF（同 FAST-LIO2） | 18D（无在线外参）或 24D | **`iVox`**（稀疏体素哈希 + LRU 缓存，支持 Linear / PHC） | 直接法点到面 | 纯里程计（无后端） | 用 **`iVox` 替代 `ikd-Tree`** + C++17 并行加速，速度提升 2–5 倍，极适合嵌入式端侧 |
| **Point-LIO** (2023) | **逐点状态更新** IESKF + 随机过程角速度/加速度模型 | 30D（含真实角速度 $\omega$ 与比力 $a$ 状态） | `ikd-Tree` | 单个激光点到达即更新 | 纯里程计（无后端） | 专为**超高速旋转 / 剧烈震动 / IMU 饱和**设计（无人机竞速、四足剧烈冲击），无需帧内去畸变假设 |
| **Lightning-LM**（当前工程） | 重写去 `MTK` 的 **12D IESKF** + **Anderson 加速** + **6D 特征值退化投影** | **12D**（`pos, rot, vel, bg`，见 [nav_state.h](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L21-L28)） | **`iVox`**（`NEARBY18` / `PHC`） | 直接法点到面 + 盲区/高度 ROI 裁剪 | **完整全栈**：`LoopClosing`（多分辨率子图 NDT + **`miao`** LM 位姿图）+ **`TiledMap`/NDT 定位** + `LocGuard`/`JumpRelock` + `g2p5` 2D 栅格 | 面向商业落地的一体化工程框架：从建图、回环、2D 导航图生成到长期在线定位全闭环 |

---

## 二、LIO 核心流水线 5 步拆解（对应本地源码）

无论是 FAST-LIO2、Faster-LIO 还是 Lightning-LM，前端单帧激光周期内的执行逻辑完全一致，严格遵循以下 **5 步因果顺序**（**绝不能把去畸变放到 IMU 预测之前**）：

```mermaid
flowchart LR
    A["1. 点云预处理<br/>盲区/高度裁剪 + offset_time"] --> B["2. IMU 静止初始化<br/>& 前向积分外推轨迹"]
    B --> C["3. 点云后向去畸变<br/>反投影至帧尾时间戳"]
    C --> D["4. iVox / ikd-Tree 近邻检索<br/>+ 局部平面拟合算残差与雅可比"]
    D --> E["5. IESKF 流形迭代更新<br/>+ 退化投影 + 写回局部地图"]
    E --> F["异步后端: LoopClosing (miao)<br/>或 在线定位: NDT + LocGuard"]
```

### Step 1：点云预处理与时间对齐
- 源码：[pointcloud_preprocess.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/pointcloud_preprocess.cc#L35-L95)
- 核心动作：
  1. 提取每个激光点相对帧头的精确发射偏移时间 `offset_time`（Livox `CustomMsg` 为纳秒级，转 ms 存入 `point.time`）；
  2. 抽点降采样（`point_filter_num`）、高度 ROI 过滤、盲区距离过滤（`dist² > blind²`，严防车身点污染点云导致里程缩水与匹配拉偏）；
  3. 同步器 `SyncPackages()` 确保当前帧激光时间区间 $[t_{\text{start}}, t_{\text{end}}]$ 被 IMU 队列完全覆盖后再送入算法。

### Step 2：IMU 初始化与前向状态外推（Forward Propagation）
- 源码：[imu_processing.hpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/imu_processing.hpp#L189-L272)
- **静止初始化**：开机静止采集前几十帧 IMU，求均值估计初始陀螺零偏 $b_g$ 与初始重力方向（将初始姿态对齐到重力竖直轴，并注意部分 IMU 如 Mid-360 内置加速度单位为 `g`，需乘 `9.81` 换算为 `m/s²`）。
- **前向传播**：按时间顺序遍历 $[t_{k-1}, t_k]$ 内每一帧 IMU（常取相邻两帧中值积分），循环调用 `kf_state.Predict(dt, Q, gyro, acc)`：
  - 名义状态递推：$p \leftarrow p + v \Delta t$，$R \leftarrow R \cdot \text{Exp}((\omega - b_g)\Delta t)$（在 FAST-LIO2 中同时积分速度 $v \leftarrow v + (R(a - b_a) + g)\Delta t$）；
  - 误差协方差递推：$P \leftarrow F_x P F_x^T + F_w Q F_w^T$；
  - 将每个 IMU 时刻的位姿与速度存入缓存表 `imu_pose_`，作为下一步去畸变的轨迹基准。

### Step 3：点云后向去畸变（Backward Undistortion）
- 源码：[imu_processing.hpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/imu_processing.hpp#L278-L320)
- **为什么必须去畸变**：一帧 10 Hz 激光扫描耗时 `100 ms`，期间机器人高速旋转或移动，帧头与帧尾激光点不在同一坐标系下，直接配准会出现重影/拉歪。
- **具体做法**：将点云按 `offset_time` 排序，从帧尾 $t_{\text{end}}$ 反向遍历点云与 `imu_pose_`，插值得到任意激光点 $p_i$ 发射时刻 $t_i$ 的机体系位姿 $(R_{t_i}, p_{t_i})$，通过刚体变换统一反投影到帧尾坐标系：
  $$p_i^{\text{end}} = T_{I\to L}^{-1} \, T_{W\to I}(t_{\text{end}})^{-1} \, T_{W\to I}(t_i) \, T_{I\to L} \, p_i$$

### Step 4：局部地图近邻搜索与点到面残差模型（`ObsModel`）
- 源码：[laser_mapping.cc:639-768](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L639-L768) & [ivox3d.h](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/ivox3d/ivox3d.h#L37-L100)
- **数据结构对比（`ikd-Tree` vs `iVox`）**：
  - **`ikd-Tree`（FAST-LIO2）**：支持增量插入、懒删除（Lazy Deletion）与后台异步重平衡的 3D KD-Tree；K-NN 精确度高，但树节点内存不连续、锁/重平衡仍有开销。
  - **`iVox`（Faster-LIO / Lightning-LM）**：将 3D 空间按固定分辨率（如 `0.5 m`）哈希到 `std::unordered_map<VoxelKey, Node>`，配合 **LRU 双向链表** 自动淘汰远离当前视野的陈旧体素；查找时仅遍历中心体素及周边邻居（`NEARBY6 / NEARBY18 / NEARBY26`），内存高度局部化且天然支持多核无锁并行（`std::execution::par_unseq`），速度远超 `ikd-Tree`。
- **点到面残差与测量雅可比推导**：
  1. 用当前迭代位姿 $(R, t)$ 将去畸变点 $p_L$ 投射到世界系：$p_W = R(R_{IL} p_L + t_{IL}) + t = R p_I + t$；
  2. 在 `iVox` / `ikd-Tree` 中搜索最近的 `5` 个地图点，拟合单位法向平面 $n^T p + d = 0$（要求 5 点均满足 $|n^T p_j + d| < 0.1\text{ m}$）；
  3. **残差**：点到平面的有符号距离 $r_i = n_i^T (R p_I + t) + d_i$（并做距离自适应外点剔除）；
  4. **对位姿误差 $(\delta p, \delta \theta)$ 的 1×6 雅可比**：
     $$\frac{\partial r_i}{\partial \delta p} = n_i^T, \qquad \frac{\partial r_i}{\partial \delta \theta} = -n_i^T R [p_I]_\times = \big([p_I]_\times R^T n_i\big)^T$$
  5. 累加所有有效点的信息矩阵 $H^T H = \sum w_i J_i^T J_i$（6×6）与信息向量 $H^T r = \sum w_i J_i^T (-r_i)$（6×1）。

### Step 5：流形上的 IESKF 迭代更新（核心数学）
- 源码：[eskf.cc:105-295](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L105-L295) & [nav_state.h:102-126](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L102-L126)
- **$SO(3)$ 流形广义加减（必背）**：
  - 广义加（状态更新）：$R \boxplus \delta\theta = R \cdot \text{Exp}(\delta\theta)$（代码：`rot_ * SO3::exp(dx)`）；
  - 广义减（切空间误差）：$R_2 \boxminus R_1 = \text{Log}(R_1^T R_2)$（代码：`(other.rot_.inverse() * rot_).log()`）。
- **IESKF 迭代高斯-牛顿更新（单帧内迭代 3–5 次）**：
  - 每次迭代以最新状态 $\hat{x}_k^\kappa$ **重新投射点云、重新找近邻平面、重新线性化残差与雅可比**；
  - 用 **信息形式 / Woodbury 恒等式** 求解状态增量（仅需对 $12\times 12$ 或 $24\times 24$ 矩阵求逆，而非对几千个点云残差维求逆）：
    $$P_{\text{info}} = \left(\frac{P}{R_{\text{lidar}}}\right)^{-1} + H^T H, \qquad \delta x = P_{\text{info}}^{-1} H^T r + \big(P_{\text{info}}^{-1} H^T H - I\big) (\hat{x}_k^\kappa \boxminus \hat{x}_{k|k-1})$$
  - 注入流形状态 $\hat{x}_k^{\kappa+1} = \hat{x}_k^\kappa \boxplus \delta x$，直至 $\|\delta x\| < \varepsilon$ 收敛后，一次性更新后验协方差 $P_k = (I - K H) P_{k|k-1}$。

---

## 三、深度源码解剖：Lightning-LM 相对 FAST-LIO2 / Faster-LIO 到底改了什么？

你在后续日常开发中直接打交道的正是 `lightning-lm`，以下 **6 个核心工程改造** 是它与原版 FAST-LIO2 / Faster-LIO 的本质区别，必须烂熟于心：

### 1. 状态量从 24D/18D 精简为 **12D**（且去除 `MTK` 宏）
- **源码实证**：[nav_state.h:19-28](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L19-L28)、[L58](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L58)、[L93](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L93)、[L163-167](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L163-L167)。
- **具体对比**：
  - **FAST-LIO2（24D / 23D）**：`[R, p, v, bg, ba, g, R_IL, t_IL]`；
  - **Faster-LIO 常规版（18D）**：去掉在线外参 `R_IL, t_IL`，保留 `[R, p, v, bg, ba, g]`；
  - **Lightning-LM（12D）**：`NavState::dim = 12`，仅保留 4 个 3 维块 **`[pos, rot, vel, bg]`**：
    - 删去 **在线外参**（由标定 YAML 固定）；
    - 删去 **加计零偏 `ba`**（`Getba()` 恒返回 `0`，避免低速平面激励不足时 `ba` 与俯仰/横滚角耦合不可观导致发散）；
    - 删去 **在线重力估计 `g`**（初始化后固定为 `(0, 0, -9.81)`）；
    - 甚至在 `oplus()` 中注释掉了 `// vel_ += acc * dt`（低速地面载体上避免消费级加计噪声把速度积飞，改由雷达观测直接更新速度）。
- **工程权衡（后续选型必看）**：
  - **优势**：12×12 矩阵求逆极快、调试直观（摆脱 FAST-LIO 极其晦涩的 `MTK` 模板宏）、室内低速平地机器人极其稳定不易发散；
  - **边界**：若后续迁移到**高速无人机、大坡度室外越野车或 IMU 温漂严重的长期无回环巡检**，需评估是否恢复 `ba`（加计零偏）与在线 `g` 估计，以及放开 `vel_` 的加速度积分。

### 2. 内置 **Anderson Acceleration（安德森加速）**
- 源码：[anderson_acceleration.h](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/anderson_acceleration.h#L19-L60) & [eskf.cc:149](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L149)。
- 将 IESKF 视作不动点迭代，利用前 $m$ 次迭代的历史残差线性组合加速收敛（减少迭代次数、降低端侧 CPU），并在残差回升（`>= last_lidar_res * 1.01`）时自动保护回退。

### 3. 内置 **6D 信息矩阵特征值退化投影 + 单步跳变门控**
- 源码：[eskf.cc:199-280](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L199-L280)。
- 对 6×6 `HTH` 做特征值分解，将特征值 `<= max_eigen_value * 1e-3` 的弱约束方向掩码置零，仅在可观子空间更新位姿（长走廊轴向自动退回依赖 IMU 先验，不沿走廊乱滑）；
- 同时施加硬门控：单步平移更新 `> 0.5 m` 或旋转 `> 5°` 直接拒绝整次激光更新并回退 `start_x`。

### 4. 多观测接口预留（`ESKF::ObsType`）
- 源码：[eskf.hpp:33-40](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.hpp#L33-L40)。
- 原生预留了 `LIDAR`、`WHEEL_SPEED`、`WHEEL_SPEED_AND_LIDAR`、`ACC_AS_GRAVITY`、`GPS`、`BIAS` 六种观测入口——**后续你要把轮速计或 RTK 紧耦合进 LIO 前端时，直接按 `CustomObsFunction` 回调协议往 `HTH_` / `HTr_` 累加对应观测雅可比即可**，无需重写滤波器骨架。

### 5. 从“纯 LIO 里程计”升级为“完整 SLAM + 长期定位全栈”
- **后端回环**：[loop_closing.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/loop_closing/loop_closing.cc#L28-L250) 用源/目标局部子图做多分辨率 NDT 配准 + `loop_4dof: true` 约束 + 自研类 g2o 优化库 **`miao`**（LM + 稀疏 Eigen 求解 + Cauchy 核）；
- **2.5D 导航地图**：[g2p5_map.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/g2p5/g2p5_map.cc#L54-L105) 实时生成并随回环重绘 2D 栅格图供 Nav2 使用；
- **大地图分块在线定位**：`TiledMap` 按区块动态加载先验点云 + `LidarLoc`（LIO 做高频预测、NDT 做全局地图校正、`balance_factor: 0.1` 平滑融合）+ **`LocGuard` 滑窗三源投票回退 + `JumpRelock` 防锁死解套**。

---

## 四、LIO 工程落地最常见的 8 大坑与实战排查清单

以后工作中 LIO 只要出现“建图重影、轨迹飘飞、定位拉偏、CPU 飙高”，直接按以下 8 条从上往下排：

| 序号 | 典型现象 | 根因本质 | 工程排查与解决手段 |
| :---: | :--- | :--- | :--- |
| **1** | 建图墙壁发散/弯折、转弯立刻重影 | **外参（LiDAR↔IMU）或时间同步错**（如雷达倒装符号错、轴向差 90°、软硬件时钟漂移几十 ms） | ① 静止拍平核对重力方向与 IMU XYZ 轴向；② 做原地纯旋转测试，看点云是否“拖尾/重影”（最敏感的外参旋转误差指标）；③ 开启硬件 PTP/PPS 同步或标定时间偏移 `time_offset`。 |
| **2** | 开机刚动就飞天 / 轨迹 Z 轴狂飙 | **IMU 加计单位错（`g` vs `m/s²`）或静止初始化期间车体晃动** | 检查 `acc` 静止模长是 `1.0` 还是 `9.81`（Mid-360 驱动默认单位常为 `g`）；初始化阶段确保机器人完全静止至少 1–2 秒；核对 `gravity` 符号。 |
| **3** | 里程整体偏短、直线定位逐步拉偏 | **机身自遮挡/盲区点未滤净**（如 `pointcloud_preprocess` 盲区过滤失效导致 40% 机身静止点进 LIO） | RViz 可视化预处理后送入 LIO 的点云，确认车身/支架/机械臂点全部剔除；合理设置 `blind` 半径与高度 ROI（注意正负号）。 |
| **4** | 长走廊 / 空旷广场沿轴向狂滑 | **几何退化**（点到面法向全垂直于走廊，沿走廊方向无约束，`HTH` 最小特征值趋近 0） | ① 打印 6D `HTH` 特征值或舒尔补条件数确认退化轴；② 开启特征值退化投影屏蔽弱约束方向；③ **根本解法**：接入轮式 Odom（线速度观测）或室外 RTK 补齐纵向可观性。 |
| **5** | 快速旋转时多层墙 / 航向大幅拉偏 | **IMU 丢帧断档、量程饱和或帧内去畸变失效** | ① 统计 IMU 真实间隔 `dt_max` 排查总线丢包/队列积压；② 消费级内置 IMU（如 Mid-360）快转噪声大时优先换外置工业级 IMU 或限制最大角速度；③ 极端高动态场景评估切换 **Point-LIO**（逐点更新）。 |
| **6** | 人流密集大厅定位被人群带偏 / 建图满地“鬼影” | **动态目标点被写入局部 `iVox` / `ikd-Tree` 并参与平面拟合** | ① 定位期：基于先验静态地图做自由空间射线一致性过滤 + 内点率动态降权；② 建图期：采用多帧一致性/动态点移除（如 Removert / ERASOR / 占据概率体素过滤）清洗动态鬼影。 |
| **7** | 大面积闭环后 Z 轴翘起或楼层倾斜 | **6DoF 回环误引入 pitch/roll/z 误差**，或缺乏重力/地面约束 | 室内平地场景开启 **`loop_4dof: true`**（回环只优化 `x, y, yaw`，保留 IMU 重力对 `roll/pitch` 的刚性约束）；大室外场景在后端因子图叠加地面平面约束或 RTK 高程约束。 |
| **8** | 定位有恒定时间滞后（如 0.35s）或算力飙满 | **上游消息队列无限积压**或点云过密（体素分辨率过小、迭代次数过高） | ① 定位线程队列改用“保留最新帧/丢弃旧帧”防背压积压；② 调大 `point_filter_num`、`filter_size_scan`、`ivox_grid_resolution`；③ 用 `ros2_cpu_stat.py` 监控每帧耗时、`VmRSS` 与线程状态。 |

---

## 五、后续深耕 LIO 的三阶段工程路线

1. **阶段一：吃透手头代码基座（1–2 周）**
   - 按顺序通读并打通本地 5 个核心文件：
     1. [nav_state.h](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h)（12D 状态、运动方程、$\boxplus$/$\boxminus$）
     2. [imu_processing.hpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/imu_processing.hpp)（初始化、前向传播、后向去畸变）
     3. [eskf.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc)（IESKF 迭代、退化投影、门控）
     4. [laser_mapping.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc) + [ivox3d.h](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/ivox3d/ivox3d.h)（`ObsModel` 与 `iVox` 检索）
     5. [loop_closing.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/loop_closing/loop_closing.cc) + [lidar_loc.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc)（回环优化与在线定位融合）
2. **阶段二：补齐高含金量 LIO 扩展能力（1–2 月）**
   - **轮速计紧耦合**：利用 `ESKF::ObsType::WHEEL_SPEED_AND_LIDAR`，把轮速线速度与非完整约束（侧向/垂向速度为 0）写进观测更新，附带打滑卡方检验，彻底根治长走廊退化；
   - **室内外一体化**：在后端位姿图（`miao` 或 GTSAM）引入自适应协方差 `GPS/RTK Prior Factor`，告别硬切锚点；
   - **静态先验动态过滤**：在定位 `lidar_loc` 前端过滤落入地图已知空闲区的动态点云，提升高动态人流场景鲁棒性。
3. **阶段三：前沿演进视野（长期竞争力）**
   - **FAST-LIVO / FAST-LIVO2**：激光点到面 + 视觉稀疏直接法光度误差在同一 IESKF 内紧耦合（补足纯激光退化走廊与纯视觉暗光短板）；
   - **Point-LIO / 自适应噪声滤波**：攻克人形/四足机器人步态高频冲击与快速转向场景；
   - **3D-BBS / 跨楼层增量地图管理**：实现任意位置秒级无初值 3D 全局重定位与多楼层长期自更新地图。
