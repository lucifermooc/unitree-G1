# SLAM 面试专项拆解（二）：2D 算法全部真题与标准精解

> 从四场完整面试（58 道全量真题）中单独剥离出的 **全部 2D SLAM（Cartographer）/ 2D 重定位 / 2D 医院高动态人群 / 2D 跨楼层电梯 / 2D 地图** 相关问题，共 **12 题**。第四场面试官前半场 15 分钟全在深挖 Cartographer，后半场全在压测 2D 医院实战，务必逐条背熟！

---

## 一、Cartographer 核心架构、匹配器与调参机制（7 题）

### 1. `🔥🔥` Cartographer 整体架构（Local SLAM vs Global SLAM）与完整数据流是什么？（第 3、4 场）
- **标准答法（严格分 Local / Global 两层，先外推再去畸变！）**：
  - **Local SLAM（前端）**：原始 2D 激光 → `VoxelFilter` 下采样 → **`PoseExtrapolator`（IMU/Odom 积分外推位姿）** → 按时间细分去畸变（`num_subdivisions_per_laser_scan`）→ 扫描匹配（可选 `RealTimeCorrelativeScanMatcher2D` 粗搜初值 + `CeresScanMatcher2D` 梯度精配准）→ `MotionFilter` 过滤静止帧 → 封装 `TrajectoryNode` 并以概率栅格更新进当前交替活跃的 **2 个 `Submap`**。
  - **Global SLAM（后端 `PoseGraph2D`）**：旧子图满 `2 × num_range_data` 冻结为 `Finished Submap` → 后台 `ConstraintBuilder` 搜索 `(Node, Finished Submap)` 回环约束边 → 每满 `optimize_every_n_nodes` 节点运行 Ceres **SPA（Sparse Pose Adjustment）** 全局位姿图优化。

### 2. `🔥🔥` Cartographer 中 `Node` 和 `Submap` 是什么关系？后端回环检测怎么做？（第 3、4 场）
- **标准答法（⚠️ 铁律：绝不做 Node-to-Node 全匹配！）**：
  - **关系**：多个连续 `TrajectoryNode`（含局部估计位姿与压缩扫描点）顺次插入构成一个 `Submap`；新旧相邻两个 `Submap` 存在一半帧重叠，满 `2 × num_range_data` 后冻结为 `Finished Submap`。
  - **回环检测 3 步**：后端**只做 `Node` 对 `Finished Submap` 的匹配**：
    1. **粗搜**：`FastCorrelativeScanMatcher2D`（多分辨率预计算金字塔 + 分支定界剪枝，低于 `min_score` 直接剪枝）；
    2. **精配准**：通过粗搜的候选再送 `CeresScanMatcher2D` 做亚像素非线性优化，形成子图间约束边（Inter-submap constraint）；
    3. **全局优化**：合并子图内边（Intra-submap）与回环边，调用 Ceres SPA 全局优化全部 `Node` 与 `Submap` 位姿。

### 3. `🔥` Cartographer 支持哪些传感器？纯激光（无 IMU / 无 Odom）和加 Odom 各有何问题？（第 4 场）
- **标准答法**：
  - **支持传感器清单**：2D/3D LiDAR、IMU、Odometry（轮式里程计）、FixedFramePose（GPS/RTK）、Landmark（二维码/反光柱地标）。
  - **无 IMU / 无 Odom（纯 2D 激光）**：2D 模式下可以跑（靠匀速模型推初值），但在**快速旋转、长直走廊退化、缺乏运动去畸变**时极易丢帧重影；**注意 3D Cartographer 强依赖 IMU 对齐重力，不能纯激光跑**。
  - **加入 Odom 的问题与最佳实践**：会引入**车轮打滑、轮径/外参标定误差、时间戳偏移**，且若 `odometry_translation/rotation_weight` 过大反而会把正确激光匹配拉偏；**实战加分技巧**：用 **IMU 航向角 + 轮速线速度积分** 融合生成高质量里程计，比纯轮速差速积分稳得多。

### 4. `🔥` Cartographer 三大扫描匹配器的原理、优缺点与适用场景？（第 4 场）
- **标准答法（必背三件套）**：
  1. **`CeresScanMatcher2D`**：在双线性插值连续概率栅格上用 Ceres 做**梯度非线性最小二乘**。**精度最高、速度快，但强依赖好初值（易陷局部极小）** → 用于 Local SLAM 前端精配准 & 后端回环粗搜后的精修。
  2. **`RealTimeCorrelativeScanMatcher2D`**：在局部平移/旋转窗口内对栅格做**穷举暴力搜索**。**不依赖精确初值、跳出局部极小，但窗口越大越慢** → Local SLAM 前端可选开关（无 Odom/剧烈旋转时先搜初值再喂给 Ceres）。
  3. **`FastCorrelativeScanMatcher2D`**：离线预计算**多分辨率最大池化金字塔 + Branch-and-Bound（分支定界）** 优先队列剪枝。**大窗口/全图搜索可求理论全局最优且速度比暴力快数个数量级** → 专用于 Global SLAM 回环粗搜与纯定位全局重定位。

### 5. `🔥` Cartographer 的 Submap 大小（`num_range_data`）如何选？过大过小有何影响？（第 4 场）
- **标准答法（⚠️ 绝不与 `max_submaps_to_keep` 混淆！）**：
  - **`num_range_data`（单子图帧数，典型 40–90）**：
    - **过大（如 200+）**：Local SLAM 在单子图内部不做全局优化，前端累计误差会**永久固化在单子图内部形成重影/弯墙**；后端 SPA 把子图当刚体移动，**永远拉不直子图内部畸变**。
    - **过小（如 10–20）**：子图覆盖几何结构太少，扫描匹配约束弱易打滑；同时子图总数暴涨，导致后端回环搜索和 SPA 算力飙升。
  - **`max_submaps_to_keep`（典型 3）**：仅在纯定位模式下控制滑窗保留多少个实时局部子图以防内存无限增长，与建图单子图大小完全无关。

### 6. `🔥` Cartographer 调参顺序是什么？Local 与 Global 能否一起调？（第 4 场）
- **标准答法（第一铁律：严禁一起调！）**：
  1. **先彻底关闭后端回环**：设 `POSE_GRAPH.optimize_every_n_nodes = 0`；
  2. **死磕前端 Local SLAM**：先校外参 TF 与时间戳，再调体素滤波、`num_range_data`、`use_online_correlative_scan_matching` 及 `CeresScanMatcher2D` 三大权重，直到**每张独立 Submap 墙壁锐利、转弯无重影**；
  3. **再打开后端 Global SLAM**：恢复 `optimize_every_n_nodes`（30–90），调 `sampling_ratio`、`min_score`、`max_constraint_distance` 与 SPA 权重（含 `huber_scale`），做到大闭环对齐且 CPU 峰值可控。

### 7. `🔥` 无回环时单子图内部重影如何排查？误闭环（False Loop Closure）如何检测与剔除？（第 4 场）
- **无回环单子图重影排查链（假设 CPU/队列/传感器均正常）**：
  1. 查 `CeresScanMatcher2D` 的 `translation_weight` / `rotation_weight` 相对 `occupied_space_weight` 是否过大（错误先验强行把扫描拉歪）；
  2. 开启 `use_online_correlative_scan_matching = true` 防陷入局部极小；
  3. 调小 `num_range_data` 避免单子图跨度过长固化漂移；
  4. 调大 `num_subdivisions_per_laser_scan` 加强帧内去畸变，复核 TF 外参偏角与时间延迟，并用 `min_range`/`max_range` 滤除机身遮挡与玻璃反射。
- **误闭环三道防线**：
  1. **事前高门槛**：提高 `min_score`（相似走廊设 `0.65–0.72`）与 `global_localization_min_score`，收紧 `max_constraint_distance`；
  2. **后端鲁棒核**：调优 Ceres SPA 的 **`huber_scale`**（Huber 损失自动降权大残差异常回环边）；
  3. **一致性校验与剪边**：入图前做里程计马氏距离/卡方检验剔除物理不可达跳变，进阶引入多帧几何一致性（PCM 最大团）与后验高残差剪边。

---

## 二、2D 重定位、医院高动态人群、跨楼层电梯与地图性能（5 题）

### 8. `🔥🔥🔥` 2D 全局重定位如何实现？多峰歧义与漂移拉不回怎么处理？（第 1、3、4 场）
- **标准答法**：
  - Cartographer 纯定位模式下，把待定位帧与先验地图所有 `Finished Submap` 做 **`FastCorrelativeScanMatcher2D`（分支定界全局粗搜）+ `CeresScanMatcher2D` 精配准**，分数超过 `global_localization_min_score` 即建立全局约束拉回位姿。
  - 相似走廊防多峰误判：除分数阈值外增加 **Top-1 与 Top-2 峰分离度门控** + 采信后短距离运动与轮速/IMU 增量一致性复验，否则拒收或自动撤回；长走廊退化区可配合 Landmark（二维码/反光柱）破除对称性。

### 9. `🔥` 【医院高动态场景】门诊/药房密集人流遮挡下，2D 激光如何过滤动态人群防止定位飘移？（第 4 场）
- **标准答法（四层递进闭环）**：
  1. **最有效 · 先验静态地图自由空间一致性过滤（Static-Map Ray Gating）**：用外推位姿将 2D 激光点投到先验静态地图上——若射线终点落在**已知高置信自由空间**且离静态墙体 `> 0.35 m`，大概率打在行人腿部/推车，**直接剔除或大幅降权不参与匹配**，只留墙体/立柱附近内点；
  2. **帧间运动聚类过滤**：用 Odom/IMU 补偿自车运动后，做连续帧占据差分或对 `0.15–0.6 m` 宽的腿部点簇跟踪速度，剔除移动点；
  3. **多模态语义掩膜**：前置 RGB-D/单目轻量人体检测，屏蔽行人方位角扇区内的 2D 激光束；
  4. **重度围堵兜底**：静态内点率跌破门限（如 `< 25%`）时放大激光观测噪声 `R`、切轮速+IMU 短时 DR 撑过拥堵区；硬件治本方案是加**顶视摄像头/天花板特征或高位二维码**绕开地面人群。

### 10. `🔥` 【跨楼层电梯场景】狭小拥挤电梯内被人群包围且切换楼层地图时，如何防止误触发全局重定位和位姿跳变？（第 4 场）
- **标准答法（四态闭环状态机，只谈定位本身不跑题到语音避障！）**：
  1. **`ENTER`（进梯态）**：电梯厅门口用静态墙做高置信校准，进窄门提高轮速+IMU 权重；
  2. **`IN_CABIN`（梯内锁死态）**：联动梯控信号/气压计/垂向 IMU 确认进梯后，**冻结激光位姿更新 AND 强制禁用后台全局重定位**（杜绝梯内被围堵低分触发全图误匹配瞬移），仅允许轮速+IMU 维护轿厢内小范围原地转向姿态；
  3. **`FLOOR_SWITCH`（跨层切图强先验初始化）**：收到到达目标楼层信号后加载目标楼层地图，**严禁全图盲搜**，直接以标定好的**电梯井跨楼层已知坐标先验叠加轿厢相对姿态**初始化，仅开极窄局部搜索窗（`±0.5 m / ±10°`）；
  4. **`EXIT_VERIFY`（出梯恢复态）**：出梯先用 Odom+IMU DR 平稳过渡，待激光看到目标楼层大厅静态墙且连续多帧内点率与得分达标后再恢复正常激光定位闭环（必要时在轿厢顶/门楣贴高位反光板或二维码锚点）。

### 11. `🔥🔥` 固定场景 14×24h 不飘 vs 环境结构变化漂移怎么处理？（第 1、4 场）
- **标准答法**：
  - 固定展厅只需稳住前端去畸变、队列不积压、长走廊限搜索窗即可稳定；
  - 真实运营环境（家具挪动、货架增减）需结合 **静态结构提取（过滤临时变化障碍）+ 定期增量更新子图/长期地图维护（Lifelong SLAM）+ 关键通道地标（Landmark）锚定**。

### 12. `🔥` 2D 建图产物 PGM 文件多大？Cartographer CPU 占多少核？单线雷达帧率？（第 1 场）
- **标准答法**：
  - **PGM 大小计算**：500㎡（约 `25 m × 20 m`）在 `0.05 m` 分辨率下约 `500 × 400 = 20 万` 像素，单字节灰度 PGM 约 **200 KB**（留边界缓冲通常 `0.2 – 1 MB`）。
  - **CPU 占用**：日常 Local SLAM 仅占 `< 1` 核，但后端 `ConstraintBuilder` 分支定界与 SPA 全局优化触发瞬间会出现短时多核尖峰（如限 2 核外若后台线程池未同步限制可能飙升），需同时配置 `POSE_GRAPH.max_num_final_iterations` 与线程池核数 `num_background_threads`。
  - **单线雷达帧率**：常见室内 2D 激光（思岚/北阳/富锐）多为 **10 – 20 Hz**（部分高频型号 30–40 Hz）。
