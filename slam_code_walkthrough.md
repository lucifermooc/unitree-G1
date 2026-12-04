# Lightning-LM 与 G1 导航栈：核心工程问题源码对照手册

> 本文档将 [slam_tech_notes.md](file:///home/ap/project/unitree-G1/slam_tech_notes.md) 中的核心技术专题与 [CLAUDE.md](file:///home/ap/project/unitree-G1/lightning_ws/CLAUDE.md) 里的真实排障记录，逐一映射到当前工作区 `lightning-lm` 及配套 ROS 2 包的**确切源码位置、数学逻辑与实测数据**，便于随时回查落到实处。

---

## 总览：技术问题 ↔ `CLAUDE.md` 实战案例 ↔ 源码落点交叉映射表

`CLAUDE.md` 中记录的绝大多数排障经历，本质上都是 SLAM / 状态估计 / C++ / ROS 2 核心技术问题在实机场景下的不同切面：

| 序号 | 核心技术专题 | `CLAUDE.md` 对应章节 | 核心源码位置（点击直达） |
| :---: | :--- | :--- | :--- |
| **1** | 3D SLAM 建图 Pipeline（预处理 → IMU 预测与去畸变 → iVox → 回环优化） | `3.1.1`、`3.1.2`、`3.1.4` | [imu_processing.hpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/imu_processing.hpp#L189-L300)、[laser_mapping.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L177-L295)、[loop_closing.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/loop_closing/loop_closing.cc#L77-L250) |
| **2** | ESKF 预测/更新方向、`Q/R` 参数与 6 维 Hessian 特征值退化投影 | `3.1.1`、`6.2` | [eskf.hpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.hpp#L23-L115)、[eskf.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L38-L295) |
| **3** | 定位拉偏根因（机身点盲区 Bug + pclomp 线搜索失效 + 0.1 融合权重） | `3.2.6`、`3.2.8`、`3.2.9`、`6.2` | [pointcloud_preprocess.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/pointcloud_preprocess.cc#L70-L80)、[ndt_omp_impl.hpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L862-L908)、[lidar_loc.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L805-L838) |
| **4** | 多源一致性仲裁（NDT vs LIO vs `/odom` 投票、冻结回退、JumpRelock、NDT Hessian 诊断） | `3.2.6`、`4.1`、`5.2` | [loc_guard.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/loc_guard.cc#L52-L300)、[lidar_loc.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L839-L894)、[lidar_loc.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L1126-L1152) |
| **5** | `g2p5` 2D 栅格多层墙 / 重影的扩容错位根因与修复 | `3.1.6`、`3.1.7`、`4.7` | [g2p5_map.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/g2p5/g2p5_map.cc#L54-L105) |
| **6** | 开机全局重定位（原点初始化隐患 + BEV FFT 粗搜 + 3D 体素精搜 + `/initialpose`） | `2.3`、`3.2.7`、`4.2` | [run_loc_online.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/app/run_loc_online.cc#L71-L73)、[bev_search.py](file:///home/ap/project/unitree-G1/lightning_ws/src/test/loc_global_init/loc_global_init/bev_search.py#L151-L248)、[loc_system.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/loc_system.cc#L160-L181) |
| **7** | 数据积压恒滞后 0.35s、快转 IMU 断档（多层墙）与高频/低频双路输出 | `2.4`、`3.1.3`、`3.2.2`、`3.2.3`、`3.2.4` | [localization.cpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/localization.cpp#L208-L279)、[ros_io.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/ros_io.cc#L17-L22)、[laser_mapping.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L147-L175) |
| **8** | 定位精度评测（`0~4.2 cm`）vs 导航到点精度（`12.9 cm`）与重力约束/平面 TF | `1.3`、`2.5`、`3.2.1`、`3.4.2`、`5.2`、`5.3` | [lidar_loc.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L1268-L1292)、[ros_io.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/ros_io.cc#L139-L153) |
| **9** | Linux `/proc` CPU / 内存 / 线程监控与异常信号栈落盘 | `3.2.5`、`3.7.2` | [ros2_cpu_stat.py](file:///home/ap/project/unitree-G1/lightning_ws/tools/field_test/ros2_cpu_stat.py#L95-L250)、[run_loc_online.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/app/run_loc_online.cc#L18-L55) |
| **10** | C++ 生产者-消费者条件变量、`shared_from_this` 与 ROS 2 回调组/多线程执行器 | `3.5.3`、`4.2` | [async_message_process.h](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/utils/async_message_process.h#L101-L141)、[node.py](file:///home/ap/project/unitree-G1/lightning_ws/src/test/loc_global_init/loc_global_init/node.py#L62-L129)、[find_best_way_escape.cpp](file:///home/ap/project/unitree-G1/lightning_ws/src/aid_costmap_plugin/src/find_best_way_escape.cpp#L93-L95) |

---

## 专题 1：3D SLAM 建图完整 Pipeline（代码实际执行顺序）

在 `lightning-lm` 中，建图主控类为 [slam.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/slam.cc#L27-L172)，完整链路严格按 **5 步** 串起：

1. **点云预处理与裁剪** — [pointcloud_preprocess.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/pointcloud_preprocess.cc#L35-L95)
   - 对 Livox `CustomMsg` 用 `std::execution::par_unseq` 并行处理：抽点（`point_filter_num: 2`）、提取每点 `offset_time`（转 ms 存入 `time`）、高度 ROI 裁剪（`height_min: -2.0`；`CLAUDE.md 3.1.1` 中曾因误填正数 `1.1` 把地面和墙全裁掉导致静止飘走）、相邻点去重 + 盲区距离过滤（`blind: 0.4`）。
2. **先 IMU 前向传播，再点云后向去畸变** — [imu_processing.hpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/imu_processing.hpp#L189-L300)
   - **前向传播（L218–272）**：遍历上一帧尾到当前帧尾之间的全部 IMU，逐步调用 `kf_state.Predict(dt, Q_, gyro, acc)`，并把每个 IMU 时刻的状态记入 `imu_pose_`；最后一步递推到精确的雷达帧尾时刻 `pcl_end_time`。
   - **后向去畸变（L278–300+）**：把点云按 `offset_time` 升序排列后，从帧尾反向遍历 `imu_pose_` 与点云，按点时刻相对 `head->offset_time` 的 `dt` 算出该激光点发射瞬间的雷达位姿，再统一反投影到 `pcl_end_time` 坐标系。
   - **核心记忆点**：**一定是先用 IMU 预测出扫描周期内的连续轨迹，才能做点云去畸变**，顺序绝不可能反过来。
3. **体素降采样 + ESKF 观测更新 + iVox 局部地图** — [laser_mapping.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L177-L295)
   - `SyncPackages()` 打包覆盖本帧雷达的 IMU 序列 → `p_imu_->Process()` 完成预测与去畸变 → `voxel_scan_`（`filter_size_scan: 0.1`）降采样（若点数过少自动降回 0.1m 兜底）→ `kf_.Update(ESKF::ObsType::LIDAR, 1.0)` 在 `ivox_`（`ivox_grid_resolution: 0.5`, `NEARBY18`）里找近邻拟合平面并更新状态 → 将配准后的点写入 `ivox_` 并按 `kf_dis_th / kf_angle_th` 抽取关键帧。
4. **回环检测 + `miao` 增量位姿图优化** — [loop_closing.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/loop_closing/loop_closing.cc#L28-L250)
   - 异步线程 `kf_thread_` 接收每个关键帧，依次执行 `DetectLoopCandidates()`（按 ID 间隔 `closest_id_th: 50` 与 2D 距离 `max_range: 20.0` 筛候选）→ `ComputeLoopCandidates()`（多分辨率 NDT 配准并检查 `ndt_score_th: 1.3`）→ `PoseOptimization()`（底层用 `miao` 的 Levenberg-Marquardt 稀疏位姿图优化器）。
   - **关键工程改进（`CLAUDE.md 3.1.4`）**：单帧 Livox 稀疏导致回环跳变，改用 `src_submap_range: 20` 拼局部子图作源点云，并开 `loop_4dof: true` 只修正 `x/y/yaw`（roll/pitch/z 保留 IMU 重力约束），实测回环 `43 → 75` 个、离群 `2 → 0`。
5. **2.5D 栅格建图与存图** — [slam.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/slam.cc#L66-L76) & [L202-L250](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/slam.cc#L202-L250)
   - 回环收敛后通过回调 `lc_->SetLoopClosedCB([this]() { g2p5_->RedrawGlobalMap(); })` 触发 2D 地图重绘；存图时调用 `TiledMap::ConvertFromFullPCD()` 切分定位块，同时保存 `global.pcd`、`gravity_up.txt`（`0 0 1`）与 2D `map.pgm`。

---

## 专题 2：ESKF 预测、迭代观测更新与 Hessian 特征值退化投影

代码完整实现在 [eskf.hpp](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.hpp#L23-L115) 和 [eskf.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L38-L295)：

### 1. 预测步（`ESKF::Predict`，[eskf.cc:38-95](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L38-L95)）
- **名义状态前向积分**：`x_.oplus(f_, dt)`（L46），用 IMU 的 `gyro` 和 `acce` 递推 `pos / rot / vel`。
- **误差协方差传播**：
  ```cpp
  P_ = (F_x1_) * P_ * (F_x1_).transpose() + (dt * f_w_final) * Q * (dt * f_w_final).transpose();
  ```
  - 这里的 `Q` 来自 [default_livox.yaml](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/config/default_livox.yaml#L31-L34) 的 `acc_cov: 0.1`、`gyr_cov: 0.1`、`b_acc_cov: 0.0001`、`b_gyr_cov: 0.0001`（经 [imu_processing.hpp:245-248](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/imu_processing.hpp#L245-L248) 填入 12×12 `Q_` 对角块）。

### 2. 迭代观测更新 + 退化子空间屏蔽（`ESKF::Update`，[eskf.cc:105-295](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/eskf.cc#L105-L295)）
- 迭代上限 `max_iteration: 4`（IESKF 迭代更新线性化点）：
  1. 调 `lidar_obs_func_(x_, custom_obs_model_)` 计算当前状态 `x_` 下点到面残差，累加出 6×6 信息矩阵 `HTH`（$H^T H$）与 6×1 向量 `HTr`（$H^T r$）。
  2. **内置特征值退化投影（L199–224）**：
     ```cpp
     Eigen::SelfAdjointEigenSolver<Mat6d> eigen_solver(HTH_sym);
     const double degeneracy_threshold = max_eigen_value * options_.degeneracy_threshold_ratio_; // 1e-3
     // 特征值 <= 阈值的方向 observable_mask 置 0，构造投影矩阵只保留可观方向
     const Mat6d observable_projector = eigen_vectors * observable_mask.asDiagonal() * eigen_vectors.transpose();
     const Mat6d HTH_eff = observable_projector * HTH_sym * observable_projector;
     const Vec6d HTr_eff = observable_projector * HTr;
     ```
     **作用**：遇到弱特征/退化方向时，直接把激光信息矩阵向可观子空间投影，退化方向完全退回信任 IMU 先验而不乱漂。
  3. **信息形式更新误差状态（L226–248）**：
     ```cpp
     CovType P_temp = (P_ / R).inverse();
     P_temp.block<pose_obs_dim_, pose_obs_dim_>(0, 0) += HTH_eff;
     CovType Q_inv = P_temp.inverse();
     K_r = Q_inv.block<state_dim_, pose_obs_dim_>(0, 0) * HTr_eff;
     K_H.block<state_dim_, pose_obs_dim_>(0, 0) = Q_inv.block<state_dim_, pose_obs_dim_>(0, 0) * HTH_eff;
     dx_current = K_r + (K_H - I) * dx_current;
     ```
     - 这里直观体现了 **用激光观测（`HTH_eff / HTr_eff`）修正 IMU 预测（`P_`）**，且 **`R` 越大 → `P_/R` 越小 → `(P_/R)^-1` 越大 → 越信任先验预测、输出越平滑**；**`R` 越小 → 越信任观测、容易震荡**。
  4. **单步更新门控 + 流形注入（L268–280）**：平移超 `0.5 m` 或旋转超 `5°` 直接拒绝整次更新回退 `start_x`；否则执行 `x_ = x_.boxplus(dx_current)` 注入流形状态。

---

## 专题 3：导航时定位拉偏 1.9 m 的双根因与 `balance_factor: 0.1` 机制

对应 `CLAUDE.md 3.2.6 / 3.2.8 / 3.2.9`，这套问题有非常完整的**“现象 → 两个源码级 Bug → 量化验证”**闭环：

1. **根因 1（主因）：盲区过滤少括号，每帧 40% 机身点进了 LIO 和 NDT**
   - 源码：[pointcloud_preprocess.cc:70-80](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/pointcloud_preprocess.cc#L70-L80)
   - 修复前写成了 `dx || dy || dz && dist² > blind²`，因 C++ 中 `&&` 优先级高于 `||`，只要 `dx` 或 `dy` 非零条件就恒真，**盲区过滤形同虚设**；且 `point_filter_num > 1` 时 `cloud_full_[i-1]` 存的是上一帧残留。
   - 后果：雷达正下方 0.25 m 内约 `4000 / 10000` 个机身点进入算法——对 LIO 相当于大量“静止点”把位移拉短 4%；对 NDT 把目标函数拉歪，初始化最优解漂到 1.8 m 外。
   - 修复：补外层括号 + 与 `msg->points[i-1]` 去重 + [default_livox.yaml:16](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/config/default_livox.yaml#L16) 设 `blind: 0.4`。
2. **根因 2（放大器）：pclomp More-Thuente 线搜索符号写反，NDT 沿鞍点越迭代分越低**
   - 源码：[ndt_omp_impl.hpp:862-866](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L862-L866)
   - 原代码（PCL 旧版遗留 bug）为 `bool interval_converged = (step_max - step_min) > 0;`，只要 `step_max > step_min` 就被当成已收敛，**线搜索 `while` 循环一次也不跑**！NDT 每步沿牛顿方向盲走 `[epsilon/2, 0.1]`，在走廊轴向曲率弱、Hessian 不定时越走分越低，单次走偏 0.6 m。
   - 附带问题：[lidar_loc.cc:510-511](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L510-L511) `UpdateGlobalMap()` 替换 NDT 对象时漏设 `setTransformationEpsilon(0.01)`（沿用默认 `0.1`，导致最小步长下限 0.05 退不回小步长）；[ndt_omp_impl.hpp:740-746](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L740-L746) 补齐 `a_t == a_l` 防除零 NaN 导致 Sophus abort。
   - **修复量化效果**：0930b 离线误差 `1.9 m → ≤ 2.3 cm / 0.23°`；实机 1 h / 483 m 全程 `0 ~ 4.2 cm`，跳变拒绝 0 次。
3. **`balance_factor: 0.1` 的真实含义**（澄清“步长 0.1 / 固定偏差”的源码逻辑）
   - 源码：[lidar_loc.cc:808-833](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L808-L833) & [L885](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L885)
   - 公式：`current_pose_esti = guess_from_lo * SE3::exp(ndt_residual.log() * balance)`。
   - 正常跟踪时 `balance = 0.1`（只吸收 10% 的 NDT 残差防止纯点云定位跳抖）；刚初始化后在满足 `score ≥ 1.5` 时用 `fast_converge_factor: 0.5` 快速收敛，连续 3 帧残差 `< 0.05 m / 0.5°` 后切回 `0.1`。

---

## 专题 4：多源冲突仲裁与退化诊断的完整源码实现（`loc_guard` + `JumpRelock` + NDT Hessian）

你之前在“长巷道退化 vs 异常拉偏如何多源仲裁”中提到的思路，在当前仓库中其实已经实现了**工业级三层架构**：

1. **NDT 6 维 Hessian & 舒尔补退化分析** — [lidar_loc.cc:1126-1152](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L1126-L1152)
   - 开启 `lidar_loc.log_ndt_hessian: true` 后，对 $A = -H$ 既求直接 2×2 平移块特征值，又求消去 `z/roll/pitch/yaw` 耦合后的 2×2 **舒尔补** $S = A_{xx} - A_{xo} A_{oo}^{-1} A_{xo}^T$ 的最小/最大特征值与弱约束方向角（输出 `ndt hess:` 日志，条件数 = 强/弱特征值，直接量化走廊退化程度）。
2. **第一道门控：单帧跳变检查 + `JumpRelock` 防锁死机制** — [lidar_loc.cc:839-868](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L839-L868) + [loc_guard.cc:219-300](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/loc_guard.cc#L219-L300)
   - 单帧 NDT 残差超 `max_ndt_jump_m: 0.2 m` 或 `max_ndt_jump_deg: 3.0°` → 置 `balance = 0.0` 拒收（因为 LIO 单帧误差仅厘米级）。
   - **防锁死解除 `JumpRelock`**：若累计误差真的超过 0.2 m 会导致后续正确 NDT 全被拒。`JumpRelock` 要求同时满足 4 个条件才整帧采信（`balance = 1.0` 并重置守护与 PGO）：① 连续 `5` 帧被拒；② 5 帧给出的地图系修正量彼此一致（偏离均值 `≤ 0.15 m / 2°`）；③ 期间 LIO 净位移 `≥ 0.5 m`（必须换视角，不看原地转）；④ 分值 `≥ max(1.2, 0.95 × 近50帧中位数)`。
   - **采信后验证与撤回（`L232-249`）**：解套后紧盯后续几帧，若 NDT 又连续拒收说明是 NDT 在持续乱拉而非陈旧偏差，直接返回 `Action::kRevert` 撤回修正并禁用自动重锁。
3. **第二道防线：一致性守护 `LocGuard`（三源滑窗仲裁 + 冻结 + 回退）** — [loc_guard.cc:52-183](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/loc_guard.cc#L52-L183)
   - 在 `60 s / 5 m` 滑窗内比较 `out_rel` 与 `lo_rel`，差值 `drift` 就是窗口内 NDT 累积注入的修正量。
   - 当 `drift > 0.20 m`（静止 `path < 0.30 m` 时收紧到 `0.10 m`）或 `> 5°` 时，用 `/odom`（在 [loc_system.cc:118-158](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/loc_system.cc#L118-L158) 用前 50 帧中位数补偿本体时钟偏移）做相对位移一致性校验（`odom_err < 0.15 + 0.15 × travel` 且 `< 10°`，连续 `5` 帧才算数）：
     - `/odom` 同意 LIO（或无 `/odom`）→ 判 `NDT_SUSPECT`，设 `balance = 0` 冻结，并**立刻回退窗口内已被拉偏的累积修正**：
       ```cpp
       const SE3 rolled = (ref->out_ * ref->lo_.inverse()) * frame.lo_;
       ```
       随后同步触发 `pgo_->Reset()` 防止 PGO 窗口把回退平滑拖回；连续 10 帧残差 `< 0.15 m / 2°` 才恢复 `GOOD`，冻结超 30 帧在 `/lightning/loc_status` 报 `need_reloc: true`。
     - `/odom` 连续 5 帧反对 LIO → 判 `LIO_SUSPECT`，解冻放行地图匹配把 LIO 拉回。

---

## 专题 5：`g2p5` 2D 栅格多层墙 / 重影的真实源码根因

对应 `CLAUDE.md 3.1.7`，完整修复在 [g2p5_map.cc:54-105](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/g2p5/g2p5_map.cc#L54-L105)：

- **数据结构**：`G2P5Map` 是两级栅格，第一级为 `SubGrid` 数组，每个子网格宽 `16` 格 × 分辨率 `0.05 m` = **`grid_reso_ = 0.8 m`**。
- **Bug 根因（不是“字节不够”）**：
  - 扩容 `Resize()` 把旧子网格整块搬到 `new_grids[x - min_grid_x][y - min_grid_y]`（只能按 `0.8 m` 整数倍搬移）；
  - 但原代码直接把调用方传入的 `temp_min_x`（只对齐到 `0.05 m`）赋给了 `this->min_x_`，再用 `round((temp_min_x - min_x_) / 0.8)` 算搬移下标。
  - 结果每次扩容，所有旧栅格相对世界坐标整体平移错位 `|Δ/0.8 − round(Δ/0.8)| × 0.8`（最大 `0.4 m`），而之后新扫描按新原点写入位置正确 → 新旧墙体错开，多次扩容叠加成“多层墙 / 看起来旋转 1.25°”。
- **排查亮点与修复**：
  - 对比 3D `global.pcd` 单层墙无重影，直接排除回环错位；
  - [g2p5_map.cc:60-65](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/g2p5/g2p5_map.cc#L60-L65) 将新原点强制对齐到旧原点（空图以 `0` 为基准）向外整数个子网格：
    ```cpp
    int min_grid_x = (int)floor((temp_min_x - base_x) / grid_reso_ + 1e-3);
    const float new_min_x = base_x + min_grid_x * grid_reso_;
    ```
    使旧子网格搬移零错位，并由 `test/test_g2p5_map.cc` 单元测试守住。

---

## 专题 6：开机全局重定位（为什么原点初始化会错 + `loc_global_init` 实现）

对应 `CLAUDE.md 2.3 / 4.2`：

1. **原版为何容易静默初始化到错位**：
   - [run_loc_online.cc:72](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/app/run_loc_online.cc#L72) 固定写死 `loc.SetInitPose(SE3());`（总是从地图原点爬坡）；
   - [lidar_loc.cc:1154-1158](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L1154-L1158) 的 `Localize()` 无论分数是否过门限最终都置 `loc_success = true`；且地面点会把错误位姿的 NDT 分撑到 2.0+（高于门限 1.8）。
2. **独立全局初始化包 `loc_global_init` 算法全链路** — [bev_search.py:1-248](file:///home/ap/project/unitree-G1/lightning_ws/src/test/loc_global_init/loc_global_init/bev_search.py#L1-L248) & [node.py:33-180](file:///home/ap/project/unitree-G1/lightning_ws/src/test/loc_global_init/loc_global_init/node.py#L33-L180)：
   - **静止多帧叠加 + 去地面**：要求窗口内 `|gyro| ≤ 0.15 rad/s` 叠 10 帧扫描，按 IMU 重力用罗德里格斯公式摆平（`rot_to_up`），估计地面高度后只保留离地 **`0.3 ~ 2.0 m`** 非地面结构点（排除地面稀释分数与机身点 `min_range: 0.6`）。
   - **粗搜（全图 BEV FFT 互相关）**：地图预构建 `0.2 m` 膨胀俯视栅格并预算 `rfft2`；扫描按每 `3°` 旋转做一次 2D 频域互相关 `irfft2(F_map * rfft2(ker[::-1, ::-1]))`，**一次算出全图所有平移的命中率，纯打分不做梯度下降，绝不会被局部极值带偏**；经空间/航向 NMS 保留前 8 个候选。
   - **精搜（3D 占据体素网格）**：在 `0.1 m` 3D 体素（含离地高度维）上对 8 个候选做 `±0.3 m (步长 0.05 m)` × `±4° (步长 1°)` 网格精搜（解决 2D 俯视把不同高度压扁导致错解 0.43 vs 真值 0.59 区分度不足的问题，3D 下拉开至 0.17 vs 0.60）。
   - **对称场景防误判门控**：必须同时满足 `best.score ≥ 0.35` 且 **`second.score ≤ 0.85 × best.score`** 才接受（长走廊双峰分数接近时宁可拒绝也不给错解）。
   - **接入与防偏**：仅当与当前 `map->base_link` 差超 `0.3 m / 5°` 时，经 `/initialpose` 发给 [loc_system.cc:160-181](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/loc_system.cc#L160-L181)（换算到雷达系并触发 `pgo_->Reset()`），且将 [default_livox.yaml:192](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/config/default_livox.yaml#L192) `init_yaw_search_deg` 设为 `0.0`（防止粗 5m 体素 `YawSearch` 把高精度初值拉偏）。

---

## 专题 7：数据积压滞后 0.35s、快转 IMU 断档与高频输出架构

对应 `CLAUDE.md 3.1.3 / 3.2.2 / 3.2.3 / 3.2.4`：

1. **消除 LIO 恒滞后 0.35s** — [localization.cpp:215-237](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/localization.cpp#L215-L237)
   - `lio_->Run()` 每次只消费队列首帧；若启动期 IMU 晚到导致 `SyncPackages()` 失败，点云滞留队列后每次回调仍只跑一帧，积压永不消退。
   - 改为 `while (true)` 循环连续把已就绪的积压帧全部补跑完并喂给 `lidar_loc_->ProcessLO()` / `pgo_->ProcessLidarOdom()`，而耗时的 NDT 定位只取最新一帧。
2. **根治快转多层墙（IMU 断档 `get abnormal dt`）**
   - 检测点：[imu_processing.hpp:239-243](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/imu_processing.hpp#L239-L243)（`dt > 0.1 s` 截断退出，旋转预测缺失）。
   - 四项联合治理缺一不可：① [ros_io.cc:21](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/ros_io.cc#L21) 将 IMU 订阅队列扩至 `rclcpp::QoS(1000)`（200 Hz 下缓冲 5 s，防发布 ~1MB `/map` 时阻塞 DDS 丢旧 IMU）；② 关 `with_ui`（Pangolin 软件渲染占满 1 核）；③ 取消 `taskset` 绑核；④ `60-dds-buffers.conf` 扩大内核 UDP 缓冲 + `cyclonedds_g1.xml` SPDP 单播防组播挤爆网线。
3. **低频 NDT（~2 Hz）+ 高频 IMU 递推（200 Hz）解耦架构**
   - [localization.cpp:246-269](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/localization.cpp#L246-L269)：`loc_on_kf: true` 仅在 LIO 关键帧跑 NDT（实测每帧都跑 NDT 反而因滞后 0.13 m 累积成 7.6 m 漂移）；
   - [laser_mapping.cc:158-163](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L158-L163) & [localization.cpp:325-350](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/localization.cpp#L325-L350)：每条 200 Hz IMU 到来时由 `kf_imu_.Predict(...)` 实时前向递推（注意 MID360 加计单位为 `g`，乘以 `GetAccScaleFactor()` 统一到 `m/s²`），经 PGO 输出高频全局位姿驱动 TF 与下游控制。

---

## 专题 8：实测定位精度 vs 导航到点精度 & 重力约束/平面 TF

1. **仓库已有精确的量化基准（`CLAUDE.md 1.3 / 3.2.9 / 3.4.2 / 5.2`）**：
   - **SLAM 定位本身精度**：用停稳后的原始激光点云对 3D 地图做体素查表网格搜索（`stop_fit.py` / `loc_check.py`），1 h / 483 m 实机导航有效 27 次核对，**定位误差 `0 ~ 4.2 cm`、航向 `≤ 0.3°`**（不随里程增大）；
   - **Nav2 到点精度**：`goal_err.py` 配合 `fit_watch.py`（基于激光真值计算），容差 `0.10 m` 下**平均 `12.9 cm`、最大 `19.8 cm`、航向 `≤ 2.8°`**，剩余误差主因是到点原地转向时的身体位移（4–17 cm / 无背包 Orin 13–41 cm）。
2. **重力约束防静止 roll/pitch 拉歪** — [lidar_loc.cc:1268-1292](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L1268-L1292)
   - `ApplyGravityConstraint()` 用 LIO 维护的机体系重力上方向 `current_up_body_` 转到 map 系，与地图 `gravity_up.txt` 做叉积求最小水平轴旋转修正（一阶不改变 yaw 和平移）。
3. **平面导航 TF 拆分** — [ros_io.cc:139-153](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/ros_io.cc#L139-L153)
   - 动态发布两级 TF：`map -> base_link`（纯平面 x/y/yaw，z 恒贴地为 0，供 Nav2 2D 规划与地图对齐）+ `base_link -> body_link`（实时承载躯干动态 roll/pitch 倾斜，供 3D 点云与 D435 准确投影）。

---

## 专题 9：Linux `/proc` 资源监控与异常诊断基础设施

1. **进程级 CPU + 内存 + 线程监控** — [ros2_cpu_stat.py:95-250](file:///home/ap/project/unitree-G1/lightning_ws/tools/field_test/ros2_cpu_stat.py#L95-L250)
   - 实际已经同时采集了三类 `/proc` 指标（零第三方依赖）：
     - `read_cpu_stat()`（L95–112）：读 `/proc/stat` 计算整机与各核 `total / idle / user / sys / irq` jiffies；
     - `read_meminfo_mib()`（L115–128）：读 `/proc/meminfo` 计算整机 `MemTotal / Used / MemAvailable`；
     - `parse_proc_stat(pid)`（L177–194）：读 `/proc/<pid>/stat` 解析 `utime + stime`（单进程 CPU ticks）、**`threads`（线程数，L190）** 与 **`rss_pages`（常驻物理内存页数，L192）**；
     - `read_maps_is_ros(pid)`（L218–236）：扫 `/proc/<pid>/maps` 识别加载了 `librcl` / `rmw_cyclonedds` 的 ROS 2 节点。
2. **段错误现场保护与日志不丢** — [run_loc_online.cc:18-55](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/app/run_loc_online.cc#L18-L55)
   - `FLAGS_logbuflevel = -1` 强制 glog INFO 逐条落盘，避免崩溃丢失最后 30 s 日志；
   - `InstallFatalSignalBacktrace()` 预热 `backtrace()` 并用 `sigaltstack` 准备独立信号栈，在 `SIGSEGV/SIGBUS/SIGFPE/SIGILL` 时用异步信号安全的 `write` + `backtrace_symbols_fd` 打印原始调用栈地址（配合 `addr2line` 定位精确代码行）。

---

## 专题 10：C++ 多线程同步、智能指针与 ROS 2 并发在本仓库的真实写法

| 知识点 | 本仓库真实范例位置 | 关键实现细节（可直接对照代码记忆） |
| :--- | :--- | :--- |
| **生产者-消费者 + `std::condition_variable` + 防虚假唤醒** | [async_message_process.h:101-141](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/utils/async_message_process.h#L101-L141) | 消费者用 `UL lock(mutex_);`（`std::unique_lock<std::mutex>`）+ `cv_msg_.wait(lock, [this]() { return update_flag_; });`（lambda 谓词防虚假唤醒），拷出 `msg_buffer_` 后立刻 `lock.unlock()` 再执行 `custom_func_(msg)` 避免持锁阻塞；生产者 `AddMessage()` 入队、超 `max_size_` 丢最旧帧并 `notify_one()`。被 [localization.cpp:74-90](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/localization.cpp#L74-L90) 用于解耦 LIO 线程与 NDT 定位线程。 |
| **ROS 2 `CallbackGroup` + `MultiThreadedExecutor` 实战** | [node.py:62, 125-128, 358](file:///home/ap/project/unitree-G1/lightning_ws/src/test/loc_global_init/loc_global_init/node.py#L62) 与 [semantic_map_server.py:72-89, 247](file:///home/ap/project/unitree-G1/lightning_ws/src/semantic_map_ros/semantic_map_ros/semantic_map_server.py#L72-L89) | Orin 上 `rclpy` 反序列化 `CustomMsg` 耗时 119 ms/帧饿死 IMU 回调 → ① 订阅用 `raw=True` + numpy 直接解析 CDR 降到 `0.4 ms/帧`；② 给 IMU 单独分配 `MutuallyExclusiveCallbackGroup()`；③ 主循环使用 `MultiThreadedExecutor(num_threads=2)` 并发调度（`semantic_map_server.py` 则同时区分了 `MutuallyExclusiveCallbackGroup` 和 `ReentrantCallbackGroup` + `num_threads=4`）。 |
| **同进程共享节点 `shared_from_this()`** | [find_best_way_escape.cpp:93-95](file:///home/ap/project/unitree-G1/lightning_ws/src/aid_costmap_plugin/src/find_best_way_escape.cpp#L93-L95) | 在构造完成后的初始化阶段调用 `shared_from_this()` 获取当前 `Node::SharedPtr` 传给子组件（如 `Costmap2DSubscriber`、`FootprintSubscriber`），实现单进程内多模块共用同一个 Node，而非通过 `make_shared` 新建第二个 Node。 |
| **共享资源加锁防并发段错误** | `CLAUDE.md 3.5.3`（`KeepoutLayer`）与 [lidar_loc.cc:516, 1101](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/lidar_loc.cc#L1101) | ① `KeepoutLayer::maskCallback()` 释放旧掩码时若 `updateCosts()` 正在遍历会触发 `SIGSEGV`，两处加同一把锁解决；② `LidarLoc::UpdateGlobalMap()` 后台线程替换 `pcl_ndt_` 时持 `match_mutex_`，`Localize()` 读取 `pcl_ndt_` 同样必须持 `match_mutex_` 防止解引用已释放对象。 |
