# Lightning-LM：数据流、代码问题与处理记录

本文按数据流组织，用来对照代码阅读。行号对应提交 `dd7961a`（2026-11-02），链接可在 VS Code 里直接跳转。
调试过程和完整数据在 [CLAUDE.md](../../CLAUDE.md)，本文标注的 `CLAUDE x.y.z` 就是它的章节号。部署状态以 CLAUDE.md 的最后记录为准（截至 10-27），之后没有核对。

**状态标记**

| 标记 | 含义 |
|---|---|
| 已修·实机 | 根因已修，实机验证通过 |
| 已修·离线 | 根因已修，只有离线 / 单测验证 |
| 已修 | 已修，CLAUDE.md 没有记录专门的验证数据 |
| 防护 | 根因不在这里或没查清，加了兜底 |
| 绕过 | 没改代码，靠外部包或操作规避 |
| 未解决 | 还会发生 |
| 未验证 | 只是读代码看到的，没有实测（集中在第 6 节） |

---

## 1. 总览

### 1.1 先看结论

- **根因已修的两个大问题**：① 导航时定位被沿走廊拉偏，根因是机身点进了 LIO / NDT，加上 pclomp 线搜索被关掉（B2、E1），128.146 实机验证通过；② 2D 栅格多层墙，根因是 g2p5 扩容错位（I2），单测通过、已部署 128.146，但还没用新代码实机建过图。
- **现在最影响使用的问题**（都在 Orin 无背包 G1 上）：
  1. 开机总从地图原点初始化，错了也不报（G1），目前靠独立包 `loc_global_init` 纠正，还没进开机自启。
  2. LIO 偶尔丢航向 ~8°，根因未定（C3）。10-25 16:2x 丢航向后，NDT 持续要大修正、被跳变检查拒绝 200 多次（F5）。
  3. 怀疑地图沿走廊被压短 6~8%，未证实（F6）。10-25 21:5x 的 NEED RELOC 疑与此有关，和第 2 条是两次不同的事件（F5）。
- **一条贯穿全程的经验**：NDT 分数不能判断位置对不对，错解的分数可以高于门限。唯一可信的真值是激光对地图核对（CLAUDE 5.2）。

### 1.2 定位模式数据流

```text
MID360 驱动
 ├─ /livox/imu   200 Hz ─ ROS 回调 ─ Localization::ProcessIMUMsg
 │                                     ├─ LIO: 进 imu_buffer_，kf_imu_ 预测（DR 状态）
 │                                     ├─ LidarLoc::ProcessDR
 │                                     └─ PGO::ProcessDR ─ PubResult（外推 + 平滑）
 │                                                            │ ~200 Hz
 │                                                            ▼
 │                       LocSystem::PublishBaseTF → TF map->base_link（平面）
 │                                                 + base_link->body_link（躯干倾斜）
 │
 └─ /livox/lidar  10 Hz ─ ROS 回调 ─ 预处理（抽点 / 高度 / 盲区 / 去重）
                                       │ 队列长度 1（来不及就丢）
                                       ▼ LIO 线程
                          SyncPackages ─ 去畸变 ─ ESKF 更新 ─ 关键帧判定
                                       │
                                       ├─ 每帧: lo_state 送 LidarLoc / PGO
                                       ├─ 每帧: 去畸变单帧发 /lightning/registered_scan
                                       ▼ 只在关键帧（收敛前每帧）
                          当前帧 + 最多 5 个历史关键帧投影（GetProjCloud）
                                       │ 队列长度 1
                                       ▼ 定位线程
                          LidarLoc::Align
                            预测 = 上次输出 × LIO 相对运动
                            NDT（1 m 体素）→ 残差
                            融合比例 β：0.1 / 收敛前 0.5
                            跳变检查 → JumpRelock → 一致性守护（冻结 / 回退）
                            输出 = 预测 × Exp(β·残差) → 重力约束
                                       │
                                       ├─ /lightning/loc_status（JSON）
                                       ▼
                          PGO 滑窗优化（激光定位先验 + LIO 相对约束）
                            更新 result_，它是上面 PubResult 外推的基准

/odom（腿式里程计）→ ProcessLegOdom → 只给守护投票，不参与位姿计算
/initialpose → SetExternalPose → 下一个进 Align 的帧重新初始化
```

### 1.3 线程

| 线程 | 跑什么 | 入口 |
|---|---|---|
| ROS spin（单线程） | IMU、Livox 预处理、/odom、/initialpose 回调，TF 主要在 IMU 回调里发 | [loc_system.cc:229](src/core/system/loc_system.cc#L229) |
| LIO | `LidarOdomProcCloud`，包括 ESKF 和关键帧 | [localization.cpp:208](src/core/localization/localization.cpp#L208) |
| 定位 | `LidarLocProcCloud` → Align → PGO | [localization.cpp:281](src/core/localization/localization.cpp#L281) |
| 地图更新 | 分块变化时重建 NDT 目标 | [lidar_loc.cc:550](src/core/localization/lidar_loc/lidar_loc.cc#L550) |

LIO 和定位两个队列长度都是 1（[localization.cpp:74-75](src/core/localization/localization.cpp#L74-L75)），处理不过来就丢旧帧，glog 关键字 `exceeds largest size`。

### 1.4 建议的读代码顺序

| 步骤 | 文件 | 看什么 |
|---|---|---|
| 1 | [run_loc_online.cc:72](src/app/run_loc_online.cc#L72) | 入口；永远从原点初始化 |
| 2 | [loc_system.cc:24](src/core/system/loc_system.cc#L24) | ROS 接口：订阅、发布、/initialpose |
| 3 | [localization.cpp:168](src/core/localization/localization.cpp#L168)、[:208](src/core/localization/localization.cpp#L208)、[:281](src/core/localization/localization.cpp#L281)、[:312](src/core/localization/localization.cpp#L312) | 总调度，把各模块串起来，**先把这个文件读熟** |
| 4 | [pointcloud_preprocess.cc:35](src/core/lio/pointcloud_preprocess.cc#L35) | Livox 预处理，短 |
| 5 | [laser_mapping.cc:177](src/core/lio/laser_mapping.cc#L177)、[imu_processing.hpp:330](src/core/lio/imu_processing.hpp#L330) | LIO 主循环、IMU 初始化和去畸变 |
| 6 | [lidar_loc.cc:579](src/core/localization/lidar_loc/lidar_loc.cc#L579) | **核心：Align**，融合和防护都在这里 |
| 7 | [loc_guard.cc:52](src/core/localization/lidar_loc/loc_guard.cc#L52)、[:219](src/core/localization/lidar_loc/loc_guard.cc#L219) | 守护、JumpRelock |
| 8 | [ndt_omp_impl.hpp:216](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L216)、[:866](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L866) | NDT 迭代、线搜索 |
| 9 | [pgo.cc:28](src/core/localization/pose_graph/pgo.cc#L28)、[:354](src/core/localization/pose_graph/pgo.cc#L354)、[smoother.h:49](src/core/localization/pose_graph/smoother.h#L49) | 输出：外推和平滑 |
| 10 | [ros_io.cc:103](src/core/system/ros_io.cc#L103) | TF 怎么算 |
| 11 | [slam.cc:395](src/core/system/slam.cc#L395)、[loop_closing.cc:173](src/core/loop_closing/loop_closing.cc#L173)、[g2p5.cc:273](src/core/g2p5/g2p5.cc#L273) | 建图模式才用 |

---

## 2. 定位模式数据流（逐段）

每段的问题编号对应第 4 节。

### 2.1 启动

`run_loc_online` → `LocSystem::Init`（建 ROS 节点、订阅、发布）→ `Localization::Init`（建 LIO、LidarLoc、PGO、两个异步队列）→ `SetInitPose(SE3())` → `spin`。

- 配置只能走 `--config` 的 yaml：可执行文件用 gflags 解析 argv，launch 传不了 `-p`（[loc_system.cc:67-70](src/core/system/loc_system.cc#L67-L70)）。
- launch 把 `default_livox.yaml` 和 `params_overlay` 合并成临时 yaml 再启动（[g1_online.launch.py:34-40](launch/g1_online.launch.py#L34-L40)）。launch 默认 `with_ui=false`，yaml 里的 `with_ui: true` 会被它覆盖。
- 相关问题：G1（永远从原点初始化）、J2（glog 落盘）。

### 2.2 传感器输入

| 话题 | 频率 | QoS | 代码 |
|---|---|---|---|
| `/livox/imu` | 200 Hz | 深度 1000 | [ros_io.cc:21-32](src/core/system/ros_io.cc#L21-L32) |
| `/livox/lidar`（CustomMsg，逐点 offset_time） | 10 Hz | 深度 10 | [ros_io.cc:39-42](src/core/system/ros_io.cc#L39-L42) |
| `/odom` | 降到 ≤50 Hz | 深度 50 | [loc_system.cc:118](src/core/system/loc_system.cc#L118) |

- 驱动已经对点云和 IMU 同时做了 Rx(π)，所以雷达系里地面 z≈−1.24 m。
- `/odom` 的时间戳是 G1 本体时钟，用前 50 条估计时钟差再用（[loc_system.cc:123-137](src/core/system/loc_system.cc#L123-L137)）；收不到时守护只用 LIO。
- `/odom` 只在导航模式运行；曾因脚本没有 `__main__` 守卫一直没有发布者（CLAUDE 3.5.1）。
- `/livox/points` 由 `point_filter` 产生，LIO 和 Nav2 都不吃它，排查定位时不用看（CLAUDE 3.5.7）。
- 相关问题：A1（IMU 断档）、A2（DDS 组播）。

### 2.3 预处理

代码：[pointcloud_preprocess.cc:35-95](src/core/lio/pointcloud_preprocess.cc#L35-L95)。输入 ~20000 点/帧，按顺序：

1. 抽点：`i % point_filter_num(2)`。
2. 雷达系高度裁剪：`roi.height_min(-2.0) ≤ z ≤ roi.height_max(10.0)`。
3. 去重 + 盲区：和前一个原始点不重合，且距离 > `fasterlio.blind(0.4)`。

定位模式在 [localization.cpp:176](src/core/localization/localization.cpp#L176) 做预处理；建图模式在 `LaserMapping` 内部做（[laser_mapping.cc:459](src/core/lio/laser_mapping.cc#L459)）。两边用同一个类。

- lightning 自己的 tag 过滤是注释掉的（[pointcloud_preprocess.cc:52-53](src/core/lio/pointcloud_preprocess.cc#L52-L53)，CLAUDE 4.11），低置信度点也会进 LIO。

相关问题：B1（height_min 填成正数）、B2（盲区从未生效）、B3（去重比到残留数据）。

### 2.4 LIO

入口 [laser_mapping.cc:177](src/core/lio/laser_mapping.cc#L177) `Run()`：

```text
SyncPackages            取一帧点云和它覆盖的 IMU；IMU 还没覆盖帧尾就返回 false（下帧再补，不是丢包）
ImuProcess::Process     先累计约 20 条 IMU 做初始化，之后前向积分 + 逐点去畸变到帧尾时刻
voxel 降采样            filter_size_scan 0.1 m
kf_.Update              迭代 ESKF，观测模型 ObsModel 是点到平面
关键帧判定              距上一关键帧 >1 m 或 >10°，定位模式下再加 >2 s
kf_imu_ 重放            用缓冲里的新 IMU 把状态推到最新，作为 DR
```

| 细节 | 代码 |
|---|---|
| IMU 初始化：约 20 条 IMU（0.1~0.2 s）的加计均值定重力方向、陀螺均值定零偏，**没有静止判断** | [imu_processing.hpp:129-187](src/core/lio/imu_processing.hpp#L129-L187) |
| `gravity_align_init`：世界系 z 轴对齐重力，建图时写 `gravity_up.txt` | [imu_processing.hpp:164-171](src/core/lio/imu_processing.hpp#L164-L171) |
| 加计单位：MID360 输出 g，按均值模长自动换算 | [imu_processing.hpp:349-359](src/core/lio/imu_processing.hpp#L349-L359) |
| 关键帧判定 | [laser_mapping.cc:303-316](src/core/lio/laser_mapping.cc#L303-L316) |
| 局部地图只在关键帧更新 | [laser_mapping.cc:412](src/core/lio/laser_mapping.cc#L412) |
| DR 重放 | [laser_mapping.cc:319-337](src/core/lio/laser_mapping.cc#L319-L337) |

`LidarOdomProcCloud` 里还有一个循环：把已就绪的积压帧补跑完（[localization.cpp:222-237](src/core/localization/localization.cpp#L222-L237)），每帧都把 LIO 状态送给 LidarLoc 和 PGO，并发布 `/lightning/registered_scan`。

相关问题：A3（恒滞后）、C1~C5。

### 2.5 送给 NDT 的点云

代码：[localization.cpp:242-278](src/core/localization/localization.cpp#L242-L278)、[laser_mapping.cc:350-385](src/core/lio/laser_mapping.cc#L350-L385)、[:896](src/core/lio/laser_mapping.cc#L896)。

- **触发**：已收敛时只在新关键帧跑 NDT；收敛前每帧都跑。行走时约 2 Hz，静止时 2 s 一次。
- **内容**：当前帧全部点 + 最多 5 个历史关键帧、每个最多取 1001 点，按 LIO 相对位姿摆到当前帧。开关是 `loc_input.proj_kfs`；`fasterlio.proj_kfs` 管不到这条路径。
- 这一路**不做体素降采样**（[lidar_loc.cc:231-237](src/core/localization/lidar_loc/lidar_loc.cc#L231-L237) 已注释）。
- 历史关键帧攒满 5 个后，要离最新的投影关键帧 ≥3 m 才更新（D3 的整数除法使角度条件失效）。

相关问题：D1（每帧定位反而漂）、D2（原地追加的未定义行为）、D3。

### 2.6 Align：融合和防护（核心）

代码：[lidar_loc.cc:579-1060](src/core/localization/lidar_loc/lidar_loc.cc#L579-L1060)。一帧的处理顺序：

| # | 做什么 | 行号 | 说明 |
|---|---|---|---|
| 1 | 按时间插值取 LIO、DR 位姿 | 593-599 | 顺带取 LIO 重力方向 `current_up_body_`（1251-1254） |
| 2 | 未初始化则走初始化分支 | 621-687 | 见 2.9 |
| 3 | 预测 `guess = last_abs × (last_lo⁻¹ × cur_lo)` | 692-696 | "DR" 其实也是 LIO 的 IMU 状态，不独立 |
| 4 | NDT：从 guess 出发 | 755-757 | 结果是 `T_ndt`，分值 `fitness_score` |
| 5 | 算残差 `r = guess⁻¹ × T_ndt`，定融合比例 β | 808-833 | 默认 0.1；收敛前分值 ≥1.5 时 0.5；连续 3 帧残差 <0.5° / 0.05 m 或满 50 帧算收敛 |
| 6 | 单帧跳变检查（只在收敛后） | 844-857 | 平面距离 >0.2 m 或航向 >3° → β=0 |
| 7 | JumpRelock | 858-867 | 采信 β=1；撤回 β=0 且把 guess 改回去 |
| 8 | 一致性守护（只在收敛后） | 872-884 | 冻结 β=0；可能给出回退位姿 |
| 9 | **输出 `T = guess × Exp(β·Log(r))`** | 885 | 回退时直接用回退位姿（892） |
| 10 | 重力约束 | 920-922 | 只转姿态、**不改平移**；修正超 15° 时跳过（1280） |
| 11 | 记状态，更新 `last_abs` / `last_lo` | 937-1000、1083-1085 | |

**几个要记住的事实**

- 每次只注入残差的 10%，所以持续运动时输出比 NDT 解滞后约 10 次 NDT（CLAUDE 5.2 记为 τ≈10 s，"走路时偏 15 cm、停下回 0"）。
- 第 6 步到第 8 步的防护**只在收敛后才生效**。收敛前最多 50 帧，分值 ≥1.5 时每帧按 50% 融合（否则 10%），没有跳变检查和守护，这正是错误初始化能把输出一路带偏的原因（G1）。
- glog 里 `loc using lo guess` 和 `confidence ... t:` 之差是原始残差，实际注入要再乘 β。

**一致性守护**（[loc_guard.cc:52](src/core/localization/lidar_loc/loc_guard.cc#L52)）

- 在窗口内（60 s 或 LIO 行程 5 m，先到先算）比较"输出相对运动"和"LIO 相对运动"，差值就是 NDT 累积注入的修正。
- 超过 0.2 m / 5°（路程 <0.3 m 时 0.1 m）判异常；腿式里程计连续 5 帧反对 LIO 就判 `LIO_SUSPECT`，否则判 `NDT_SUSPECT`。
- `NDT_SUSPECT`：β=0，并把窗口内注入的修正退回。有三个出口：连续 10 帧残差 <0.15 m / 2° 恢复 GOOD；里程计连续 5 帧反对 LIO 时转 `LIO_SUSPECT` 并解冻；JumpRelock 采信或撤回时重置守护，回到 GOOD（[lidar_loc.cc:872-873](src/core/localization/lidar_loc/lidar_loc.cc#L872-L873)）。超过 30 帧未恢复时 `need_reloc=true`。

**JumpRelock**（[loc_guard.cc:219](src/core/localization/lidar_loc/loc_guard.cc#L219)，解决跳变检查锁死）

- 采信条件（全部满足）：被拒累计 5 帧（不要求严格连续：只有未被拒且残差 <0.10 m 的帧才清零，[loc_guard.cc:252-255](src/core/localization/lidar_loc/loc_guard.cc#L252-L255)）；地图系修正量一致（±0.15 m / 2°）；期间 LIO **净位移** ≥0.5 m；最低分 ≥ max(1.2, 0.95×近 50 帧中位数)；修正 ≤1 m / 10°。
- 采信后 5 帧内又被拒 3 帧：撤回，并停用到人工重定位。
- 被拒累计 15 帧（同样口径）或已停用：`need_reloc=true`。

### 2.7 NDT

**实际生效的跟踪参数在 `UpdateGlobalMap`**（[lidar_loc.cc:503-512](src/core/localization/lidar_loc/lidar_loc.cc#L503-L512)）：分辨率 1.0、步长 0.1、最大迭代 4（循环条件是 `>`，实际最多 6 步，CLAUDE 6.2）、epsilon 0.01、4 线程。构造函数里的 `MaximumIterations(20)`、`OulierRatio(0.45)` 会被这里整个替换掉，不生效（见 6.3）。

粗匹配 `pcl_ndt_rough_`：5 m 体素，只有航向搜索用。

| 细节 | 代码 |
|---|---|
| 迭代主循环、线搜索调用 | [ndt_omp_impl.hpp:216](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L216) |
| 线搜索开关（曾被写反） | [ndt_omp_impl.hpp:866](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L866) |
| 线搜索后重算 Hessian | [ndt_omp_impl.hpp:971-973](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L971-L973) |
| 除零保护 | [ndt_omp_impl.hpp:741-742](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L741-L742)、[:910](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L910) |
| `Localize`：结果非有限时按失败处理 | [lidar_loc.cc:1119-1124](src/core/localization/lidar_loc/lidar_loc.cc#L1119-L1124) |
| `Localize`：**分数高低都返回成功** | [lidar_loc.cc:1154-1158](src/core/localization/lidar_loc/lidar_loc.cc#L1154-L1158) |

**分数含义**：`confidence` 是所有点的似然和除以点数，大部分来自地面。各张图正常值差很多（10-23 图中位 1.49，lmw 图 2.4~2.8）。它只说明局部对得上，判断不了位置对不对（E4）。

### 2.8 PGO 和高频输出

```text
定位线程：Align 结果 → PGO::ProcessLidarLoc → 滑窗优化 5 次（激光定位先验 + LIO 相对约束）→ result_
IMU 回调：PGO::ProcessDR → PubResult
            ExtrapolateLocResult：result_ × （DR 在 result_ 时刻到最新时刻的增量）
            PoseSmoother：预测和外推结果按 0.01 混合
            high_freq_output_func_ → tf_callback_ → LocSystem::PublishBaseTF
```

- 代码：[pgo.cc:224](src/core/localization/pose_graph/pgo.cc#L224)、[pgo_impl.cc:230](src/core/localization/pose_graph/pgo_impl.cc#L230)、[pgo.cc:28](src/core/localization/pose_graph/pgo.cc#L28)、[pgo.cc:354](src/core/localization/pose_graph/pgo.cc#L354)。
- 平滑器（[smoother.h:49-102](src/core/localization/pose_graph/smoother.h#L49-L102)）：输入输出差 >2 m 时比例换成 0.2，>5 m 时直接跳过去。
- 噪声参数在 [pgo_impl.h:107-117](src/core/localization/pose_graph/pgo_impl.h#L107-L117) 写死，**yaml 的 `pgo:` 段没有代码读**（6.3）。

### 2.9 初始化和重定位

```text
启动：       SetInitPose(SE3())  → SetExternalPose(yaw_search=false)
/initialpose：ProcessInitialPose → BasePoseToLidar → SetExternalPose(yaw_search=true)
                  ↓
LidarLoc::SetInitialPose：loc_inited_=false
                  ↓ 下一个进 Align 的帧
InitWithFP：yaw_search 且 init_yaw_search_deg>0 → YawSearch；否则 → 一次 Localize
                  ↓
重力约束 → 重置守护 / JumpRelock → 进入快速收敛 → pgo_->Reset()
```

- 代码：[loc_system.cc:160](src/core/system/loc_system.cc#L160)、[lidar_loc.cc:567](src/core/localization/lidar_loc/lidar_loc.cc#L567)、[:407](src/core/localization/lidar_loc/lidar_loc.cc#L407)、[:337](src/core/localization/lidar_loc/lidar_loc.cc#L337)。
- 收到 `/initialpose` 时 `converged_` 还是 true，所以要等下一个关键帧才处理（静止时最多 2 s，[localization.cpp:246](src/core/localization/localization.cpp#L246)）。
- **`init_yaw_search_deg` 现在默认是 0**（`dd7961a`，[default_livox.yaml:192](config/default_livox.yaml#L192)）。CLAUDE.md 4.2 写的"仓库默认仍 15"已过时。
- 开机全局定位在独立包 [src/test/loc_global_init](../test/loc_global_init/README.md)，结果经 `/initialpose` 发进来，不改 lightning。

### 2.10 输出

| 输出 | 频率 | 内容 | 代码 |
|---|---|---|---|
| TF `map->base_link` | ~200 Hz | 躯干 x 轴投影到水平面作航向，z 恒为 0 | [ros_io.cc:139-152](src/core/system/ros_io.cc#L139-L152) |
| TF `base_link->body_link` | ~200 Hz | 躯干实时倾斜 | 同上 |
| `/lightning/registered_scan` | 10 Hz | 去畸变单帧，frame=`mid360_link`，stamp=帧尾时刻，**下游自己按时刻查 TF** | [localization.cpp:193-206](src/core/localization/localization.cpp#L193-L206) |
| `/lightning/loc_status` | 每次激光定位 | JSON：state、drift、need_reloc、relocks 等 | [loc_system.cc:183](src/core/system/loc_system.cc#L183) |
| `/base_link_pose` | | 由 `robot_bringup` 的 `robot_pose_pub` 从 TF 转发，不是 lightning 发的 | [robot_pose_pub.cpp](../robot_bringup/src/robot_pose_pub.cpp) |

---

## 3. 建图模式数据流

入口 [run_slam_online.cc](src/app/run_slam_online.cc) → `SlamSystem`。LIO 和定位模式是同一份代码，但在 ROS 回调里同步跑（[slam.cc:390-391](src/core/system/slam.cc#L390-L391)），每个新关键帧走 [slam.cc:395](src/core/system/slam.cc#L395)：

```text
关键帧 ─┬─ LoopClosing::AddKF（异步）
        │     DetectLoopCandidates：每 20 帧查一次，距离 <20 m、ID 间隔 ≥50
        │     ComputeForCandidate：子图对子图，NDT 10 → 5 → 2 → 1 m；分值 >1.3 才收
        │     loop_4dof：只取 x / y / 航向修正
        │     PoseOptimization → 更新关键帧 OptPose → 回调 g2p5 重绘
        └─ G2P5::PushKeyframe
              RenderFront：逐帧增量画（ResizeMap → Convert3DTo2DScan）
              RenderBack：回环后从空图整张重画

存图 SlamSystem::SaveMap：global.pcd + 分块 + gravity_up.txt + map.pgm / map.yaml
```

| 细节 | 代码 |
|---|---|
| 回环候选 | [loop_closing.cc:101](src/core/loop_closing/loop_closing.cc#L101) |
| 回环匹配、4 自由度 | [loop_closing.cc:173-266](src/core/loop_closing/loop_closing.cc#L173-L266) |
| 3D 转 2D：离地 0.3~1.0 m 记为障碍 | [g2p5.cc:273](src/core/g2p5/g2p5.cc#L273)、[:322-340](src/core/g2p5/g2p5.cc#L322-L340) |
| 地面估计 | [g2p5.cc:434](src/core/g2p5/g2p5.cc#L434) |
| 栅格扩容 | [g2p5_map.cc:54](src/core/g2p5/g2p5_map.cc#L54) |
| 存图 | [slam.cc:202](src/core/system/slam.cc#L202) |

地图原点 = 建图进程启动时的雷达位姿。定位用 3D 分块；2D 栅格只给网页和 Nav2 用，不影响定位。

---

## 4. 问题清单（按数据流顺序）

每条：现象 → 根因 → 处理 → 验证。别处已写清的只留结论，细节看对应的 CLAUDE 章节。

### 4.1 速查表

| 编号 | 问题 | 状态 |
|---|---|---|
| A1 | IMU 断档，快转时地图多层墙 | 已修（建图包 0 断档） |
| A2 | DDS 组播把点云挤上网线，定位跳变 | 已修（实机只核对了网口流量） |
| A3 | LIO 恒滞后 ~0.35 s | 已修 |
| B1 | `height_min` 填正数，静止时位姿漂走 | 已修（Thor 实测，在线或回放未记录） |
| **B2** | **盲区过滤从未生效，40% 机身点进 LIO / NDT** | 已修·实机 |
| B3 | 去重比到上一帧残留 | 已修（随 10-08 部署，无单独验证） |
| C1 | IMU 外参符号不自洽 | 已修 |
| C2 | IMU 单位、DR 重放、缓冲并发 | 已修（代码注释记录） |
| C3 | Orin：LIO 偶尔丢航向 ~8° | **未解决** |
| C4 | 启动时在动：重力歪 ~8°、陀螺零偏错 | **未解决**（用户说先不做） |
| C5 | 孤儿栈抢 CPU，LIO 丢帧、丢航向 | 已修（清理路径未单独验证） |
| D1 | 每帧定位反而漂移 | 已修（回到关键帧定位） |
| D2 | 投影关键帧原地追加，未定义行为 | 已修 |
| D3 | `20 / 180` 整数除法 | 未动 |
| **E1** | **pclomp 线搜索被写反，NDT 越迭代越差** | 已修·离线（和 B2 一起实机部署，单独效果只有离线证据） |
| E2 | 替换 NDT 对象时漏设 epsilon | 已修（随 10-08 部署，无单独验证） |
| E3 | NDT 出 NaN，Sophus abort | 已修（随 10-08 部署，实机 NaN 0 次） |
| E4 | `Localize()` 不看分数；分数判断不了位置 | 上游如此，**未解决** |
| F1 | 静止时 roll 被拉到 −7~−9° | 已修 |
| F2 | 启动收敛慢 | 已修 |
| F3 | 走廊双解 / 导航时被拉偏 | 防护（根因见 B2、E1） |
| F4 | 慢拉守护看不出 | **未解决** |
| F5 | 跳变检查锁死 → JumpRelock，之后仍 NEED RELOC | 部分解决 |
| F6 | 怀疑地图沿走廊被压短 6~8% | **未证实** |
| **G1** | **永远从原点初始化，错了不报** | 绕过（`loc_global_init`，未进自启） |
| G2 | `/initialpose` 航向搜索把准初值带偏 | 绕过（默认关闭） |
| G3 | `/initialpose` 换算不管躯干倾斜 | 绕过（只修了 `loc_global_init` 一侧） |
| G4 | 初始化 6 自由度 NDT 跑偏；与全局搜索差 0.15 m | **未解决** |
| H1 | 扫描摆到 map 系被甩成假障碍 | 已修 |
| H2 | base_link 高度随地图变，地面被当障碍 | 已修 |
| I1 | 回环修正跳动、假倾斜 | 已修·离线 |
| **I2** | **g2p5 扩容错位，2D 栅格多层墙** | 已修（单测通过，已部署 128.146，未用新代码实机建图） |
| I3 | 地图里的残留（站人、机身点） | 未处理 |
| J1 | Thor 编译失败 | 已解决 |
| J2 | 段错误后日志丢失 | 已修 |

### 4.2 传感器输入

**A1 IMU 断档**（CLAUDE 3.1.3）
- 现象：建图 glog 出现 `get abnormal dt`，快转时航向跳几十度，地图多层墙。
- 根因：IMU 没进到 LIO，一次断 0.1~0.3 s。本进程发布 ~1 MB 的 `/map` 时 DDS 接收被拖 0.3~1 s，积压 IMU 一次灌入，队列深度 100 被覆盖。
- 处理（缺一不可）：不绑核；`with_ui:=false`；IMU 队列 1000（[ros_io.cc:21](src/core/system/ros_io.cc#L21)）；装 `60-dds-buffers.conf`。
- 验证：`map500d_0919` 8 分钟建图 0 断档。

**A2 DDS 组播**（CLAUDE 3.2.2）
- 根因：组播下同机进程间的点云也走网线，被交换机限在 ~10 MB/s，定位输入滞后。
- 处理：启动栈前 source `dds_env.sh`（spdp，数据单播）。核对：网口发送 7 MB/s → 72 KB/s。

**A3 LIO 恒滞后**（CLAUDE 3.2.4）
- 根因：IMU 晚到时 `SyncPackages` 失败，点云留在缓冲里；之后每来一帧仍只处理一帧，积压永远消不掉。
- 处理：把就绪的积压帧补跑完（[localization.cpp:222-237](src/core/localization/localization.cpp#L222-L237)）。建图路径没有这个循环（6.5）。

### 4.3 预处理

**B1 `height_min` 填正数**（CLAUDE 3.1.1）
- 现象：静止时位姿匀速漂走，曾漂到 z≈1158 m。
- 根因：填了 1.1，而地面在雷达系 z≈−1.24，每帧 20000 点被裁到 20 点，LIO 只剩 IMU 推算。
- 处理：改 −2.0（[default_livox.yaml:235](config/default_livox.yaml#L235)）。验证：每帧恢复约 5000 点，ESKF 拒绝次数 17 → 0。yaml 注释记为 09-17 Thor 实测，没写是在线运行还是回放。

**B2 盲区过滤从未生效**（CLAUDE 3.2.9 根因 1，**定位拉偏的主因**）
- 根因：`a || b || c && 距离 > blind` 少一层括号，`&&` 只和 z 那项结合。上游就有这个 bug（CLAUDE 6.2）。MID360 打到正下方 0.25 m 内的机身，每帧约 4000 / 10000 点进了 LIO 和 NDT。
- 影响：
  - NDT：机身点随雷达走，把目标函数拉歪。初始化那帧 6 自由度 NDT 的全局最优在 1.8 m 外。
  - LIO：机身点在机体系里不动，LIO 少算位移，第一趟走廊 6 m 少算 0.24 m（4%）。
- 处理：补括号（[pointcloud_preprocess.cc:74-78](src/core/lio/pointcloud_preprocess.cc#L74-L78)）；`blind 0.1 → 0.4`（0.25~0.6 m 实测没有点）。
- 验证：0930b 离线，线上配置全程 ≤2.3 cm（+20 s 刚初始化时 5.5 cm），修复前同配置偏 0.4~0.6 m；无跳变检查的 09-30 配置在 +760 / +950 s 从 1.9 m 降到 0；LIO 第一趟误差 4% → 0.8%。128.146 实机导航 1 h / 483 m，有效激光核对 27 次全部 0~4.2 cm，守护全程 GOOD，跳变检查 0 次（这是 B2、E1 等修复一起部署的结果）。
- 同类现象：10-06 在原点重启也偏 0.33 m（CLAUDE 4.2），CLAUDE.md 没写当天是否录了包；查明根因的是 0930b 里同类的 0.42 m。
- 遗留：旧地图是带 bug 建的，沿轨迹有一串机身点，目前不影响定位，重建图时消失。112.70 没有部署这个修复（CLAUDE 4.1）。

**B3 去重比到残留**（CLAUDE 3.2.9）：`point_filter_num > 1` 时 `cloud_full_[i-1]` 没被写过，是上一帧的数据。改为和 `msg->points[i-1]` 比（[pointcloud_preprocess.cc:73](src/core/lio/pointcloud_preprocess.cc#L73)）。

### 4.4 LIO

**C1 外参符号**（CLAUDE 3.1.2）：`extrinsic_T` 只对 x 取了负号。改为三个分量都取负 `[-0.011, -0.02329, 0.04412]`（[default_livox.yaml:42](config/default_livox.yaml#L42)）。

**C2 几处 LIO 内部修正**（CLAUDE.md 没有单独记录，依据是代码注释，实测情况未知）
- 加计单位：MID360 输出 g，重力是 m/s²，DR 分支要乘同一个系数（[laser_mapping.cc:160-162](src/core/lio/laser_mapping.cc#L160-L162)）。
- DR 重放起点：原来从最后一条 IMU 的时间起算，这一段被重复积分，DR / TF 时间戳偶发倒退；改从 `lidar_end_time` 起算（[laser_mapping.cc:323-336](src/core/lio/laser_mapping.cc#L323-L336)）。
- `imu_buffer_` 跨线程：`SyncPackages` 和 `ProcessIMU` 加锁，避免 deque 并发未定义行为（[laser_mapping.cc:503-505](src/core/lio/laser_mapping.cc#L503-L505)）。

**C3 Orin：LIO 偶尔丢航向 ~8°**（CLAUDE 4.13，**未解决**）
- 现象：10-25 16:15 那趟 LIO 比机身 IMU 少转 ~8°，发生在远端 x≈8~10 m 直走 + 小幅摆头的 12 s，不是大转向时。同图 13:39 那趟同一区域来回 24 m / 2637° 只差 2.3°，所以不是每次都有。
- NDT 跟着 LIO 一起偏，残差很小，守护看不出来。这次 LIO 没丢帧，和 C5 不同。
- 同一趟之后在远端原地转一圈多时，LIO 位置还游走了 ~2 m（CLAUDE 4.1）。
- 比较时注意：腿式里程计航向静止时也会跳 5~16°，只能在静止段之间比；转动中比较会被两路采样时刻差污染，出现 ±40° 假跳变。
- 下一步：`r050_1025_2154_livox` 是 21:54 录的，不含 16:2x 这段。先查包里有没有发生丢航向，有才能离线复现。一个待验证的方向见 6.6。

**C4 启动时在动**（CLAUDE 4.14 和 4.2，**未解决，用户说先不做**）
- 现象：10-24 切图时 G1 在挪步，LIO 重力初始化歪 ~8°，`gravity_constrain` 把倾角带进定位输出和 TF，前方地面（1.2 m 处高 0.15 m）被标成障碍，满屏噪点、collision ahead。10-27 16:11 重启时机器人被搬动，陀螺零偏 1.3 rad/s，整次作废。
- 根因：[IMUInit](src/core/lio/imu_processing.hpp#L129-L187) 直接取约 20 条 IMU（`max_init_count_` 按 IMU 条数算，200 Hz 下只有 0.1~0.2 s）的加计和陀螺均值，不判断是否静止。窗口这么短，挪步时很容易歪（窗口长度的影响是读代码推断，没有单独测过）。
- 临时办法：站稳几秒再启动 / 切定位。
- 拟定修法：IMU 静止时才对齐重力；LIO 和 NDT 倾角长期不一致时停用重力约束。
- 别误判：建图时 `floor is not horizontal` 是雷达自身安装俯仰，不是地图斜。

**C5 孤儿栈抢 CPU**（CLAUDE 3.7.2）
- 现象：原地转时 LIO 航向丢 ~20°，run_loc 丢帧，负载 20 → 35。
- 根因：systemctl 停不掉容器里的子 launch，旧导航栈和新栈同名并存。
- 处理：`g1_docker.sh service-stop` 自动清残留。这条清理路径实机没有单独验证。

**观察（未查证）**：行走时相邻定位帧的航向交替摆约 ±5°，LIO 和 NDT 同步摆，推测是雷达所在上身随步态扭转（CLAUDE 3.2.9）。

### 4.5 NDT 输入

**D1 每帧定位反而漂**（CLAUDE 3.2.3）：`loc_on_kf: false` 时 NDT 沿行进方向系统性落后 0.13 m，高频融合后累积 7.6 m / 62°；`true` 同数据 1.3 m / 7°。保持只在关键帧定位。（这是修 B2 之前的数据。）

**D2 投影关键帧的未定义行为**（CLAUDE 3.2.6）
- 根因：原实现在 `scan_undistort_` 上原地追加，而关键帧和它共用点云。当前帧是新关键帧时一边遍历自身一边 `push_back`，还会把投影点永久留在关键帧里。
- 处理：在副本上投影并跳过自身（[laser_mapping.cc:358](src/core/lio/laser_mapping.cc#L358)、[:899](src/core/lio/laser_mapping.cc#L899)），加开关 `loc_input.proj_kfs`。

**D3 整数除法**（CLAUDE 4.11，未动）：[laser_mapping.cc:420](src/core/lio/laser_mapping.cc#L420) 的 `20 / 180 * M_PI` 恒为 0，投影关键帧只按 3 m 更新，原地转不更新。修它会改关键帧策略，所以没动。

### 4.6 NDT

**E1 线搜索被写反**（CLAUDE 3.2.9 根因 2，**放大器**）
- 根因：`interval_converged = (step_max - step_min) > 0`（PCL 旧版 bug，1.12 改成 `< 0`），More-Thuente 线搜索一次都不跑，每步沿牛顿方向盲走，不检查得分升降。初值偏 0.3 m 以上、Hessian 不定时（走廊轴向曲率只有横向的 1/3~1/6），NDT 越迭代得分越低，沿走廊走出 0.6 m。
- 证据：导出输入复算，出错帧初值得分 1.5~1.8，NDT 结果 1.07~1.47，激光最优 1.7~2.0。
- 处理：改回 `< 0`（[ndt_omp_impl.hpp:866](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L866)）；线搜索后重算 Hessian（[:971](src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L971)）。
- 验证（离线回放）：故意给错初值（1.36 m / 10°、0.85 m / 15°），新版 18 / 10 帧收敛，旧版 50 帧内不收敛 / 44 帧。同一个包只修盲区、NDT 用旧版也准，所以 E1 的单独效果只有这组离线证据。
- 代价：128.146 上 NDT 中位 38 ms、p90 91 ms（旧版 29~34、36~37 ms），跟踪只在关键帧跑，不影响实时性。

**E2 漏设 epsilon**（CLAUDE 3.2.9）：`UpdateGlobalMap` 换对象时没设，默认 0.1，线搜索下限也跟着变大。补 `setTransformationEpsilon(0.01)`（[lidar_loc.cc:511](src/core/localization/lidar_loc/lidar_loc.cc#L511)）。

**E3 NaN 导致进程 abort**（CLAUDE 3.2.9）：开了线搜索后 `a_t == a_l` 会除零，NaN 位姿交给 Sophus 直接 abort。补 PCL 1.12 的两处保护，`a_t` 非有限时退回 `step_min`，`Localize` 结果非有限按失败处理。

**E4 `Localize()` 不看分数；分数判断不了位置**（CLAUDE 4.2、6.2，**未解决**）
- [lidar_loc.cc:1154-1158](src/core/localization/lidar_loc/lidar_loc.cc#L1154-L1158) 两个分支都是 `true`。这是上游写法（issue #127）。
- 10-27 实测：错解 NDT 分 2.0~2.5，高于初始化门限 1.8。去地面后 10 cm 吻合：真值 0.41，错解 0.08。所以**只加分数门限解决不了**，比较要用去地面后的吻合率。
- 上游还注释掉了退化检测和 DR 多初值比较（CLAUDE 6.2）。

### 4.7 融合和防护

**F1 静止时 roll 被拉歪**（CLAUDE 3.2.1）：G1 站立处遮挡多，6 自由度 NDT 在倾斜方向退化。加 `gravity_constrain`，用 LIO 重力约束 roll / pitch，保留航向和平移（[lidar_loc.cc:1268](src/core/localization/lidar_loc/lidar_loc.cc#L1268)）。副作用见 C4、G4。

**F2 启动收敛慢**（CLAUDE 3.2.3）：加 `fast_converge_*`：分值 ≥1.5 时按 0.5 融合，连续 3 次残差够小后恢复 0.1（[lidar_loc.cc:808-833](src/core/localization/lidar_loc/lidar_loc.cc#L808-L833)）。副作用见 G1。

**F3 走廊双解 / 导航时被拉偏**（CLAUDE 3.2.6、3.2.8，防护）
- 现象：回到原点时输出偏 1.9 m / 19°，glog 无告警，分值仍有 1.96；新图走廊导航时被拉 1.46 m、2.2 m。LIO 85 分钟回起点只差 9 cm，所以漂移主要来自地图修正（LIO 单趟沿走廊也少算约 4%，见 B2）。
- 旧图走廊尽头双解：纵向最优解在 x≈−4.5 和 −5.0 之间跳。该图行走区有大量现场已不存在的点团，只有一面长直墙约束纵向。
- 10-06 又出现两次：10:56 守护没报（F4）；14:23 被拉偏 ~0.2 m，守护冻结并回退 0.19 m，之后一直 NEED RELOC。
- 处理（当时没找到根因，只加防护）：一致性守护（冻结 + 回退）、单帧跳变检查、`/initialpose` 重定位、`/lightning/loc_status`。
- 验证：0930b 离线末帧误差：只告警 0.36 m，冻结 + 回退 0.06 m。0930b 复现的拉偏后来查明根因是 B2 + E1；10-06 的两次没有原始数据，修复后实机未再出现，只是按同因处理。`/initialpose`：10-24 Orin 上初始化错（横滚 −40°、吻合 0.47），前端重定位后吻合 0.948。
- 别再试：早期里程计阈值太紧，冻结 / 解冻来回切约 100 次；现在的阈值（0.15 m + 15%×行程、10°、连续 5 帧）按实测定。

**F4 守护的老问题**（CLAUDE 4.1，**未解决**）
- 慢拉发现不了：10-06 第一次，每个 60 s 窗口增量都 <0.2 m，守护没报，实际偏 0.25 m。
- 冻结后有三个出口：残差回落；里程计持续反对 LIO 转 `LIO_SUSPECT`；JumpRelock 采信或撤回时重置守护。都不满足就一直冻结，只能人工重定位。

**F5 跳变检查锁死**（CLAUDE 4.1，**部分解决**）
- 现象：偏差超过 0.2 m 后所有正确修正都被拒，输出只跟 LIO。Orin 上 10-23 偏 0.55 m 锁 25 min，10-24 偏 0.5 m 锁到结束，守护全程 GOOD。
- 处理：`JumpRelock`（2.6）。离线复算 16 段 glog：两次锁死都解除且验证通过，静止 / 原地转的歧义都不解除。gtest 23/23。10-24 部署 Orin 30524。
- **部署后仍出现两次**：
  - 10-25 16:2x：回程一次转向后 LIO 丢航向 ~4°，relock 采信过一次 0.49 m；停到原点附近后 NDT 持续要 0.5 m / 4°，被拒 200 多次。输出和真值差 1.2 m / 7°。
  - 10-25 21:5x NEED RELOC：被拒的是平移 0.25~0.45 m、航向 <2°。跳变门限比较的是同一帧，不是时间错位。
- 两次都没查清：16:2x CLAUDE 指向 C3，21:5x 疑与未证实的 F6 有关。另外 CLAUDE 4.13 说丢 ~8°、发生在直走摆头时、NDT 残差很小，4.1 说丢 ~4°、发生在转向后、残差升到 4°，时机和幅度都对不上，要看 10-25 16:2x 的 glog。
- **放大门限不能解决**：16:2x 那次 NDT 稳定要拉去的位置离真值 1.6 m / 11°，比当时输出还远，门限拦下是对的：初值偏 1 m 以上时，原点这片约束弱的区域 NDT 自己就收敛到错处。要先查 C3、F6。

**F6 地图沿走廊被压短 6~8%**（CLAUDE 4.15，**未证实**）
- 依据：静止段之间 NDT 测得 4.96 / 5.25 m，LIO 多 8.5% / 7.4%，腿式里程计多 4.5% / 6.6%。两路独立里程计都比 NDT 长。
- 验证方法：`scan_vs_map.py` 看偏差是否随离原点距离线性增长，脚本已拷到 Orin 但 ssh 断开没跑成。

### 4.8 初始化和重定位

**G1 永远从原点初始化**（CLAUDE 3.2.7、4.2，**绕过**）
- 根因：[run_loc_online.cc:72](src/app/run_loc_online.cc#L72) 写死 `SE3()`；`Localize` 不看分数（E4）；收敛前没有防护（2.6）。NDT 从原点爬坡的收敛范围约一个体素、航向十几度。
- 实例：112.70 走到离原点 ~5 m 处点了前端"定位"，输出偏 ~4 m / 12°；10-24 Orin 部署时不在原点，初始化到横滚 −40°、吻合 0.47，用 `/initialpose` 恢复到 0.948；10-27 Orin 真值离原点 2.4 m / 78°，两次都错。
- 处理：独立包 `loc_global_init`。叠 10 帧静止点云 → 2D 俯视 FFT 全图粗搜 → 3D 体素精搜 → 第一名 ≥0.35 且第二名 ≤0.85× → 差 >0.3 m / 5° 才发 `/initialpose`。
- 验证：0930b 9 个静止时刻全部找对；Orin 实机原点错 5.7 m / 104°、6.56 m 都纠正了。Orin 上搜索 11~14 s。
- 还没做：进开机自启；`need_reloc` 自动触发；前端显示"初始化中"。纠正之前位姿是错的，不能发导航目标；Orin 上这段约 13~20 s（采集 ~1 s + 搜索 11~14 s + 收敛 1.3~4.5 s）。
- 防呆也没做：前端"定位"按钮（`ModeSet("localization")`）在已定位时也会重启定位，同样从原点初始化（CLAUDE 2.3）。
- 副作用：错误初始化后 PGO 刷屏 `Cholesky failure`，不是根因（CLAUDE 3.2.7）。
- 不要用：只看"候选点附近有没有地图点"的全局搜索（会被密集区骗）；原点 ±1 m / ±30° 铺候选（覆盖不到，还会被粗匹配带偏）。

**G2 `/initialpose` 航向搜索把准初值带偏**（CLAUDE 4.2）：YawSearch 的粗匹配（5 m 体素）把准初值带到 1 m 外，3 次落在同一处。现在默认 `init_yaw_search_deg: 0`，代价是前端拖位姿时航向要拖准，而且没了分数门限（6.1）。上游本来就注释掉了 `YawSearch`（#123，会选错角度），我们只在 `/initialpose` 用。10-24 试过每个航向直接做精匹配，用户叫停，代码已还原。

**G3 `/initialpose` 不管躯干倾斜**（CLAUDE 4.2，只绕过）：[BasePoseToLidar](src/core/system/ros_io.cc#L155-L162) 用纯航向算雷达位置，前倾 ~4° 时雷达差 0.09 m。`loc_global_init` 发送前做了补偿（`base_pose_for_lightning`）；**前端拖位姿这条路没修**。

**G4 初始化 NDT 跑偏；和全局搜索差 0.15 m**（CLAUDE 4.2，**未解决**）
- 10-27 15:3x：`/initialpose` 后沿走廊差 0.24 m，静止时不纠正。原因是初始化那次 6 自由度 NDT 横滚跑到 −7°、平移挪 0.31 m，而重力约束只改姿态不改平移。当时机器人是吊着的，可能有吊装的份。
- 16:14 落地后仍差 0.15 m：lightning 的 NDT 最优和"点到最近地图点"剖面谷底差 0.15~0.2 m，是两种度量的分歧（或 F6 地图比例）。判谁对要卷尺量真值。
- 原点附近本身约束弱：16:23 在原点附近静止重启，x 剖面谷底宽、吻合 0.555（别处 0.63~0.70），不比别处准。
- 修法：15:3x 那 0.24 m 可以在初始化 NDT 时锁住横滚 / 俯仰（方案 B，要改 C++ 核心）。16:14 的 0.15 m 改初始化消不掉（CLAUDE 4.2）。

### 4.9 输出

**H1 扫描被甩成假障碍**（CLAUDE 2.5）：用外推位姿把扫描摆到 map 系，差 0.1~0.5 s，转向时墙点被甩成假障碍。改为发雷达系 + 帧尾时刻，下游按时刻查 TF（[localization.cpp:187-205](src/core/localization/localization.cpp#L187-L205)）。

**H2 base_link 高度**（代码注释）：固定 `map_z_offset` 依赖建图起点高度，每张图不同（实测某图偏 0.19 m，整片地面被 costmap 当障碍）。改为 base_link 贴地、z 恒为 0（[ros_io.cc:144-147](src/core/system/ros_io.cc#L144-L147)）。

### 4.10 建图后端

**I1 回环跳动、假倾斜**（CLAUDE 3.1.4；现象的数值来自 [default_livox.yaml:93](config/default_livox.yaml#L93)、[:96](config/default_livox.yaml#L96) 的注释）
- 单帧做回环源时修正在 0.7~2 m 间跳；6 自由度回环边带 1~2.5° 假倾斜，整段被抬高 ~1 m。
- 处理：`src_submap_range: 20`，`loop_4dof: true`（[loop_closing.cc:249-259](src/core/loop_closing/loop_closing.cc#L249-L259)）。
- 验证：`map500d_0919` 离线回环 43 → 75 个，离群 2 → 0，平均修正 0.07 m / 0.7°。

**I2 g2p5 扩容错位**（CLAUDE 3.1.7）
- 现象：2D 栅格远处墙相对 3D 偏 0.3~0.7 m，多层墙，整体像转了 1.25°；3D 是单层墙。
- 根因：旧内容按整块子网格（0.8 m）搬移，新原点只对齐 0.05 m，每次扩容错位最多 0.4 m，叠加成多层墙。包里 11 次扩容的预测错位和实测一致到 5 cm。
- 处理：新原点向外扩到和旧原点差整数个子网格（[g2p5_map.cc:60-65](src/core/g2p5/g2p5_map.cc#L60-L65)）。
- 验证：`test_g2p5_map` 旧代码失败、新代码通过；10-08 部署 128.146 后在机器上跑也通过。**还没有用新代码实机建过图**。用旧代码建的图 `map.pgm` 仍是错的，影响网页、Nav2 global 静态层和禁行区底图，要重建图（坐标系会变，点位要重标）或从 `global.pcd` 重生成。

**I3 地图残留**（CLAUDE 4.17、3.2.9，未处理）：地图 1792742282012 的起点身后有一块实时传感器看不到的障碍（疑似建图时站了人），导致 `Start occupied`。之后换过两次图，新图有没有同类残留没有记录。建图时起点周围别站人。

### 4.11 构建和运行

**J1 Thor 编译失败**（CLAUDE 3.1.5）：pip 往 `~/.local` 装了 setuptools 79，livox egg 构建报错。编译前 `export PYTHONNOUSERSITE=1`。

**J2 段错误后日志丢失**（CLAUDE 3.2.5）：glog 默认缓冲最长 30 s。`FLAGS_logbuflevel = -1`（[run_loc_online.cc:56](src/app/run_loc_online.cc#L56)），日志放到 `/opt/G1/logs/glog`；另加信号处理打印原始调用栈。

**其他注意**：运行时不要 `colcon build` lightning（.so 被原地覆盖）；`run_loc_offline` 退出时会往地图目录写动态图层，回放要用地图拷贝。

---

## 5. 还没解决的问题（建议的处理顺序）

| 顺序 | 问题 | 下一步 |
|---|---|---|
| 1 | G1 初始化 | `loc_global_init` 进开机自启和 `robot_bringup`；前端显示"初始化中"；`ModeSet` 已定位时不重启 |
| 2 | C3 LIO 丢航向 | 先查 `r050_1025_2154_livox`（21:54 录，不含 16:2x）里有没有丢航向，有就离线复现（6.6 是其中一个方向） |
| 3 | F6 地图比例 | 跑 `scan_vs_map.py`，或卷尺量一段真值；跑完删 Orin 上的 `/opt/G1/scalechk_tmp` |
| 4 | F5 NEED RELOC | 依赖 2、3 的结论，不要先放大门限 |
| 5 | G4 初始化跑偏 | 初始化 NDT 锁横滚 / 俯仰（方案 B），改 [run_loc_online.cc:72](src/app/run_loc_online.cc#L72) 和 `lidar_loc.cc` 初始化分支 |
| 6 | C4 启动时在动 | 用户说先不做；目前靠站稳再启动 |
| 7 | F4 慢拉 | 没有方案 |
| 8 | I2 收尾 | 用新代码实机建一次图确认；在用地图的 `map.pgm` 要重建或从 `global.pcd` 重生成 |
| 9 | E4 判定依据 | 要判断初始化对不对，用去地面后的吻合率，不能只加分数门限 |
| 10 | G3 前端拖位姿 | `BasePoseToLidar` 这条路还没补偿躯干倾斜 |
| 11 | I3 地图残留 | 核对在用地图有没有同类残留；建图时起点周围别站人 |
| 12 | D3 整数除法 | 修它会改关键帧策略，要先评估，暂未动 |

---

## 6. 读代码看到的问题（未验证）

这一节是 11-03 写本文时读代码发现的，**没有实测过**，影响程度是推断，用之前先核实。

### 6.1 `/initialpose` 现在没有分数门限
`init_yaw_search_deg` 改成 0 后，[InitWithFP](src/core/localization/lidar_loc/lidar_loc.cc#L415-L420) 走 `Localize` 分支，而它不看分数（E4）。所以前端拖一个错位姿也会被直接接受；`min_init_confidence` 只在 `YawSearch` 里生效。[lidar_loc.cc:635-638](src/core/localization/lidar_loc/lidar_loc.cc#L635-L638) 的"重试下一帧"也基本走不到了。

### 6.2 看起来有、其实不起作用的逻辑
- **静止不匹配**：[lidar_loc.cc:602](src/core/localization/lidar_loc/lidar_loc.cc#L602) 依赖 `is_parking_`，但给 DR 状态赋值的代码已注释（[localization.cpp:335-342](src/core/localization/localization.cpp#L335-L342)），这条路径走不到。静止时照样每 2 s 跑一次 NDT，`enable_parking_static` 没有作用。
- **定位状态**：`match_fail_count_` 只有 `Localize` 返回 false 时才增加，而它只在目标为空或结果 NaN 时返回 false，所以 `status_` 基本恒为 GOOD。判断定位好坏不能看它，要看守护状态。
- **上次位姿恢复**：跟踪帧走到 Align 末尾时都写 `./data/recover_pose.txt`（[:1052](src/core/localization/lidar_loc/lidar_loc.cc#L1052)），启动时读回来作功能点（[:204-216](src/core/localization/lidar_loc/lidar_loc.cc#L204-L216)）。但启动给了外部位姿，且 `Localize` 必定成功，这个功能点用不上。CLAUDE 4.2 的待做项"用上次位姿初始化"可以从这里接。路径是相对当前目录的，机器上是否写得进去没核实。
- **`maps.*` 分块**：单块 100 m（[tiled_map.h:51](src/core/maps/tiled_map.h#L51)），加载曼哈顿距离 ≤2 的所有块，最多 13 块（[tiled_map.cc:289-291](src/core/maps/tiled_map.cc#L289-L291)、[default_livox.yaml:203](config/default_livox.yaml#L203)），室内图基本一次全载入，启动后地图更新线程几乎不再触发。

### 6.3 yaml 里改了不生效的键
下面这些键在 C++ 和 launch 里都搜不到读取代码（按键名全文搜索 `src/` 和 `launch/`，已排除注释行）：

| 段 | 键 |
|---|---|
| `pgo` | **整段**。噪声和 outlier 的实际值在 `PGOImpl::Options`（[pgo_impl.h:107-117](src/core/localization/pose_graph/pgo_impl.h#L107-L117)）；[options.cc:49-64](src/common/options.cc#L49-L64) 的 `pgo::` 里只有 `pgo_smooth_factor` 被用到。代码值和 yaml 不一致，如 `lidar_loc_outlier_th` yaml 5.0、代码 30.0 |
| `ui` | 整段 |
| `roi` | `range_max`、`range_min`（只有 `height_*` 生效） |
| `lidar_loc` | `filter_z_*`、`filter_intensity_*`、`update_err_*`、`enable_dynamic_polygon` |
| `system` | `pub_tf`、`evaluation` |
| `fasterlio` | `extrinsic_est_en` |
| `common` | `dataset` |

另外 `fasterlio.proj_kfs` 只在已注释的判断里用过（CLAUDE 6.2），`LidarLoc` 构造函数里的 NDT 参数会被 `UpdateGlobalMap` 覆盖（2.7）。

### 6.4 2D 栅格：地面检测失败时用不带倾斜的平面
[g2p5.cc:276-278](src/core/g2p5/g2p5.cc#L276-L278) 检测失败时退回 `(0, 0, 1, -floor_height)`，而点云是雷达系的（[:322](src/core/g2p5/g2p5.cc#L322)）。雷达相对地面倾斜 7° 时，5 m 外高度差约 0.6 m：抬高一侧的地面会落进 0.3~1.0 m 的障碍带被误标；压低一侧的矮障碍可能掉出障碍带而漏标。

判定门限是法向 z 分量 ≥0.99（约 8.1°，[:466](src/core/g2p5/g2p5.cc#L466)），和 G1 的倾斜很接近；PCL 也不规范法向方向（开发机 PCL 1.12 的 `sac_model_plane.hpp`，叉积和 `optimizeModelCoefficients` 的特征向量都没有翻转），朝下时同样会判失败。可以先在建图 glog 里统计 `floor is not horizontal` 的占比。

### 6.5 建图路径没有补跑积压帧
A3 的循环只在定位路径（`HasPendingScan` 只有 [localization.cpp:234](src/core/localization/localization.cpp#L234) 调用）。建图路径每次回调只 `Run()` 一次（[slam.cc:390-391](src/core/system/slam.cc#L390-L391)），理论上同样可能恒滞后。

### 6.6 NDT 输入有接近一半来自 LIO 投影（C3 的一个排查方向）
修 B2 后当前帧估计约 6000 点（10000 点去掉 40%），历史关键帧最多 5×1001 点，后者全靠 LIO 相对位姿摆放。这可能和 C3 的"NDT 跟着 LIO 一起偏、残差很小"有关。

反面证据：0930b 上当前帧和投影关键帧各自的最优位姿只差 0.09 m / 0.3°，开关都准（CLAUDE 3.2.9、4.11），但那不是 Orin 的数据。验证方法：在 `r050_1025_2154_livox` 上对比 `loc_input.proj_kfs` 开和关，前提是包里有丢航向（见 C3）。

### 6.7 其他
- 空点云：[pointcloud_preprocess.cc:46](src/core/lio/pointcloud_preprocess.cc#L46) `point_num == 0` 时 `plsize - 1` 转成极大的 size_t，`vector` 构造会抛异常。上游就有，没有观察到触发。
- `SlamSystem::SaveMap` 不等 g2p5 后台重绘完成就取栅格，回环后马上存图可能存到旧位姿画的图（CLAUDE 3.1.7 已记）。

---

## 7. 调试索引

### 7.1 glog 关键字 → 代码

| 关键字 | 位置 | 含义 |
|---|---|---|
| `sync failed` / `sync package failed` | [laser_mapping.cc:543](src/core/lio/laser_mapping.cc#L543)、[:179](src/core/lio/laser_mapping.cc#L179) | IMU 还没覆盖帧尾，下帧补跑，不等于丢包 |
| `exceeds largest size` | [async_message_process.h:132](src/core/system/async_message_process.h#L132) | 真的丢帧了 |
| `LIO state:` | [laser_mapping.cc:343](src/core/lio/laser_mapping.cc#L343) | LIO 位姿、航向、重力 |
| `imu init done` | [imu_processing.hpp:361](src/core/lio/imu_processing.hpp#L361) | 看陀螺零偏和重力，查 C4 |
| `loc from:` → `confidence:` | [lidar_loc.cc:1097](src/core/localization/lidar_loc/lidar_loc.cc#L1097)、[:1193](src/core/localization/lidar_loc/lidar_loc.cc#L1193) | 两行的时间差是 NDT 耗时 |
| `loc using lo guess:` | [lidar_loc.cc:703](src/core/localization/lidar_loc/lidar_loc.cc#L703) | 预测位姿 |
| `fast converge #` | [lidar_loc.cc:822](src/core/localization/lidar_loc/lidar_loc.cc#L822) | 快速收敛阶段 |
| `ndt jump rejected` | [lidar_loc.cc:853](src/core/localization/lidar_loc/lidar_loc.cc#L853) | 单帧跳变被拒 |
| `ndt jump relock` | [loc_guard.cc:311](src/core/localization/lidar_loc/loc_guard.cc#L311) | 锁死解除 / 撤回 |
| `loc guard:` | [loc_guard.cc:154](src/core/localization/lidar_loc/loc_guard.cc#L154) | 守护状态切换 |
| `loc guard frame:` | [loc_guard.cc:196](src/core/localization/lidar_loc/loc_guard.cc#L196) | 每帧 lo / out / odom / drift / res |
| `gravity constrain(` | [lidar_loc.cc:1288](src/core/localization/lidar_loc/lidar_loc.cc#L1288) | 重力约束修正量；超限时打 `too large, skip` |
| `relocalize from /initialpose` | [loc_system.cc:178](src/core/system/loc_system.cc#L178) | 收到重定位 |
| `floor is not horizontal` | [g2p5.cc:467](src/core/g2p5/g2p5.cc#L467) | 建图地面检测失败 |

### 7.2 诊断开关和工具

| 用途 | 方法 |
|---|---|
| 看 NDT 约束强弱 | `lidar_loc.log_ndt_hessian: true`，glog 关键字 `ndt hess:` |
| 导出 NDT 输入复算 | `lidar_loc.ndt_dump_dir: <目录>`（[lidar_loc.cc:760](src/core/localization/lidar_loc/lidar_loc.cc#L760)） |
| 注入偏差做 A/B | `run_loc_offline --inject_ndt_bias "bx by t0 t1"` |
| 录包 | [tools/field_test/record_nav_bag.sh](../../tools/field_test/record_nav_bag.sh) `--loc` |
| 离线复算 JumpRelock | [tools/loc_debug/sim_relock.py](../../tools/loc_debug/sim_relock.py) |
| 单测 | [test/test_loc_guard.cc](test/test_loc_guard.cc)、[test/test_g2p5_map.cc](test/test_g2p5_map.cc)。[test/test_g1_g2p5_config.py](test/test_g1_g2p5_config.py) 有 3 个早已存在的失败（URDF 关节已改名 `body_to_mid360_joint`，CLAUDE 4.11），不是新问题 |
| 激光核对、全图搜索 | CLAUDE 5.2；入库版 `src/test/loc_global_init/.../bev_search.py` |

---

## 8. 我们改过什么（相对上游）

上游事实对照的是 `1325fed`（CLAUDE 6.2）；`40c262a` 是把工作区整体入库的提交，09 月的改动（A1、A3、B1、C1、D1、F1、F2、H、I1、J2 等）都在里面，无法按提交拆开。

| 提交 | 日期 | 内容 |
|---|---|---|
| `40c262a` | 09-28 | 工作区入库，含 09 月的修改 |
| `530308d` | 09-30 | 一致性守护、`/initialpose`、`/odom` 接入、投影关键帧修正、单测 |
| `f7c5f85` | 09-30 | 单帧跳变检查 |
| `1e3cdfc` | 10-08 | **B2 盲区 + E1 线搜索**（定位拉偏的根因修复） |
| `f479f58` | 10-08 | **I2 g2p5 扩容** |
| `78c542e` | 10-26 | JumpRelock |
| `241bbd4` | 10-27 | launch 支持 `params_overlay` |
| `dd7961a` | 11-02 | `init_yaw_search_deg` 默认 0 |

**相关文档**：[CLAUDE.md](../../CLAUDE.md) 3.1、3.2、4.1、4.2、4.13~4.15、5.2、6.2；CLAUDE 6.4 还列了两份在线文档（Lightning-LM 数据流详解、G1 定位错题集），写于本文之前，和代码不一致时以代码为准。
