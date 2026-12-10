# SLAM、状态估计与 C++/ROS2 工程技术复盘笔记

> 适用范围：2D/3D LiDAR-Inertial SLAM、多传感器融合定位、系统稳定性监控、C++ 底层开发及 ROS 1 / ROS 2 工程实践。

---

## 一、核心技术薄弱点总览（六大专题自查）

当前工程能力偏向**开源 SLAM 框架部署与参数调试**，在**底层数学原理、源码级优化、定量评测体系以及 C++/ROS 底层机制**方面仍存在明确短板，需要按以下六个专题重点补齐：

| 技术专题 | 当前掌握度 | 核心短板与重点攻克方向 |
| :--- | :---: | :--- |
| **1. SLAM 建图与定位 Pipeline** | 🟠 偏弱 | 3D 建图流程因果顺序易颠倒（先去畸变后预测）；缺少后端优化、回环检测与局部地图管理全局视角。 |
| **2. 状态估计与卡尔曼滤波（EKF/ESKF）** | 🔴 薄弱 | 容易混淆预测/观测更新方向、混淆手调参数 `Q/R` 与递推量 `P/K`；对 ESKF 流形误差状态本质与震荡调参不熟。 |
| **3. 退化检测、打滑与多源融合仲裁** | 🔴 薄弱 | 忽视匀速直行加速度为零的惯导物理特性；缺少基于 Hessian 特征值的退化度检测与残差卡方检验思路。 |
| **4. 定位精度评测与工程量化指标** | 🟠 偏弱 | 易混淆导航控制到点精度与 SLAM 定位本身精度；缺少实测量化数据习惯（地图体积、传感器标准帧率、APE/RPE）。 |
| **5. C++ 底层与面向对象/内存模型** | 🔴 薄弱 | 纯虚函数 `= 0` 与 `= default` 易混；智能指针控制块与引用计数机制记忆不牢；深浅拷贝与传参方式混淆。 |
| **6. ROS 1 / ROS 2 底层架构与并发** | 🟠 偏弱 | 对 `shared_from_this()` 与进程/Node 作用域理解混乱；缺少对 ROS 1 与 ROS 2 底层通信、QoS 及生命周期差异的认知。 |

### 已有工程基础（保持并进一步沉淀）
- **真机落地实践**：具备 2D 室内建图导航部署经验、3D 激光惯导（Lightning-LM）在端侧 Orin NX 平台上的实际移植与运行经验，以及室外双天线 RTK 定位接入经验。
- **对比排障逻辑**：排查 `g2p5` 2D 栅格地图重影时，能通过“3D 点云地图无重影 → 排除后端回环错位 → 定位至 3D 转 2D 投影扩容异常”实现快速定位。
- **ROS 2 并发避坑实践**：实际遇到过单线程执行器回调阻塞问题，掌握通过 `CallbackGroup` + `MultiThreadedExecutor` 解除回调卡死的工程经验。
- **部分多源融合直觉**：清楚双天线 RTK 才能输出航向、低频点云配准需靠高频 IMU 递推满足下游控制频率、可用协方差矩阵 `P` 辅助评估定位不确定度。

---

## 二、核心技术问题逐项排查与纠偏清单

> 状态标记：`✅ 思路较好` ｜ `⚠️ 有瑕疵需补深` ｜ `❌ 概念/方案薄弱` ｜ `🔴 关键原理错误（优先纠正）`

### 模块 A：2D/3D SLAM 建图、定位漂移与重定位

| 编号 | 技术问题 | 常见误区 / 待改进认知 | 状态与正确技术结论 |
| :---: | :--- | :--- | :--- |
| **A-1** | 高速旋转时 LIO 航向漂移与激光退化处理 | 仅归因于 IMU 数据差，激光退化时简单切到 IMU 纯递推，缺少根因拆解与退化触发判据。 | ⚠️ 需从 IMU 量程/丢帧、外参旋转误差放大、时间同步偏移与点云畸变多维度排查；退化切换必须配合定量判据（如配准残差、特征值阈值）并限定纯惯导递推时长。 |
| **A-2** | 2D（Cartographer）与 3D（LIO/Lightning-LM）定位漂移原因与解决 | 偏向罗列现象（数据积压、长走廊搜索窗大、传感器差就换硬件、NDT 对称柱子多解），缺少系统级检测与工程闭环方案。 | ❌ 需按“输入同步与队列丢帧策略 → 前端退化与外点剔除 → 局部/全局匹配约束 → 异常回退机制”四层结构化分析与治理。 |
| **A-3** | 2D / 3D 重定位方案设计 | 仅了解 Cartographer 自带全局重定位（忘记具体参数名）、Scan Context 单帧不稳时尝试多帧叠加高度/周边匹配 PCD（缺少量化评测），对固定初值+NDT 局部极值无兜底方案。 | ⚠️ 应熟记常用开源重定位配置（如 Cartographer `pure_localization_trimmer` 与全局子图匹配参数）；3D 重定位需讲清粗匹配（Scan Context / BEV / FPFH）+ 精配准（NDT/GICP）+ 分数校验完整链路。 |
| **A-4** | 3D SLAM 建图的完整 Pipeline | 说成“输入 → 先激光去畸变 → 再 IMU 预测 DR → 激光观测融合 → 存关键帧一直叠加成图”，顺序颠倒且遗漏后端。 | 🔴 **核心错误**：必须先做 **IMU 前向预测**，利用扫描周期内位姿插值才能做**点云去畸变**；且完整建图必须包含局部地图维护、回环检测与后端位姿图全局优化。 |
| **A-5** | 大场景建图起终点回环意义及空旷场景边界 | 仅停留在“回到起点形成闭环方便肉眼分析”，未讲清数学本质；仅在 500㎡ 室内测试过，未考虑大地图规模瓶颈。 | ❌ 回到起点的核心意义是触发回环约束、通过后端 Pose Graph Optimization 消除一路累积的漂移误差；空旷超量程场景需结合多源融合（RTK/视觉/反光柱/UWB）补足几何约束。 |
| **A-6** | 地图文件规模与内存管理 | 对 500㎡ 地图的 PGM/PCD 文件大小无概念（在 4MB–25MB 间随意猜测），未关注点云体素分辨率与地图加载内存占用。 | ❌ 工程落地必须清楚地图分辨率（如 2D 栅格 0.05m/pixel 对应的像素尺寸与 PGM 大小，3D 体素滤波叶尺寸 0.1–0.2m 对应的点数与 PCD 大小），大场景需采用分块地图（Submap / Tile）按需加载。 |
| **A-7** | 端侧 CPU / 内存占用与性能优化手段 | 仅关注 CPU 单核比例，遗漏内存占用数据；对 Cartographer 限核数与全局 pose graph 峰值飙升原因含糊；未做过算法级 CPU 优化，盲目试用不明 GPU 加速库导致崩溃。 | ❌ CPU 优化常规手段包括：点云体素下采样与 ROI 裁剪、降频与关键帧抽取、近邻搜索数据结构优化（`ikd-Tree` / iVox）、限制全局优化触发频率与搜索窗半径、SIMD/OpenMP 并行及 ROS 2 Composable Node 零拷贝。 |
| **A-8** | 传感器标准帧率与模块高频输出机制 | 对高频使用的 Mid-360 标准帧率记忆模糊（标准为 **10 Hz**，内置 IMU **200 Hz**）；低频配准靠高频 IMU 递推补频的思路正确，但术语表达不够规范。 | ⚠️ 明确各传感器频率：Mid-360 `10 Hz`、单线雷达 `10–20 Hz`、内置 IMU `200 Hz`；高频定位输出标准做法为 **高频 IMU 状态前向传播（Prediction）+ 低频点云配准校正（Update/Correction）**。 |

### 模块 B：状态估计、多源融合与复杂场景仲裁

| 编号 | 技术问题 | 常见误区 / 待改进认知 | 状态与正确技术结论 |
| :---: | :--- | :--- | :--- |
| **B-1** | EKF 与 ESKF 原理与差异 | 误认为 ESKF 是“多加了一个状态预测 / 误差迭代状态卡尔曼滤波”，并认为 ESKF / IESKF / UKF“都差不多”。 | 🔴 **核心错误**：EKF 本身就有预测与更新；ESKF 将状态拆为名义状态 + 小量误差状态（在流形切空间线性化并注入重置）；IESKF 引入高斯-牛顿迭代更新；UKF 用 Sigma 点无迹变换避免求雅可比，三者原理完全不同。 |
| **B-2** | EKF 预测与更新逻辑及 `Q`/`R` 调参（含波形震荡归因） | 说反为“用预测去更新观测”、“预测准了观测数据也会准”；混淆手调参数 `Q/R` 与递推计算量 `P/K`；波形震荡答“调 P 和 K，不是调大就是调小”。 | 🔴 **核心错误**：永远是**用观测更新预测状态**；`Q`（过程噪声）和 `R`（观测噪声）才是调参对象；波形震荡说明过度信任带噪观测（增益 `K` 偏大），应**调大 `R` 或调小 `Q`**。 |
| **B-3** | 定位精度评测指标与方法 | 直接用 Nav2 到点精度（10cm / 3°）充当 SLAM 定位精度，未单独做过定位真值评测，只主观估计“精度应该挺高”。 | 🔴 **关键短板**：到点精度包含控制器容差与底盘执行误差，远大于定位误差；SLAM 精度必须单独评测（动捕/全站仪/RTK 真值 + `evo` 统计 APE/RPE，或无真值时用固定标定点重复定位误差与首尾闭环差）。 |
| **B-4** | 3D 移植排障：雷达倒装与 `g2p5` 2D 重影 | 通过对比 3D 图无重影果断排除回环原因（思路优秀），但对 `g2p5` 扩容错位的具体代码根因记忆模糊（“好像字节不够”）。 | ✅/⚠️ 排障逻辑值得保留，但必须回到源码核实 `g2p5` 栅格地图扩容时的原点偏移（origin offset）与索引重映射逻辑，做到代码级清晰复盘。 |
| **B-5** | 车轮打滑检测 & 长巷道退化与打滑冲突仲裁 | 误认为“Odom 积分变了但 IMU 没变就是打滑没动”；仅提出朴素“三选二投票”，且仅替换 IMU yaw 角无法解决平移打滑。 | 🔴 **物理与算法双盲区**：匀速直线运动加速度为 0，加计零偏大，不能凭 IMU 是否变化判是否匀速前进；标准工业方案为 **激光 Hessian 特征值退化检测 + 轮速/陀螺仪角速度一致性 + 电流/轮速差检测 + 卡方检验自适应降权**。 |
| **B-6** | 室内外一体化定位与双天线 RTK 切换 | 能准确区分单/双天线 RTK（双天线才能定向），但实际仅做了固定“切点”硬停室内算法 + 矩阵硬切室外 EKF+RTK，且对 ENU/Map 变换记不清。 | ⚠️ 硬切换在临界区易产生位姿跳变；工程进阶应做**室外/过渡区因子图紧耦合或松耦合平滑融合**（GPS/RTK 因子 + LIO 因子 + 航向对齐外参标定 `T_map_enu`，配合卫星 DOP/解状态质量门控）。 |

### 模块 C：系统稳定性监控与感知拓展常识

| 编号 | 技术问题 | 常见误区 / 待改进认知 | 状态与正确技术结论 |
| :---: | :--- | :--- | :--- |
| **C-1** | 长时间老化测试与稳定性治理（CPU / 内存增长 / 线程阻塞） | CPU 描述将“空闲率低于 5%”误表述为“CPU 小于 5%”；实际仅通过 `/proc` 监控 CPU，未实现内存增长监控；将线程阻塞监控混淆为业务句柄未释放导致的报错。 | 🔴 **工程工具待补齐**：内存增长需周期采集 `/proc/<pid>/status` 中的 `VmRSS`、`VmSize` 趋势曲线并配合 `valgrind`/`ASAN` 查泄漏；线程阻塞监控应通过**线程心跳 Watchdog 超时检测**、`/proc/<pid>/task/*/status` 状态检查、死锁分析（`gdb`/`pstack`）及锁竞争分析（`perf`）实现。 |
| **C-2** | 目标跟踪基础算法常识 | 仅从直觉提到 YOLO 与“跟对人特征、跟丢找回”，缺乏经典多目标跟踪（MOT）算法术语与框架认识。 | ⚠️ 常见工程链路为：检测（YOLO）→ 运动预测（卡尔曼滤波）→ 数据关联（匈牙利算法 / IOU + ReID 外观特征余弦距离，如 **SORT / DeepSORT / ByteTrack**）→ 轨迹生命周期管理与重识别找回。 |

### 模块 D：C++ 底层与 ROS 1 / ROS 2 核心机制

| 编号 | 技术问题 | 常见误区 / 待改进认知 | 状态与正确技术结论 |
| :---: | :--- | :--- | :--- |
| **D-1** | 常用设计模式语义（生产者-消费者、单例、工厂） | 将工厂模式窄化为“模板代码复用”；认为单例可以在 ROS 2 中“跨 node 使用”。 | ❌ 工厂模式核心是**封装对象创建并通过多态解耦调用方与具体子类**；C++ 单例作用域仅限**单个操作系统进程内**，跨进程无法共享内存实例。 |
| **D-2** | 多线程条件变量 `std::condition_variable` 使用规范 | 认为加锁是“最好加一个 lock”，遗漏虚假唤醒（Spurious Wakeup）保护。 | ⚠️ `std::unique_lock<std::mutex>` 是 `cv.wait` / `wait_for` 的**强制语法要求**（不可省略）；必须使用带谓词重载 `cv.wait(lk, [&]{ return ready; })` 或 `while (!ready)` 循环，防止虚假唤醒。 |
| **D-3** | C++ 虚函数、纯虚函数与多态 | 将纯虚函数 `= 0` 误记为 `= default`，且对抽象基类与派生类覆写概念模糊。 | 🔴 **基础语法错误**：纯虚函数写作 `virtual void foo() = 0;`（含纯虚函数的类为抽象类，不能实例化，派生类必须覆写）；`= default` 用于显式要求编译器生成默认特殊成员函数；多态基类必须声明 **`virtual ~Base() = default;`**。 |
| **D-4** | 三大智能指针特性、缺陷与深浅拷贝 | 误认为 `unique_ptr` 有引用计数、`weak_ptr` 只有引用，不了解 `shared_ptr` 任何缺点；将深浅拷贝混同为“引用传参 vs 值传参”。 | 🔴 **核心基础错误**：`unique_ptr` 零开销无引用计数；`shared_ptr` 存在循环引用、控制块开销、原子计数同步开销及裸指针重复构造隐患；深/浅拷贝指对象拷贝时**是否重新申请独立堆内存**，与函数参数值/引用传递完全是两个概念。 |
| **D-5** | ROS 2 Node 共享与 `shared_from_this()` | 把 `shared_from_this()` 错记为 `make_shared`，把“同进程内向子模块传递 `Node::SharedPtr`”混淆为“一个 node 构造出两个 node 实现跨节点单例”。 | 🔴 **概念混乱**：类继承 `std::enable_shared_from_this` 时不可在构造函数中调用 `shared_from_this()`（此时控制块尚未初始化），故需在构造完成后通过 `init()` 传递自身共享指针，本质仍是**单进程内共享同一个 Node 实例**。 |
| **D-6** | ROS 2 通信接口、多线程并发与 ROS 1/2 差异 | 能答全 Topic/Service/Parameter/Action 且懂 `CallbackGroup` + `MultiThreadedExecutor`，但未区分两种回调组、将 `rclcpp::spin` 记成 `spin_node`、不知并发线程默认上限，且认为 ROS 1 与 ROS 2“只是写法不一样”。 | ✅/❌ `MultiThreadedExecutor` 默认线程数由 `std::thread::hardware_concurrency()`（CPU 逻辑核数）决定；`CallbackGroup` 分为 `MutuallyExclusive` 与 `Reentrant`；ROS 1 与 ROS 2 存在本质架构差异（Master/TCPROS vs 去中心化 DDS + QoS + Lifecycle + Composable Node 零拷贝）。 |

---

## 三、八大核心专题标准技术详解（速查手册）

### 专题 1：3D LiDAR-Inertial SLAM 建图标准 Pipeline
标准 3D LIO-SLAM（如 FAST-LIO2 / LIO-SAM / Lightning-LM）完整建图链路分为 5 步，**因果顺序不可颠倒**：
1. **数据同步与预处理**：激光雷达与 IMU 时间戳硬/软同步；点云过滤（剔除盲区点、过远噪点、Nan 点）及体素降采样。
2. **IMU 前向传播与运动去畸变（先预测、后去畸变）**：利用相邻两帧雷达之间的高频 IMU 数据积分出扫描周期内的连续位姿轨迹，通过时间插值将单帧内不同时刻采集的激光点反投影到同一参考时刻（通常为帧尾），消除机器人运动导致的点云拖影畸变。
3. **前端配准与状态更新**：将去畸变点云与局部地图（`ikd-Tree` / iVox / NDT 体素网格）建立点到面或分布残差，通过 IESKF/ESKF 迭代更新位姿、速度及 IMU 零偏（$b_g, b_a$）。
4. **关键帧抽取与局部地图维护**：依据平移/旋转变化阈值生成关键帧，动态维护滑窗或局部子图，避免点云无限膨胀拖垮实时性。
5. **回环检测与后端全局优化**：通过欧氏距离、Scan Context 等描述子检索历史回环候选帧，经 ICP/NDT 几何校验后构建位姿图因子（Factor Graph / g2o / GTSAM）做全局优化，消除累计漂移后拼接输出全局 3D 点云及 2D/2.5D 栅格地图。

### 专题 2：大场景建图闭环（回到起点）的数学原理
- **漂移累积必然性**：纯前端里程计只约束相邻帧或局部窗，微小航向角误差 $\Delta \theta$ 经长距离 $L$ 传播会产生 $L \cdot \sin(\Delta \theta)$ 级平移偏差。
- **回环约束与误差摊销**：轨迹回到起点附近后，当前观测与初始区域历史关键帧形成空间重叠，后端新增一条跨越长时序的强几何约束边。通过非线性最小二乘全局优化，将整条轨迹上的累计误差按各边信息矩阵（协方差逆）合理分配修正，恢复全局一致性。
- **闭环检验价值**：若不开启回环校正，首尾重合处的位置/姿态差本身就是检验前端里程计漂移率（单位：误差 / 总里程）的直观工程指标。

### 专题 3：EKF vs ESKF 原理与 `Q`/`R` 调参口诀
- **标准预测-更新方向**（切忌说反）：
  1. **预测（Prediction）**：由上一时刻后验状态 $\hat{x}_{k-1}$ 与控制/IMU 输入推算先验状态 $\hat{x}_{k|k-1}$ 及先验协方差 $P_{k|k-1} = F P_{k-1} F^T + Q$。
  2. **计算增益**：$K_k = P_{k|k-1} H^T (H P_{k|k-1} H^T + R)^{-1}$。
  3. **观测更新（Update）**：用传感器观测 $z_k$ 构造残差 $y_k = z_k - h(\hat{x}_{k|k-1})$，**用观测修正先验预测**得到后验状态 $\hat{x}_k = \hat{x}_{k|k-1} + K_k y_k$ 与后验协方差 $P_k = (I - K_k H) P_{k|k-1}$。
- **EKF vs ESKF 本质区别**：
  - EKF 直接对完整状态向量（含旋转姿态）求线性化，大姿态角下存在奇异性或线性化误差大；
  - ESKF 将真值拆为 $x = x_{\text{nominal}} \oplus \delta x$，名义状态直接积分、**仅在流形切空间（如 $\mathfrak{so}(3)$）对小量误差状态 $\delta x$ 做卡尔曼滤波**，每次更新把 $\delta x$ 注入名义状态后立即将误差状态置零。优势：**误差始终在 0 附近线性化更精确、旋转无万向节锁、雅可比维度低且简洁**。
- **`Q`/`R` 物理含义与调参口诀**：
  - `Q`：过程噪声协方差（越大表示越不信任预测模型，滤波器越偏向相信观测）；
  - `R`：观测噪声协方差（越大表示越不信任传感器观测，滤波器越偏向相信预测）；
  - `P` 和 `K` 是滤波器在线递推量，不是手调参数。
  - **口诀**：**波形高频震荡/毛刺大 → 调大 `R` 或调小 `Q`**（降低对带噪观测的权重）；**输出滞后/跟踪慢 → 调大 `Q` 或调小 `R`**（提高对新观测的响应速度）。

### 专题 4：长巷道几何退化 vs 车轮打滑的工业级冲突仲裁
匀速直线运动时理论加速度为 0，加之 MEMS 加速计存在重力耦合与零偏漂移，**绝不能仅靠“IMU 没动、Odom 动了”判断是否打滑**。工业级方案分三层协同仲裁：
1. **激光退化度定量检测（Degeneracy Detection）**：
   - 对点云配准（ICP/NDT）构造的目标函数 Hessian 矩阵 $H = J^T J$ 做特征值分解。
   - 在长直巷道中，沿巷道纵向对应的特征值显著跌破阈值，而横向与偏航方向特征值依然很大。此时系统明确知晓**仅纵向发生几何退化**，只对激光纵向观测做降权或状态解耦投影，横向与航向仍可高置信度使用激光约束。
2. **轮式打滑多维判别**：
   - **角速度一致性（最可靠）**：对比轮速解算角速度 $\omega_{\text{odom}}$ 与陀螺仪直接测量的角速度 $\omega_{\text{gyro}}$（不受匀速影响），偏差超阈值即判侧滑/旋转打滑；
   - **纵向打滑判别**：结合左右轮速差异常、电机电流/扭矩骤降但轮速飙升（空转特征）、短时加减速窗口内轮速微分加速度与去重力后 IMU 前向加速度一致性；
   - **非退化区卡方检验**：当激光无退化时，计算轮式增量与激光增量的马氏距离（Chi-Square Test），超门限即判轮子打滑并动态放大 Odom 观测噪声 `R`。
3. **冲突仲裁策略**：
   - 激光检测到纵向退化 + 陀螺仪/轮速角速度一致且无异常空转 → **判定激光退化**，纵向短期提高 Odom 权重平滑渡过巷道，出巷道特征恢复后由激光拉回；
   - 激光无退化但 Odom 与激光/陀螺仪严重背离 → **判定车轮打滑**，直接降权或剔除 Odom 观测。

### 专题 5：SLAM 定位精度定量评测体系
- **明确边界**：`整机导航到点误差 = SLAM 定位误差 + 路径跟踪误差 + Nav2 到点死区容差（xy_goal_tolerance / yaw_goal_tolerance） + 机构停稳误差`，不可混为一谈。
- **三级评测方法**：
  1. **高精度外置真值评测（实验室/标定场）**：采用光学动捕（OptiTrack/Vicon）、激光跟踪仪、全站仪或高精度 RTK 获取真值轨迹，使用 `evo` 工具计算 **APE（绝对位姿误差 RMSE/Max）** 与 **RPE（相对位姿误差，评估局部漂移）**。
  2. **无真值现场量化评测**：在场地布设多个固定机械定位点或反光靶标，机器人多圈往返停靠同一物理标定点，统计 SLAM 输出坐标的**重复定位标准差与极差**；配合长距离闭合回路测**首尾闭环误差**。
  3. **自动化回归评测**：沉淀典型难题数据包（长走廊、动态遮挡、高速旋转、弱纹理），每次算法改动自动跑离线 Rosbag 对比定位误差与 CPU/内存指标。

### 专题 6：高速旋转 LIO 航向漂移的根因排查与治理框架
面对端侧机器人大幅度快转导致 LIO 航向拉偏问题，应建立完整工程排查闭环而非仅靠“限速慢转”：
1. **传感器与数据层检查**：排查内置 IMU（如 Mid-360 IMU）在剧烈振动或快转时是否发生陀螺仪量程饱和、丢帧、采样率虚高（重复帧）或时间戳抖动。
2. **标定精度复核**：雷达倒装或刚性安装误差下，LiDAR-IMU 旋转外参哪怕有 1°–2° 偏差，在高速旋转时都会被显著放大；同时时间偏移 $\Delta t$ 若存在 10ms 以上未校准，去畸变会直接拉歪点云并污染航向。应采用联合标定工具（如 LI-Init）重标外参与时延。
3. **算法容错保护**：增加 IMU 角速度/加速度野值门限滤波与退化保护；优化点云配准外点剔除（Huber/Cauchy 核函数）；在 NDT 融合步长与残差异常时引入基于卡方检验的软降权，防止单次误配准通过固定步长持续注入偏差。
4. **硬件升级路线**：若内置消费级 IMU 存在物理上限，引入外置工业级低噪声 IMU 并做硬件 PPS/时间同步。

### 专题 7：C++ 核心基础规范速查
- **虚函数与多态**：
  ```cpp
  class Estimator {
  public:
      virtual ~Estimator() = default;      // 基类必须虚析构，防止派生类内存泄漏
      virtual bool update() = 0;           // = 0 为纯虚函数，抽象类不可直接实例化
  };
  ```
  - `= 0`：纯虚函数，强制派生类覆写；`= default`：要求编译器生成默认构造/析构/拷贝函数。
- **三大智能指针**：
  - `std::unique_ptr`：独占所有权，**无引用计数、与裸指针零额外开销**，不可拷贝，仅支持 `std::move` 转移所有权。
  - `std::shared_ptr`：共享所有权，堆上维护控制块（含强引用计数 + 弱引用计数）。
    - **四大典型缺点**：① 循环引用导致内存泄漏；② 额外堆内存分配控制块；③ 拷贝与析构修改计数需要**原子操作（atomic）**，高并发拷贝有性能开销；④ 用同一裸指针构造两个独立 `shared_ptr` 会导致 double free。
  - `std::weak_ptr`：弱引用观察者，不增加强引用计数，通过 `lock()` 原子提升为 `shared_ptr` 后安全访问，核心用于**打破循环引用**。
- **深拷贝 vs 浅拷贝**：
  - **浅拷贝**：逐成员按值复制，指针成员仅拷贝地址，新旧对象共享同一堆内存，修改相互污染且析构时触发 double free；
  - **深拷贝**：拷贝构造与拷贝赋值时重新分配独立堆内存并复制数据内容，遵循 **Rule of Three / Rule of Five**（或直接用智能指针/标准容器避免手动裸指针管理）。

### 专题 8：ROS 2 并发机制、`shared_from_this` 与 ROS 1/2 底层差异
- **`enable_shared_from_this` 正确用法**：
  - 继承 `rclcpp::Node`（内部继承自 `std::enable_shared_from_this`）后，**不可在构造函数中调用 `shared_from_this()`**（对象尚未被外部 `shared_ptr` 接管，控制块不存在会抛出 `std::bad_weak_ptr`）。
  - 应在构造完成后由外部调用 `init()`，在 `init()` 内执行 `auto node_ptr = shared_from_this();` 传给同进程内各子模块复用，**整个进程仍然只有一个 Node 实例**。
- **ROS 2 多订阅并发**：
  - `rclcpp::spin(node)` 底层默认使用 `SingleThreadedExecutor`，单一长耗时回调（如同步等待服务/大点云配准）会阻塞同节点其余所有回调；
  - 正确做法：按隔离需求创建 **`CallbackGroup`**（`MutuallyExclusive` 组内串行互斥，`Reentrant` 组内允许重入并发），将订阅/定时器绑定至不同回调组，再交给 **`MultiThreadedExecutor`** 驱动；其默认并发线程数为 `std::thread::hardware_concurrency()`（宿主机 CPU 逻辑核数），也可在构造时显式指定线程数上限。
- **ROS 1 vs ROS 2 核心架构差异**：
  1. **通信层**：ROS 1 依赖单点中心 `roscore`（Master）+ TCPROS/UDPROS，Master 宕机影响建连且无原生 QoS；ROS 2 去中心化，底层基于 **DDS** 自动发现，支持细粒度 **QoS**（`Reliable`/`BestEffort`、`TransientLocal` 历史缓存、`Deadline`/`Lifespan`），更适应弱网与实车部署。
  2. **实时性与性能**：ROS 2 原生支持 **Composable Node（同进程组件化零拷贝通信）**，大幅降低高帧率 3D 点云/图像跨节点序列化拷贝的 CPU 开销。
  3. **节点托管与生态**：ROS 2 原生提供 **Lifecycle Node**（未配置/非激活/激活/终结状态机管理），更利于整机系统状态调度与异常恢复；ROS 1（Noetic）已停止演进。

---

## 四、本地工程代码自查与 7 天技术巩固计划

### 1. 本地代码与工程数据核对清单
建议结合当前工作区代码逐一核对并沉淀精确数据，消除“印象模糊”的工程盲区：
- **核实 `g2p5` 2D 地图扩容修复细节**：回看本地 `lightning-lm` 源码中 2.5D 栅格地图扩容逻辑，明确具体触发条件、坐标原点/数组越界原因与修改前后对比。
- **核实 NDT 与 LIO 融合切换代码**：通读 [loc_system.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/loc_system.cc) 与 [run_loc_online.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/app/run_loc_online.cc)，精确记清 NDT 步长权重、残差门限、室内/室外配置参数名与切换条件。
- **补齐监控脚本的真实内存与阻塞检测**：检查 [ros2_cpu_stat.py](file:///home/ap/project/unitree-G1/lightning_ws/tools/field_test/ros2_cpu_stat.py)，扩展读取 `/proc/<pid>/status` 中的 `VmRSS` / `VmSize`（监控内存泄漏趋势）及节点话题心跳超时检测（Watchdog 监控线程阻塞），跑出真实曲线报告。
- **实测并记录基准工程指标**：准确记录 Mid-360（10Hz）/ IMU（200Hz）实际频率、500㎡ 地图实测 PGM 与 PCD 文件大小及点云体素分辨率、定位重复精度测试数据。

### 2. 七天核心技术巩固路线

| 天数 | 巩固专题 | 目标验收标准 |
| :--- | :--- | :--- |
| **Day 1** | **本地源码与实测数据核对** | 梳理清楚 `lightning-lm` 每一处改动文件与参数名、记录实测地图文件体积/帧率/CPU/内存指标，补齐监控脚本内存统计功能。 |
| **Day 2** | **C++ 核心基础强化** | 不查资料手写并讲透：三大智能指针实现机制与 `shared_ptr` 四大缺陷、深浅拷贝代码实现、纯虚函数 `= 0` 与虚析构、条件变量防虚假唤醒写法。 |
| **Day 3** | **ROS 1 / ROS 2 机制深挖** | 写出一个带 `MutuallyExclusive`/`Reentrant` 回调组 + `MultiThreadedExecutor` + `shared_from_this()` 的最小 Demo；熟背 ROS 1 与 ROS 2 五项核心差异。 |
| **Day 4** | **EKF / ESKF 数学与调参实验** | 手推一遍 EKF 五大公式与 ESKF 预测/误差注入/重置流程；写一段小型 Python/C++ 仿真脚本直观对比调大/调小 `Q`、`R` 对震荡与滞后的影响。 |
| **Day 5** | **退化检测、重定位与精度评测** | 复现一遍点云配准 Hessian 特征值计算原理；在本地数据包上实际运行一次 `evo_ape` / `evo_rpe` 生成定位精度曲线图。 |
| **Day 6** | **沉淀 3 篇结构化排障文档** | 按“问题现象 → 根因定位 → 代码修改 → 前后量化对比”格式整理 3 个完整技术闭环案例（如 `g2p5` 重影、NDT/LIO 切换防飘移、CPU/内存稳定性监控）。 |
| **Day 7** | **全专题脱稿复盘与自测** | 对照本笔记模块 A–D 全部 22 个技术问题逐一脱稿复述要点并手写关键公式与 C++ 片段，确保零概念颠倒、零术语混淆。 |


---

## 五、第二阶段增量复盘：纯定位底层原理、3D 源码深度与阶段对比

> 本节聚焦**纯定位方向深度复盘**（剔除路径规划/控制部分），重点对照第一阶段问题评估**改善项与复发短板**，并补齐本轮新暴露的 6 项核心技术专题。

### 1. 阶段对比：已见进步 vs 反复踩坑的高危红区

#### 已改善项（继续保持）
- **✅ EKF 预测与观测方向已纠正**：能够明确说出“IMU / Odom 做预测，RTK 做观测，用观测去更新预测状态”，不再出现“用预测更新观测”的概念颠倒。
- **✅ 3D 方案概览与改动列举更流畅**：能够清晰概述 Lightning-LM 相对纯 LIO 增加全局 NDT、自带 3D 转 2D（`g2p5`）以及 Orin NX 低核占用，并主动列举盲区过滤、NDT 跳变门限、2D 扩容重影三项真实改动。
- **✅ 重定位迭代方向正确**：意识到 3D Scan Context 离开历史关键帧位置易失效，开始转向基于全局地图的 BEV + FFT + 3D 精搜思路。

#### 反复复发的三大高危短板（必须彻底清零）
1. **🔴 复发 1：`Q`/`R` 矩阵与 EKF/ESKF 概念再次出错**
   - 谈到 RTK 信号差跳变时，仍说成 **“动态设计 `Q` 矩阵”**（RTK 是观测源，应动态放大观测噪声 **`R` 矩阵**，而非过程噪声 `Q`）。
   - 谈到 EKF 与 ESKF 区别时，仍将其归结为“EKF 没动态估计参数、ESKF 多了一个状态误差的迭代更新”，未说出**名义状态 + 流形切空间小量误差状态 $\delta x$ 线性化、注入与重置**的本质，且持续混淆 ESKF 与 IESKF。
2. **🔴 复发 2：源码改动细节记错/漏掉硬核项，被误判为“主要只调了超参”**
   - 漏说了仓库里最具算法含金量的 **pclomp More-Thuente 线搜索符号修复**、**`LocGuard` 60 s/5 m 滑窗三源投票与回退**、**`JumpRelock` 自动解套与撤回**；
   - 把 `g2p5` 子网格 `16 格 × 0.05 m = 0.8 m` 记错成“8 个方格”；
   - 当被定性为“算法改动不多、主要是超参配置改动”时直接顺口承认，白白削弱了已有源码级工程含金量。
3. **🔴 复发 3：C++ 多态底层基础再次失守**
   - 对三大特性反应偏慢，解释多态时说成“写工厂类、把一个函数重写几次从不同入口进来”，把**函数重载（编译期静态多态）**和**虚函数重写（运行期动态多态）**混为一谈，漏掉核心机制 **`virtual`、`vtable`（虚函数表）、`vptr`（虚表指针）、运行时动态绑定**。

#### 本轮新暴露的四大纯定位核心盲区
- **🆕 盲区 1：FAST-LIO 残差来源完全空白**（直接回答“没看过、不知道”，而答案就在本地 [laser_mapping.cc:639-768](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L639-L768) 的 `ObsModel()`）。
- **🆕 盲区 2：建图后端与回环校正混淆**（误称重写了 Ceres、把建图后端说成 NDT、坦承没细看回环校正，实际实现就在本地 [loop_closing.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/loop_closing/loop_closing.cc#L28-L250) 的 `miao` LM 稀疏位姿图优化）。
- **🆕 盲区 3：Cartographer 核心机制概念错误**（对 `Node` 与 `Submap` 关系表述模糊；误称回环检测既匹配 Submap 又“和已有 Node 全部做一次匹配”，实际只做 Node-to-Finished-Submap 分支定界匹配）。
- **🆕 盲区 4：坐标系与重定位表述不清**（被“ENU 是经纬高吗”绕晕说成“东北天再转 ENU”；把 BEV+FFT+3D 体素精搜说成“把二维拍扁再还原成三维”；不了解工业界主流 3D 全局重定位算法 **`3D-BBS`** 以及室内外因子图无缝融合）。

---

### 2. 本轮全量定位技术问题逐项梳理与审查（模块 E）

> 状态标记：`✅ 思路较好` ｜ `⚠️ 有瑕疵需补深` ｜ `❌ 概念/方案薄弱` ｜ `🔴 关键原理错误（优先纠正）`

| 编号 | 技术问题 | 本轮作答要点与暴露缺陷 | 状态与精准纠偏 |
| :---: | :--- | :--- | :--- |
| **E-1** | 室外多传感器融合定位：输入/输出、流程及 IMU+Odom 配合方式 | 准确答出 IMU/Odom 预测、RTK 观测更新（进步）；但说 RTK 跳变时**“动态设计 Q 矩阵”**；仅靠 `P` 矩阵发散做置信度；称 IMU 与 Odom 为“启动前硬选 `RTK+IMU` 或 `RTK+Odom`”，且认为三者一起用“效果差不多”。 | 🔴 **关键纠偏**：① RTK 是观测，应动态调 **`R` 矩阵**（结合 Fix/Float/DOP 与新息卡方检验拒野值，单靠 `P` 发散会滞后）；② 多传感器标准做法是 **IMU 高频预测 + 轮速 Odom 作速度/运动学观测更新 + RTK 绝对位置观测更新**，而非启动前二选一硬配。 |
| **E-2** | `ENU → map` 坐标变换 & 室内外切换方案 | 室内 2D Cartographer 走到固定锚点硬停，读预标定旋转矩阵硬切室外；被问“ENU 是经纬高吗、怎么转笛卡尔”时未纠正，反而绕晕说 **“东北天再转 ENU，公式忘了”**。 | 🔴 **概念纠偏**：经纬高是 **LLA（WGS84）**，**ENU（东北天）本身已是局部笛卡尔系**！标准链路是 `LLA → ECEF（地心地固）→ ENU（选定原点经纬高）→ Map（2D/3D 外参对齐）`；室内外无缝切换不能靠固定锚点硬停，需统一参考系下用因子图/滤波平滑融合。 |
| **E-3** | 3D 方案：Lightning-LM 与 FAST-LIO 区别、建图后端与回环校正 | 讲清全局 NDT、3D 转 2D、Orin NX 0.6–1 核低占用；但**误称重写了 Ceres**；被问建图后端答成“ESKF + NDT”；被问**回环校正**答不出并坦承没细看。 | 🔴 **架构纠偏**：① Lightning-LM 自研后端图优化库为类 g2o 的 **`miao`**（非重写 Ceres）；② 建图前端是 `iVox + IESKF`，**后端是 `LoopClosing`（多分辨率子图 NDT 算闭环相对位姿 $T_{ij}$ + `miao` LM 位姿图全局优化 + Cauchy 鲁棒核）**，优化后更新所有关键帧位姿并重绘 `g2p5`。 |
| **E-4** | Lightning-LM 源码具体改动梳理 | 主动列出盲区过滤、NDT 0.1 步长 + 0.2 跳变切纯 LIO、`g2p5` 扩容重影（较上次大进步）；但**未讲清盲区少括号根因**、**漏提 pclomp 线搜索修复与 `LocGuard`/`JumpRelock`**、`g2p5` 子网格记错成“8 个方格”，且顺口承认“主要是超参改动”。 | ⚠️ **核心补强**：务必按“源码级根因 → 算法修改 → 量化收益”呈现完整 4 项硬核源码改动（见 [slam_code_walkthrough.md](file:///home/ap/project/unitree-G1/slam_code_walkthrough.md) 专题 3–5），明确区分调参与底层源码修复。 |
| **E-5** | 室外 3D SLAM 如何接入 GPS / RTK 优化 | 称框架预留了接口，做法是“把 3D 定位输出再拿出来和 GPS 做一次 EKF 融合”。 | ⚠️ **架构升级**：级联松耦合 EKF 无法修正历史轨迹累计漂移；工业标准是**后端因子图融合**（如 LIO-SAM / `miao` 加入 `EdgeSE3Prior` / `GPSFactor`，按协方差自适应加权，GPS 良好时约束全局轨迹，进室内/遮挡区平滑退回 LIO）。 |
| **E-6** | EKF 与 ESKF 异同 | 声称手推过 EKF、ESKF 只大概看过；再次错答为“EKF 没动态估计参数、ESKF 有状态误差的迭代更新”。 | 🔴 **反复踩坑**：核心区别在于 **状态参数化与线性化点**——ESKF 将状态拆为名义状态 $x$ 与切空间小量误差状态 $\delta x$，只在 $\delta x \approx 0$ 处线性化滤波并注入重置（消除姿态奇异性、线性化更准、雅可比更简），不是“有没有迭代”。 |
| **E-7** | FAST-LIO 匹配过程中的残差来源 | 直接回答 **“没有看过，不知道”**。 | 🔴 **必考基础空白**：去畸变点经当前估计位姿转到世界系 → 在 `ikd-Tree` / `iVox` 中搜最近 5 个地图点拟合平面 $n^T p + d = 0$ → **点到拟合平面的有符号距离 $r_i = n^T (R p_i + t) + d$ 即为残差**（详见本地 [laser_mapping.cc:639-768](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L639-L768)）。 |
| **E-8** | 3D 全局重定位（Scan Context 非关键帧失效、BEV+FFT、3D-BBS） | 坦承 Scan Context 离开历史关键帧位姿匹不上；介绍改用 BEV+FFT 时表述成 **“把二维拍扁重新还原到三维”** 导致听者误解；未听说过 `3D-BBS`。 | ❌ **表述与视野补齐**：正确表述本地 [bev_search.py](file:///home/ap/project/unitree-G1/lightning_ws/src/test/loc_global_init/loc_global_init/bev_search.py#L1-L248) 的 **“全局地图 2D BEV FFT 互相关粗搜（摆脱关键帧依赖）+ 0.1 m 3D 占据体素网格精搜 + 次优比值门控”**，并掌握 **`3D-BBS`（3D 分支定界扫描匹配）** 原理。 |
| **E-9** | Cartographer：`Node` 与 `Submap` 关系 & 回环检测机制 | 含糊说 `Node` 是关键帧、经队列和忘名函数加入 `Submap`；回环检测**错答为“Node 既和 Submap 匹配，还要和已有 Node 全部做一次匹配”**。 | 🔴 **经典原理错误**：多个 `Node` 顺序插入构建 `Submap`（满帧冻结为 finished）；后端回环**只做 `Node` 与已冻结 `Submap` 的匹配（绝不做 Node-to-Node 全匹配）**，采用 **多分辨率分支定界 `FastCorrelativeScanMatcher2D` 粗搜 + `CeresScanMatcher2D` 精配准 + Ceres SPA 全局优化**。 |
| **E-10** | C++ 三大特性与多态底层机制 | 对三大特性反应偏慢；问及多态相关机制时答“写工厂类、把一个函数重写几次从不同入口进来”，混同函数重载与虚函数。 | 🔴 **反复踩坑**：运行期动态多态的核心是 **`virtual` 虚函数、每个含虚函数的类维护一张 `vtable`、每个对象头部隐藏 `vptr` 指针、基类指针/引用在运行时查表动态派发到派生类重写函数**。 |

---

### 3. 六大新增核心专题标准详解（结合本地源码）

#### 专题 9：FAST-LIO / Lightning-LM 点到面残差与雅可比（对照本地源码）
完整实现位于 [laser_mapping.cc:639-768](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/laser_mapping.cc#L639-L768) 的 `LaserMapping::ObsModel()`，共 4 步：
1. **点云投射到世界系（L651–660）**：用当前 ESKF 状态 $s = (R, t)$ 与外参 $(R_{IL}, t_{IL})$ 将去畸变点 $p_L$ 变换到世界系 $p_W = R(R_{IL} p_L + t_{IL}) + t$。
2. **近邻搜索与局部平面拟合（L667–676）**：在 `ivox_`（原版 FAST-LIO2 为 `ikd-Tree`）中检索 $p_W$ 最近的 `5` 个地图点，解超定线性方程拟合单位法向平面 $n^T p + d = 0$（要求所有点到拟合平面距离 `< ESTI_PLANE_THRESHOLD = 0.1 m`）。
3. **计算点到面残差（L680–689）**：
   $$r_i = n_i^T p_{W,i} + d_i$$
   并用距离自适应门限 `p_body.norm() > 81 * pd2 * pd2` 剔除外点。
4. **求测量雅可比 $H_i$ 并累加信息矩阵（L738–768）**：
   对平移误差 $\delta p$ 的导数为 $n_i^T$，对旋转误差 $\delta \theta$ 的导数为 $-n_i^T R [p_I]_\times = ([p_I]_\times R^T n_i)^T$（代码中 `A = point_crossmat * (Rt * norm_vec)`），组成 1×6 雅可比 `J = [n^T, A^T]`，累加 `HTH += J^T J * w`、`HTr += J^T (-r_i) * w` 送入 `ESKF::Update()`。

#### 专题 10：Lightning-LM 建图后端与回环校正（纠偏“重写 Ceres”）
完整实现位于 [loop_closing.cc:28-250](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/loop_closing/loop_closing.cc#L28-L250) 和 [slam.cc:50-76](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/system/slam.cc#L50-L76)：
- **优化器真相**：底层是自研轻量级图优化框架 **`miao`**（设计思想对标 **g2o**，非重写 Ceres），配置为 `LEVENBERG_MARQUARDT` + `LINEAR_SOLVER_SPARSE_EIGEN` 增量模式。
- **回环检测与校正 3 步闭环**：
  1. **候选筛选（`DetectLoopCandidates`）**：满足帧号间隔 `closest_id_th: 50` 且水平距离 `< max_range: 20.0 m` 的历史关键帧入队。
  2. **子图多分辨率 NDT 精算相对位姿（`ComputeForCandidate`）**：历史帧前后 ±40 帧拼目标子图，当前帧前后 `src_submap_range: 20` 帧拼源子图，逐级降分辨率 NDT 配准并检查 `ndt_score_th > 1.3`；开启 `loop_4dof: true` 时只保留 x/y/yaw 修正，避免 6DoF 假倾斜抬高房间。
  3. **位姿图全局优化与重绘（`PoseOptimization`）**：向 `miao` 位姿图添加里程计相邻边与带 **Cauchy 鲁棒核** 的 SE3 回环边，执行 LM 优化更新所有关键帧优化位姿 `opt_pose_`，最后回调 `g2p5_->RedrawGlobalMap()` 用校正后的全局位姿重绘 2D 栅格地图。

#### 专题 11：室外多传感器融合、坐标系链路与室内外无缝切换
- **RTK 跳变动态调参**：RTK 属于**观测量**，信号退化（Fix → Float/Single、HDOP 升高、卫星数骤降）时应**动态放大观测噪声矩阵 `R`**；同时在做更新前计算新息马氏距离 $d^2 = y^T (H P H^T + R)^{-1} y$ 做**卡方检验**，超阈值直接拒收野值（否则脏 RTK 灌入后不仅位姿拉偏，还会错误地让 `P` 收缩）。
- **IMU + 轮速 Odom + RTK 正确融合架构**：不再二选一硬选模式，而是 **IMU 做高频前向预测（200 Hz）** + **轮速 Odom 作为机体系线速度/相对位移观测更新（带打滑门控）** + **RTK 作为全局绝对位置/航向观测更新**。
- **标准地理坐标转换链路（牢记 ENU 不是经纬高！）**：
  $$\text{LLA (经度、纬度、海拔, WGS84)} \xrightarrow{\text{椭球公式}} \text{ECEF (地心地固直角坐标)} \xrightarrow{R_{\text{ECEF}\to\text{ENU}}(lat_0, lon_0)} \text{ENU (东北天局部笛卡尔系)} \xrightarrow{T_{\text{map}\leftarrow\text{enu}}} \text{Map}$$
- **室内外无缝融合方案（替代固定锚点硬切）**：统一采用**因子图优化（如 GTSAM / miao）或紧/半紧耦合 ESKF**——室内外全程运行同一套 3D LIO 前端（连续输出局部里程计因子），室外卫星质量达标时动态接入 `GPS/RTK Prior Factor`（经标定外参对齐到 `map` 系），进入室内/半遮挡区后按 RTK 解状态与协方差自动降权/停用卫星因子、无缝过渡到激光点云地图匹配因子，全程无停机、无锚点、无位姿跳变。

#### 专题 12：3D 全局重定位对比（Scan Context vs BEV-FFT+3D vs 3D-BBS）
| 方案 | 核心原理 | 优势 | 局限 / 适用边界 |
| :--- | :--- | :--- | :--- |
| **3D Scan Context** | 以传感器为中心按极坐标划分 Ring × Sector，每格取最大高度生成 2D 描述子矩阵，列循环平移实现旋转不变检索。 | 检索极快，适合沿历史轨迹回环。 | **对平移极度敏感**：一旦机器人在偏离历史关键帧轨迹几米的新位置启动，极坐标投影畸变导致匹配直接失败。 |
| **BEV FFT + 3D 体素精搜**（本地 [bev_search.py](file:///home/ap/project/unitree-G1/lightning_ws/src/test/loc_global_init/loc_global_init/bev_search.py#L1-L248)） | 去地面留 `0.3~2.0 m` 结构层 → 全图 0.2 m 俯视栅格按每 3° 做 2D FFT 互相关无初值粗搜 → Top-K 候选在 0.1 m **3D 占据体素**（含高度维）网格精搜 + `second ≤ 0.85 × best` 防对称门控。 | **彻底摆脱关键帧位置依赖**；全图只打分不做梯度下降，不被局部极值带偏；3D 精搜消除 2D 压扁高度歧义。 | 需静止叠帧并依赖 IMU 重力摆平（假设 4DoF，已知 roll/pitch）；超大规模地图 FFT 栅格内存会增大。 |
| **3D-BBS**（3D Branch-and-Bound Scan Matching） | 将 Cartographer 经典的 2D 分支定界扩展到 3D：离线构建多分辨率 3D 占据体素金字塔，在线按 4DoF（x, y, z, yaw）从粗到细用优先队列搜索，每层计算当前子空间**得分上界**，上界低于当前最优解即剪枝。 | **理论保证找到全局最优解**；无需关键帧数据库；直接利用 3D 几何结构抗高度歧义；开源工程成熟（`3d_bbs` / GPU 加速版毫秒级）。 | 搜索空间增大时（尤其 6DoF 或超大场景）CPU 版耗时随分辨率与搜索范围快速上升，需合理裁剪高度与俯仰范围。 |

#### 专题 13：Cartographer 核心机制（Node、Submap 与回环检测）
1. **`Node` 与 `Submap` 的关系**：
   - 前端（Local SLAM）收到激光帧经运动滤波后，先用外推位姿与当前活跃 `Submap` 做 **Scan-to-Submap（Ceres 梯度优化）** 配准，将结果封装为一个 `TrajectoryNode`（含局部估计位姿与压缩点云），并把该帧栅格概率更新进当前正在构建的两个相邻 `Submap`（一旧一新交替）。
   - 当旧 `Submap` 插入的激光帧数达到阈值（`2 × num_range_data`）时被标记为 **Finished（冻结，不再修改）**；因此一个 `Submap` 由连续几十到上百个 `Node` 累积构成，且新旧 Submap 之间存在一半帧的重叠保证平滑过渡。
2. **后端回环检测（只做 Node-to-Submap，绝不做 Node-to-Node 全匹配！）**：
   - 后端 `PoseGraph2D` 维护两类边约束：
     - **子图内约束（Intra-submap）**：`Node` 归属其所属 `Submap` 的前端相对位姿；
     - **子图间回环约束（Inter-submap）**：遍历在搜索半径内的 **`(Node, Finished Submap)`** 候选对（或全局重定位时遍历所有 Finished Submap）：
       1. **粗搜**：用 **多分辨率预计算栅格地图 + 分支定界（`FastCorrelativeScanMatcher2D`）** 快速搜索旋转平移窗，剪枝掉上界低于 `min_score` 的分支（这也是后端 CPU 偶发飙高的核心来源）；
       2. **精配准**：通过粗搜分数阈值的候选再送入 **`CeresScanMatcher2D`** 做亚像素非线性精优化，得到高精度回环约束边；
       3. **全局优化**：每累积 `optimize_every_n_nodes` 个节点，调用 Ceres 对全部 `Node` 位姿与 `Submap` 位姿做 **SPA（Sparse Pose Adjustment）** 全局非线性最小二乘优化（带 Huber 核抗误匹配）。

#### 专题 14：C++ 多态底层机制与源码改动结构化呈现
- **C++ 多态核心知识（30 秒讲透）**：
  - **静态多态（编译期）**：函数重载（Overload）、模板（Template），编译时已确定调用地址。
  - **动态多态（运行期，核心考点）**：满足三个条件——**继承 + 基类声明 `virtual` 虚函数且派生类 `override` 重写 + 通过基类指针或引用调用**。
  - **底层实现**：含虚函数的类在编译期生成一张全局只读的 **虚函数表 `vtable`**（存放各虚函数真实入口地址）；该类的每个对象实例内存起始处隐式插入一个 **虚表指针 `vptr`** 指向所属真实类的 `vtable`；运行时通过 `obj->vptr[slot]()` 间接查表实现动态绑定。
- **如何准确呈现源码级工作（避免被归类为“仅调超参”）**：
  - 按 **“算法/代码根因 → 修改文件与逻辑 → 实测前后指标”** 讲清 4 项硬核源码改造：
    1. **点云预处理盲区 Bug 修复**（[pointcloud_preprocess.cc:70-80](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/lio/pointcloud_preprocess.cc#L70-L80)）：补齐 `||` 与 `&&` 优先级括号 + 修正相邻点去重基准，剔除每帧 40% 机身回波，消除 LIO 4% 里程缩水；
    2. **NDT 优化器 More-Thuente 线搜索修复**（[ndt_omp_impl.hpp:862-866](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp#L862-L866)）：修回 `< 0` 收敛判断 + 补 `a_t == a_l` NaN 除零保护 + 补 `setTransformationEpsilon(0.01)`，配合盲区修复将走廊拉偏从 `1.9 m` 压至 `≤ 2.3 cm`（实机 1 h / 483 m `0~4.2 cm`）；
    3. **三源一致性守护与自动解套状态机**（[loc_guard.cc](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/localization/lidar_loc/loc_guard.cc#L52-L300)）：60 s / 5 m 滑窗对比 `out_rel` vs `lo_rel` + `/odom` 投票冻结回退 + `JumpRelock` 防跳变锁死与复验撤回；
    4. **`g2p5` 2.5D 子网格扩容对齐修复**（[g2p5_map.cc:54-105](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/core/g2p5/g2p5_map.cc#L54-L105)）：修复 `16 × 0.05 = 0.8 m` 子网格整块搬移与 `0.05 m` 原点对齐不匹配导致的 0.4 m 错位重影，并补齐 gtest 单元测试。


---

## 六、第三阶段增量复盘：Cartographer 深度机制、FAST-LIO 流形更新、Nav2、C++ 容器/单例与高动态/跨楼层工程场景

> 本节聚焦 **2D Cartographer 底层源码机制、FAST-LIO2 / IESKF 流形更新、Nav2 导航框架、C++ 容器与设计模式、以及高动态密集人流与跨楼层乘电梯定位** 五大板块，对反复出现的薄弱点做彻底清零，并沉淀专题 15–20。

### 1. 本阶段核心复发点与新增盲区诊断

#### 必须彻底清零的四大反复复发项
1. **🔴 复发 1：Cartographer 再次误述“Node 与 Node 相互匹配”且混淆子图参数**
   - 再次出现“Node 既和 Submap 匹配，也要和 Node 匹配”的错误说法（Cartographer 后端回环**只做 Node-to-Finished-Submap**，绝不做 Node-to-Node 全匹配）。
   - 把单子图包含扫描帧数 **`num_range_data`**（如 40–90）与纯定位模式下保留的最新子图数量 **`max_submaps_to_keep`**（如 3–6）混为一谈。
2. **🔴 复发 2：EKF / ESKF / IEKF 与状态量维度再次失守**
   - 再次未能区分 **ESKF（名义状态 + 切空间小量误差状态线性化）** 与 **IEKF/IESKF（观测更新步内迭代高斯-牛顿重线性化）**。
   - 状态量维度表述混杂：未区分 **FAST-LIO2 原版 24 维（$S^2$ 重力 23 维）**、**Faster-LIO 无外参 18 维** 与 **当前工程 Lightning-LM `NavState` 裁剪版 12 维**（经核对本地 [nav_state.h](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L21-L28)，确为 `pos, rot, vel, bg` 共 12 维，保留了陀螺零偏 `bg`，删去了加计零偏 `ba`、在线重力 `g` 与外参 `R_IL/t_IL`）。
   - 无法完整写出 $SO(3)$ 流形上的广义加（$\boxplus$）与广义减（$\boxminus$）更新式。
3. **🔴 复发 3：IMU 姿态外推与点云去畸变因果顺序再次颠倒**
   - 再次先说“激光去畸变”，中途才补回“IMU 姿态外推”；铁律永远是 **先用高频 IMU 积分外推扫描周期内任意时刻的位姿轨迹，再把各激光点反向投影（去畸变）到统一时间戳**。
4. **🔴 复发 4：C++ 底层基础连续失分**
   - 忘记 `std::map` 底层是 **红黑树（有序、$O(\log n)$）**；分不清单例模式 **饿汉式 vs 懒汉式** 及 C++11 **Meyers' Singleton** 线程安全写法。

#### 本轮新暴露的四大硬核盲区
- **🆕 盲区 1：Cartographer 三大扫描匹配器、调参铁律与误闭环机制**（不知三大匹配器分工；调参时未先设 `POSE_GRAPH.optimize_every_n_nodes = 0` 关闭全局回环；不知单子图无回环重影排查链及误闭环检测剔除手段）。
- **🆕 盲区 2：Nav2 核心架构与 Local Costmap 加速机制**（遗漏最核心的 **Behavior Tree `bt_navigator`** 架构解耦；遗漏 Local Costmap 的 **`rolling_window` 滚动窗口 + `updateBounds`/`updateCosts` 脏区局部更新**）。
- **🆕 盲区 3：高动态密集人流场景 2D 激光动态过滤**（面对密集移动人群大面积遮挡，未掌握基于先验静态地图的自由空间一致性过滤、点云聚类跟踪与顶视/视觉辅助方案）。
- **🆕 盲区 4：狭小拥挤电梯跨楼层定位状态机 & 未复用已有重定位校验机制**（梯内仅锁位姿而未同步禁用全局重定位与引入电梯井强先验；面对多峰歧义与校验问题，遗漏了本地代码已落地的 **`second <= 0.85 × best` 次优比值门控** 与 **`JumpRelock` 多帧运动一致性复验撤回**）。

---

### 2. 本轮全量技术问题逐项梳理与审查（模块 F）

> 状态标记：`✅ 思路较好` ｜ `⚠️ 有瑕疵需补深` ｜ `❌ 概念/方案薄弱` ｜ `🔴 关键原理错误（优先纠正）`

| 编号 | 技术问题 | 本轮作答要点与暴露缺陷 | 状态与精准纠偏 |
| :---: | :--- | :--- | :--- |
| **F-1** | Cartographer 整体架构与数据流 | 再次先说激光去畸变后补 IMU 外推；参数名遗忘；未清晰划分 Local SLAM 与 Global SLAM 双层架构。 | 🔴 **纠偏**：严格按 **Local SLAM**（体素滤波 → PoseExtrapolator 外推 → 去畸变 → CSM/Ceres 扫描匹配 → MotionFilter → 插入双活跃 Submap）与 **Global SLAM**（Node-to-Finished-Submap 分支定界约束构建 + Ceres SPA 位姿图优化）分段表述。 |
| **F-2** | Cartographer 传感器输入组合：纯激光与引入 Odom 的影响 | 给出“IMU 航向 + 轮速线速度积分优于纯轮速”的实用经验（亮点）；漏列完整传感器清单、漏讲 3D 强依赖 IMU 对齐重力及 Odom 打滑/标定/权重拉偏问题。 | ⚠️ **补全**：2D 可纯激光（旋转缺去畸变易畸变），**3D 必须配 IMU**；引入 Odom 需严控车轮打滑、轮径/外参标定误差、时间戳偏移，且避免 `odometry_*_weight` 过大反拉激光匹配。 |
| **F-3** | Cartographer 三大扫描匹配器适用场景与区别 | 仅凭印象猜测“2 个或 3 个”，核心名称与原理空白。 | 🔴 **必背**：`CeresScanMatcher2D`（梯度精配准）、`RealTimeCorrelativeScanMatcher2D`（前端局部窗暴力搜索供初值）、`FastCorrelativeScanMatcher2D`（多分辨率金字塔+分支定界，用于后端回环与全局重定位）。详见专题 15。 |
| **F-4** | Cartographer Submap 大小（`num_range_data`）选型与影响 | **再次误称“Node 和 Node 匹配”**；混淆 `num_range_data`（单子图帧数 40–90）与 `max_submaps_to_keep`（定位保留子图数 3–6）。 | 🔴 **纠偏**：单子图过大 → 内部无全局优化导致前端累计漂移固化重影、后端拉不回；单子图过小 → 几何约束不足且子图数激增拖垮后端 SPA 算力。详见专题 16。 |
| **F-5** | Cartographer 调参顺序（Local 与 Global 能否一起调？） | 称“基本一起调，没单独关过回环”。 | 🔴 **铁律纠偏**：**必须先设 `POSE_GRAPH.optimize_every_n_nodes = 0` 关闭后端**，纯调前端 Local SLAM 至每个单子图锐利无重影，再开启 Global SLAM 调回环分数阈值与 SPA 权重。详见专题 15。 |
| **F-6** | 无回环时单子图内部重影/漂移排查（CPU/队列/传感器正常） | 先误归因回环，排除算力与队列后表示无解。 | ❌ **排查链补齐**：开启并调优 `use_online_correlative_scan_matching`；检查 `CeresScanMatcher2D` 平移/旋转先验权重是否过大拉偏点云；缩小 `num_range_data`；核查外参 TF、时间同步、`num_subdivisions_per_laser_scan` 与机身/玻璃反射过滤。详见专题 16。 |
| **F-7** | Cartographer 误闭环检测与剔除机制 | 仅模糊记得存在相关参数，机制空白。 | 🔴 **三道防线**：前端高阈值防误报（`min_score` / `max_constraint_distance`）→ 后端 `huber_scale` 鲁棒核降权 → 里程计马氏距离一致性门控 / 多帧几何一致校验（PCM）与高残差剪边。详见专题 16。 |
| **F-8** | FAST-LIO：IEKF vs EKF、状态量维度与 $SO(3)$ 流形更新 | 混淆 ESKF/IEKF；未区分 FAST-LIO2（24D/23D）与本地 Lightning-LM 裁剪版（12D）且口误删掉的内容；$SO(3)$ 流形更新卡壳。 | 🔴 **核心纠偏**：IEKF 在单次观测更新内**迭代高斯-牛顿重线性化**；FAST-LIO2 状态量 **24 维**（$S^2$ 重力 23 维）、Faster-LIO 无外参 **18 维**、本地 Lightning-LM 裁剪版 **12 维**（`pos, rot, vel, bg`）；$SO(3)$ 用 $R \leftarrow R \cdot \text{Exp}(\delta\theta)$ 更新。详见专题 17。 |
| **F-9** | Nav2 核心架构与 Local Costmap 高效更新机制 | 漏讲最核心的 **Behavior Tree（`bt_navigator`）**；漏讲 Local Costmap 的 **`rolling_window` 滚动窗口 + 脏区局部更新**。 | 🔴 **补齐**：Nav2 以行为树编排 Planner/Controller/Recovery 异步 Action Server；Local Costmap 靠固定小尺寸跟随机器人的 `rolling_window` + 各 Layer 仅重算 `updateBounds` 脏矩形实现高频低耗时更新。详见专题 18。 |
| **F-10** | C++ `std::map` vs `unordered_map` & 单例饿汉/懒汉 | 忘记 `std::map` 底层为**红黑树**；分不清单例**饿汉式与懒汉式**。 | 🔴 **补齐**：`std::map` = 红黑树（有序、$O(\log n)$、支持范围查询）；`unordered_map` = 哈希表（无序、平均 $O(1)$）；单例优先使用 C++11 **Meyers' Singleton**（局部静态变量懒汉式，标准保证线程安全）。详见专题 19。 |
| **F-11** | 高动态密集人群场景：2D 激光如何过滤动态目标 | 仅停留在“过滤动态人群”概念层，具体 2D 实现思路空白。 | ❌ **方案补齐**：先验静态地图自由空间一致性过滤（剔除落入已知空闲区的射线）+ 帧间聚类/腿部运动跟踪 + 视觉/RGB-D 语义掩膜 + 内点率动态降权与顶视特征兜底。详见专题 20。 |
| **F-12** | 狭小拥挤电梯跨楼层防定位跳变 & 多峰重定位校验 | 仅提停机锁位姿，漏掉禁全局重定位与电梯井跨层先验；重定位校验漏讲本地仓库已有算法机制。 | ❌ **闭环补齐**：梯内状态机锁死激光更新并**禁止低分触发全局重定位**，跨层切图直接用**电梯井已知位姿强先验 + 窄局部窗**初始化；多峰校验结合 **次优比值门控（`second ≤ 0.85 × best`）+ 多帧运动一致性复验撤回（`JumpRelock`）**。详见专题 20。 |

---

### 3. 六大新增核心专题标准详解（专题 15–20）

#### 专题 15：Cartographer 架构、三大扫描匹配器与调参铁律
1. **双层架构清晰主线**：
   - **Local SLAM（前端）**：原始激光 → `VoxelFilter` 下采样 → **`PoseExtrapolator`（IMU/Odom 高频积分外推位姿）** → 按轨迹做运动去畸变（`num_subdivisions_per_laser_scan`）→ 扫描匹配（可选 CSM 粗搜 + `CeresScanMatcher2D` 精配准）→ `MotionFilter` 过滤静止帧 → 封装 `TrajectoryNode` 并更新至当前两个交替活跃的 `Submap`。
   - **Global SLAM（后端）**：旧子图满 `2 × num_range_data` 冻结为 `Finished Submap` → 后台 `ConstraintBuilder` 对 `(Node, Finished Submap)` 执行回环搜索构建子图间约束 → 每累积 `optimize_every_n_nodes` 节点运行一次 Ceres **SPA（Sparse Pose Adjustment）** 全局非线性位姿图优化。
2. **三大扫描匹配器精准对比**：

| 扫描匹配器 | 底层算法 | 初值依赖 | 速度与精度 | 核心适用场景 |
| :--- | :--- | :--- | :--- | :--- |
| **`CeresScanMatcher2D`** | 基于双线性插值占据栅格的梯度下降非线性最小二乘（Ceres） | **强依赖好初值**，初值差易陷局部极小 | 亚像素级高精度，单次极快 | Local SLAM 前端精配准；后端回环粗搜通过后的精修 |
| **`RealTimeCorrelativeScanMatcher2D`** | 在给定局部平移/旋转窗口内对概率栅格做穷举暴力搜索 | 不依赖高精度初值，可跳出局部极小 | 较慢（窗口越大越慢），栅格级精度 | Local SLAM 前端可选模块（无 Odom/IMU 差/剧烈旋转时给 Ceres 提供可靠初值） |
| **`FastCorrelativeScanMatcher2D`** | 离线预计算多分辨率最大池化栅格金字塔 + **Branch-and-Bound（分支定界）** 优先队列剪枝 | 无需近邻初值，支持大窗口甚至全图搜索 | 理论全局最优，剪枝后比暴力快数个数量级 | **Global SLAM 回环粗搜**与**纯定位全局重定位** |

3. **Cartographer 调参铁律（严禁 Local 与 Global 混调）**：
   - **第一步：彻底关闭后端回环**——设置 `POSE_GRAPH.optimize_every_n_nodes = 0`。
   - **第二步：死磕前端 Local SLAM**——先校准 TF 外参/时间同步与传感器噪声，再调体素滤波、`num_range_data`、是否开启 `use_online_correlative_scan_matching` 及 `CeresScanMatcher2D` 的 `occupied_space_weight` / `translation_weight` / `rotation_weight`，直到**每一张独立 Submap 墙壁锐利、转弯无重影、直道无弯曲**。
   - **第三步：开启后端 Global SLAM**——恢复 `optimize_every_n_nodes`（如 30–90），调 `constraint_builder.sampling_ratio`、`min_score`（0.6–0.7）、`max_constraint_distance` 与 SPA 权重（`matcher_translation/rotation_weight`、`odometry_*_weight`、`huber_scale`），实现大闭环无缝拉齐且 CPU 峰值可控。

#### 专题 16：Submap 大小、无回环子图重影排查与误闭环剔除
1. **`num_range_data` vs `max_submaps_to_keep`（绝不混淆）**：
   - **`TRAJECTORY_BUILDER_2D.submaps.num_range_data`（单子图大小，典型值 40–90）**：决定单个 Submap 容纳多少帧激光（实际满 `2 × num_range_data` 冻结）。
     - **过大（如 200+）**：Local SLAM 在子图内部不做全局优化，前端累计误差会直接**永久固化在单张子图内部导致内部重影/弯墙**，后续回环优化把子图当刚体旋转平移，**永远拉不直子图内部畸变**。
     - **过小（如 10–20）**：子图覆盖几何结构太少，扫描与子图匹配约束不足易打滑，且 Submap 总数暴涨导致后端 SPA 优化耗时与回环搜索量剧增。
   - **`TRAJECTORY_BUILDER.pure_localization_trimmer.max_submaps_to_keep`（典型值 3）**：仅在纯定位模式下控制滑窗保留多少个实时局部子图用于防止内存无限增长，与建图单子图大小完全不是同一概念。
2. **无回环时单子图内部重影/漂移的系统排查链（假设 CPU/队列/传感器硬件均正常）**：
   1. **先验权重过大反拉激光**：检查 `CeresScanMatcher2D` 的 `translation_weight`、`rotation_weight` 与 `occupied_space_weight` 比例——若平移/旋转先验权重相对占据匹配权重过高，当外推初值（轮速打滑或 IMU 偏差）稍有误差时，优化器会被先验强行拉偏导致叠图重影。
   2. **初值落入局部极小**：开启 `use_online_correlative_scan_matching = true` 并设合理搜索窗，先由 CSM 给 Ceres 找准初值。
   3. **单子图太大固化漂移**：调小 `num_range_data`（如从 120 降至 45–60），缩短单子图时间跨度。
   4. **运动去畸变与外参/标定误差**：调大 `num_subdivisions_per_laser_scan`（把一帧激光按时间切分为多段分别插值去畸变）、复核 `base_link → laser` 外参偏角与时间戳延迟、检查 `min_range` / `max_range` 过滤掉车身结构遮挡或玻璃多路径伪点。
3. **误闭环（False Loop Closure）的三道防线**：
   - **第一道（事前严格准入）**：提高 `constraint_builder.min_score`（常规 0.55，相似走廊/对称房间提至 `0.65–0.72`）与 `global_localization_min_score`；缩小 `max_constraint_distance` 防止跨过远相似走廊乱连边；收紧 `FastCorrelativeScanMatcher` 搜索窗。
   - **第二道（后端优化鲁棒核降权）**：在 Ceres SPA 优化器中为子图间回环约束边配置 **Huber Loss（`POSE_GRAPH.optimization_problem.huber_scale`）**（或 Cauchy 核），自动压低高残差异常回环边的梯度权重，避免单条误闭环把整张地图撕裂。
   - **第三道（几何/时序一致性校验与剪边）**：回环边入图前用当前里程计协方差做**马氏距离/卡方检验**剔除物理不可达跳变；进阶工程中引入 **多帧连续一致性校验（Pairwise Consistency Maximization, PCM 最大团）** 或优化后残差统计剪除离群回环边。

#### 专题 17：FAST-LIO2 / IESKF 更新步、标准状态量与 $SO(3)$ 流形运算
1. **IEKF（IESKF）vs 标准 EKF / ESKF 的核心差异**：
   - **标准 EKF**：在预测状态 $\hat{x}_{k|k-1}$ 处只做**一次**一阶泰勒线性化求 $H$ 与卡尔曼增益 $K$，单步更新后结束；当观测模型高度非线性（如点云点到面配准）或初值误差较大时，线性化截断误差显著。
   - **IEKF / IESKF（迭代误差状态卡尔曼滤波）**：在**单次激光帧观测更新步内部**构造等价的 **MAP（最大后验）非线性最小二乘问题**，以预测状态为先验、点到面残差为观测，循环执行 **迭代高斯-牛顿更新**：
     - 第 $\kappa$ 次迭代：用当前最新迭代估计 $\hat{x}_k^\kappa$ 重新把点云投影到世界系、重新找近邻平面、重新计算残差 $r^\kappa$ 与雅可比 $H^\kappa$（同时用流形雅可比 $J_k^\kappa$ 将先验协方差投影到当前切空间），求解增量 $\delta x^\kappa$ 并通过流形广义加更新 $\hat{x}_k^{\kappa+1} = \hat{x}_k^\kappa \boxplus \delta x^\kappa$；
     - 直到 $\|\delta x^\kappa\| < \varepsilon$ 收敛（或达到最大迭代次数，如 3–5 次）后，再一次性更新后验协方差 $P_k$。
   - **高效性核心（FAST-LIO2）**：利用 **Woodbury / Sherman-Morrison 矩阵恒等式** 将原本 $m \times m$（数千点云残差）的矩阵求逆转化为 $n \times n$（18×18 或 24×24 状态维度）求逆，使单帧迭代更新仅需毫秒级。
2. **标准状态量维度对比（严格区分原版与裁剪版）**：
   - **FAST-LIO2 完整状态（24 维；若重力用 $S^2$ 2 自由度流形则为 23 维）**：
     $$x = \big[\underbrace{R}_{3\text{ (SO3)}},\ \underbrace{p}_{3},\ \underbrace{v}_{3},\ \underbrace{b_g}_{3},\ \underbrace{b_a}_{3},\ \underbrace{g}_{3\text{ (或 }2\text{)}},\ \underbrace{R_{IL}}_{3},\ \underbrace{t_{IL}}_{3}\big]$$
   - **Faster-LIO 无在线外参标定版（18 维）**：
     $$x = \big[\underbrace{R}_{3},\ \underbrace{p}_{3},\ \underbrace{v}_{3},\ \underbrace{b_g}_{3},\ \underbrace{b_a}_{3},\ \underbrace{g}_{3}\big]$$
   - **本地 Lightning-LM 工程裁剪版（12 维，源码实证见 [nav_state.h:21-28](file:///home/ap/project/unitree-G1/lightning_ws/src/lightning-lm/src/common/nav_state.h#L21-L28)）**：
     $$x = \big[\underbrace{p}_{3},\ \underbrace{R}_{3\text{ (SO3)}},\ \underbrace{v}_{3},\ \underbrace{b_g}_{3}\big]$$
     - 保留了最关键的陀螺零偏 $b_g$，删去在线外参（6 维）、加计零偏 $b_a$（3 维，避免低速平面激励不足时与倾角耦合发散）与在线重力 $g$（3 维，初始化固定为 `(0, 0, -9.81)`）；适合室内低速平面载体，但在高速高动态/大坡度室外场景下标准 FAST-LIO2 仍需保留 $b_a$ 与 $g$ 在线估计。
3. **$SO(3)$ 流形上的广义加（$\boxplus$）与广义减（$\boxminus$）**：
   - 旋转矩阵群 $SO(3) = \{R \in \mathbb{R}^{3\times 3} \mid R^T R = I,\ \det(R) = 1\}$ 对普通矩阵加法**不封闭**（$R_1 + R_2 \notin SO(3)$），因此必须在切空间李代数 $\mathfrak{so}(3) \cong \mathbb{R}^3$ 上定义局部微小扰动 $\delta\theta \in \mathbb{R}^3$：
     - **广义加（状态注入 / 更新）**：
       $$R \boxplus \delta\theta \triangleq R \cdot \text{Exp}(\delta\theta) = R \cdot \exp([\delta\theta]_\times)$$
       （通过 Rodrigues 罗德里格斯公式将三维旋转矢量映射到合法正交旋转矩阵，保证更新后仍在 $SO(3)$ 流形上，且无欧拉角万向锁奇异性）。
     - **广义减（误差 / 残差投影到切空间）**：
       $$R_2 \boxminus R_1 \triangleq \text{Log}(R_1^T R_2) \in \mathbb{R}^3$$
       （对应在 IEKF 迭代中计算当前迭代状态 $\hat{x}_k^\kappa$ 相对预测先验 $\hat{x}_{k|k-1}$ 的切空间偏差）。

#### 专题 18：Nav2 核心架构与 Local Costmap 高效更新机制
1. **Nav2 核心架构（为何相比 ROS 1 `move_base` 发生质变）**：
   - **核心中枢：`bt_navigator`（Behavior Tree 行为树）**：彻底打破 ROS 1 `move_base` 硬编码的“规划→控制→恢复”有限状态机，将全局路径规划（`planner_server`）、局部轨迹跟踪控制（`controller_server`）、平滑器（`smoother_server`）与脱困行为（`behavior_server` / recovery）全部解耦为独立的 **ROS 2 Action Server + Lifecycle Node（生命周期管理节点）**，由 XML 定义的**行为树节点**按需编排组合（如定时重规划、遇障先清理代价地图再后退/旋转、动态切换控制器）。
   - **插件化算法体系**：规划器（NavFn / Smac Planner / Hybrid-A*）、控制器（DWB / TEB / MPPI / Regulated Pure Pursuit）和代价地图图层（Static / Obstacle / Voxel / Inflation Layer）全部基于 `pluginlib` 热插拔。
2. **Local Costmap 实现高频低耗时更新的四大机制**：
   - **① Rolling Window（滚动窗口，最核心！）**：`rolling_window: true`，本地代价地图不覆盖整张大地图，而是一个**以机器人当前位姿为中心的固定小矩形（如 3 m × 3 m 或 5 m × 5 m）**；随机器人移动只需按格数平移/滚动数组索引并清空新移入边缘区域，复杂度从全图 $O(W_{\text{global}} \cdot H_{\text{global}})$ 骤降至常数级 $O(W_{\text{local}} \cdot H_{\text{local}})$。
   - **② 脏区边界增量更新（Dirty Bounding Box）**：各插件层先调用 `updateBounds()` 仅上报本周期传感器视野或障碍物发生变化的最小包围盒 `[min_x, min_y, max_x, max_y]`，随后 `updateCosts()` 与膨胀层（`InflationLayer`）**只重算该脏矩形区域内的代价值**，避免全窗无意义重复计算。
   - **③ 预计算查找表（Cached Distance / Cost LUT）**：`InflationLayer` 初始化时按膨胀半径预计算欧氏距离与代价衰减查表，运行期通过查表 + 优先队列 BFS 膨胀，避免实时开方与指数运算。
   - **④ 多层分离与按需频率**：Global Costmap 低频更新（如 1 Hz）供全局规划，Local Costmap 高频更新（如 5–10 Hz）供局部避障，配合射线追踪（Raytracing）及时清除已移走的动态障碍残留。

#### 专题 19：C++ `std::map` vs `std::unordered_map` 与单例模式（饿汉/懒汉）
1. **`std::map` vs `std::unordered_map` 核心对比**：

| 对比维度 | `std::map` | `std::unordered_map` |
| :--- | :--- | :--- |
| **底层数据结构** | **红黑树（Red-Black Tree，自平衡二叉搜索树）** | **哈希表（Hash Table，开链法 / 桶数组 + 链表）** |
| **元素有序性** | 按 Key **严格升序排列**（支持自定义比较器） | **无序** |
| **查找 / 插入 / 删除复杂度** | 稳定 **$O(\log n)$**（最坏仍为 $O(\log n)$） | 平均 **$O(1)$**，哈希冲突退化最坏 **$O(n)$** |
| **内存与缓存** | 每节点需存父/左/右指针与颜色，空间开销稳定，无扩容抖动 | 需预留桶数组与负载因子扩容（rehash），偶尔触发重建抖动 |
| **Key 要求与典型场景** | Key 仅需支持 `<`；适合需要**有序遍历、范围查询（`lower_bound`/`upper_bound`，如按时间戳插值查最近 IMU 帧）** | Key 需提供哈希函数与 `==`；适合**高频键值点查（如体素哈希 `iVox` 检索）** |

2. **单例模式：饿汉式（Eager）vs 懒汉式（Lazy）与现代 C++11 最优解**：
   - **饿汉式（Eager Initialization）**：类加载 / `main()` 执行前的静态初始化阶段就立刻构造唯一实例。
     - 优点：天然线程安全、获取无分支判断；
     - 缺点：即便全程未用到也占用内存/资源；多编译单元间存在 **Static Initialization Order Fiasco（静态初始化顺序未定义陷阱）**。
   - **懒汉式（Lazy Initialization）**：第一次调用 `getInstance()` 时才按需构造实例。
     - 传统指针版需用“双重检查锁（DCLP）+ `std::atomic` 内存屏障”防止指令重排与多线程重复构造，易写错且难回收内存；
     - **现代 C++11 标准最优写法——Meyers' Singleton（局部静态变量懒汉式）**：
       ```cpp
       class ConfigManager {
       public:
           static ConfigManager& getInstance() {
               static ConfigManager instance; // C++11 标准保证局部静态变量初始化天然线程安全（magic statics）
               return instance;
           }
           ConfigManager(const ConfigManager&) = delete;
           ConfigManager& operator=(const ConfigManager&) = delete;
           ConfigManager(ConfigManager&&) = delete;
           ConfigManager& operator=(ConfigManager&&) = delete;
       private:
           ConfigManager() = default;
           ~ConfigManager() = default;
       };
       ```

#### 专题 20：高动态密集人流 2D 动态过滤、跨楼层乘电梯防跳变与多峰重定位校验
1. **高动态密集人流场景——2D 激光过滤动态人群的四层工程方案**：
   - **第一层（定位期最有效）：静态先验地图自由空间一致性过滤（Static-Map Ray Gating）**
     - 定位时用当前外推位姿将 2D 激光点投影到**已建好的先验静态占据地图**上：
       - 若某条激光束终点落入地图的**已知高置信自由空间（Free Space）**且距离最近静态墙面超过阈值（如 `> 0.35 m`），大概率打在行人腿部或临时推车上 → **直接剔除或大幅降权，不参与 Scan Matching**；
       - 仅保留落在静态墙体/立柱附近（或匹配残差内点）的激光束参与位姿优化。
   - **第二层（帧间运动与聚类过滤）**：结合高频 Odom/IMU 补偿机器人自身运动后，对比连续 2–3 帧激光占据栅格差分（或对点云按距离欧氏聚类提取宽度 `0.15–0.6 m` 的腿部簇做多帧速度估计），剔除相对世界系速度 $> 0.2\text{ m/s}$ 的移动点簇。
   - **第三层（多模态语义掩膜）**：若车身具备前置 RGB-D / 单目相机，用轻量检测/分割（如 YOLO-Nano）标出行人 2D 方位角区间，直接遮蔽对应角度扇区的激光点。
   - **第四层（重度围堵降级与抗遮挡兜底）**：当静态有效内点比例跌破阈值（如 `< 25%`）时，动态放大激光观测协方差 `R`、**降级由轮式 Odom + IMU 短时航位推算（DR）撑过拥堵区**；彻底治本的硬件方案是增加**上视/顶视特征传感器**（顶视摄像头看天花板灯带/门牌、或顶视二维码/反光柱），完全绕开地面人群遮挡。
2. **狭小拥挤电梯跨楼层定位防跳变——四态闭环状态机**：
   - **常见误区**：仅冻结位姿却未关掉后台全局重定位，或切楼层地图时直接放开全图重定位 → 梯内被人群围住导致扫描匹配分数暴跌，触发全图误重定位瞬间把机器人“瞬移”到走廊另一头。
   - **标准工程架构（与梯控信号 / 气压计 / 垂直加速度计联动）**：
     1. **`APPROACH / ENTER`（进梯态）**：接近电梯口区域前用大厅静态特征做一次高置信校准；进窄门时提高轮速+IMU 融合权重。
     2. **`IN_CABIN`（梯内锁死态）**：确认进入轿厢后，**同时冻结激光定位位姿更新 AND 强制禁用后台全局重定位触发器**；轿厢内仅允许基于轮速 Odom + IMU 维护小范围相对姿态（如梯内原地掉头准备面向电梯门）。
     3. **`FLOOR_SWITCH`（跨层切图强先验初始化态）**：收到梯控到达目标楼层 `F_target` 信号（或垂直速度归零 + 开门信号）后，无缝加载目标楼层地图，**绝不做全图盲搜！** 直接利用标定好的**跨楼层电梯井统一坐标先验 `T_floor_elevator` 叠加轿厢内相对姿态**作为初始位姿，只开放极窄的局部搜索窗（如 `±0.5 m / ±10°`）等待开门。
     4. **`EXIT_VERIFY`（出梯恢复态）**：电梯门打开驶出轿厢期间，先以 Odom+IMU DR 平稳过渡，待激光视野穿出轿厢门看到目标楼层大厅静态墙体、且静态内点率与匹配得分连续多帧达标后，恢复正常激光定位闭环（高要求场景可在轿厢顶或电梯厅门楣贴一枚高位反光板/二维码作零误差校准锚点）。
3. **重定位触发、多峰歧义判断与结果在线校验闭环（结合本地源码）**：
   - **触发条件**：正常定位中同时满足多项异常才触发（连续 $N$ 帧匹配得分/内点率低于门限、激光估计与轮速+IMU 位移持续大偏差如 `LocGuard` 滑窗报警），**且在电梯/已知高遮挡区显式屏蔽自动触发**。
   - **多峰歧义防误判（Ambiguity Gating）**：全局搜索（BEV-FFT+3D 体素 / 3D-BBS / 分支定界）输出 Top-K 候选后，不仅要求最优得分 `best_score ≥ min_score`，还必须满足 **次优峰分离度门控（如本地 `bev_search.py` 的 `second_score ≤ 0.85 × best_score`，空间非极大值抑制后比较）**；若多个对称房间/走廊得分接近，判定为“几何歧义”，**拒绝直接采纳**，提示继续微动多视角观测或切辅助特征。
   - **结果在线复验与自动撤回（Verification & Rollback）**：接受重定位位姿后不立刻无条件信任，而是进入观察窗口（参考本地 `loc_guard.cc` 的 **`JumpRelock` 机制**）：要求接下来数帧/移动一小段距离内，激光配准位移增量与轮速+IMU 里程计增量保持高度一致且匹配得分稳定；若复验失败，**自动撤回至原状态并重新触发**，彻底杜绝“重定位一次把车定到墙里”。

---

## 七、SLAM、定位与导航核心技术 55 题自查清单（高频精华题库）

> 建议定期脱稿自查，完全讲清原理与代码实现后在 `[ ]` 中打勾；权重标记：`🔥🔥🔥 极高频核心` ｜ `🔥🔥 高频重点` ｜ `🔥 深度专项`。

### 模块 1：3D / 2D SLAM 核心架构与算法原理（7 题）
- [ ] **01.** `🔥🔥` 3D SLAM 方案选型中，Lightning-LM 与 FAST-LIO / FAST-LIO2 的核心区别在哪里？（→ 见专题 10）
- [ ] **02.** `🔥🔥` 在开源 3D SLAM 框架（Lightning-LM）上做过哪些**源码级改进**而非单纯超参调整？请按“根因 → 改动 → 量化结果”拆解。（→ 见专题 14 & [slam_code_walkthrough.md](file:///home/ap/project/unitree-G1/slam_code_walkthrough.md)）
- [ ] **03.** `🔥` 3D LiDAR-Inertial SLAM 建图的完整 Pipeline 有哪些步骤？IMU 预测与点云去畸变先后顺序是什么？（→ 见专题 1）
- [ ] **04.** `🔥` 3D 建图前端用 ESKF，**后端优化器与回环检测、回环校正**分别是如何实现的？（→ 见专题 10）
- [ ] **05.** `🔥` FAST-LIO / Lightning-LM 匹配过程中，**激光观测残差（Residual）与测量雅可比**是如何构造的？（→ 见专题 9）
- [ ] **06.** `🔥` 大场景建图时，为什么操作上通常要求**回到起点**？背后的数学原理是什么？（→ 见专题 2）
- [ ] **07.** `🔥` Cartographer 中 **`Node` 和 `Submap` 是什么关系**？后端**回环检测与全局优化**具体是怎么做的？（→ 见专题 13）

### 模块 2：卡尔曼滤波（EKF / ESKF）与多传感器融合（6 题）
- [ ] **08.** `🔥🔥` **EKF、ESKF、IESKF 与 UKF** 的原理、状态量及核心异同是什么？ESKF 相比普通 EKF 有何优势？（→ 见专题 3）
- [ ] **09.** `🔥` 室外多传感器融合高精度定位的**输入是什么、输出是什么、如何从输入推导到输出**？（→ 见专题 11）
- [ ] **10.** `🔥` EKF 中 **`Q`、`R` 矩阵分别代表什么、怎么调参**？若滤波输出波形出现**高频震荡**或**滞后**，应分别调哪个参数？（→ 见专题 3）
- [ ] **11.** `🔥` 当系统同时具备 **IMU、轮式里程计（Odom）和 RTK** 时，各传感器在预测与观测环节如何配合融合？如何避免二选一硬切？（→ 见专题 11）
- [ ] **12.** `🔥` **高精度轮式里程计**在 EKF / ESKF 滤波中能带来什么具体收益？（→ 见模块 B-2 / B-5）
- [ ] **13.** `🔥` 低频激光雷达输入（如 10 Hz）如何保证定位模块 **20 Hz 及以上高频输出**？输出帧率依据什么确定？（→ 见模块 A-8 & 源码手册专题 7）

### 模块 3：定位漂移、退化、打滑与全局重定位（7 题）
- [ ] **14.** `🔥🔥🔥` **2D / 3D 全局重定位**如何设计？如果机器人在**非历史关键帧轨迹上的任意新位置**启动，Scan Context 匹不上怎么办？（对比 Scan Context / BEV-FFT+3D 体素 / `3D-BBS` → 见专题 12）
- [ ] **15.** `🔥🔥` 2D / 3D 定位**丢失或飘移**有哪些典型原因？如何分层次排查并形成工程闭环防护？（→ 见模块 A-2 & 源码手册专题 3–4）
- [ ] **16.** `🔥🔥` **高遮挡、长走廊或空旷超雷达量程**环境下，建图与定位会面临什么问题？如何检测与降级处理？（→ 见模块 A-5 & 专题 4）
- [ ] **17.** `🔥🔥` 消费级/内置 **IMU 偏差、丢帧或快速旋转**导致航向拉偏如何定位根因并治理？（→ 见专题 6 & 源码手册专题 7）
- [ ] **18.** `🔥` **车轮打滑**有哪些工程检测与抑制手段？为什么匀速直行时不能仅靠“IMU 没动、Odom 动了”判打滑？（→ 见专题 4）
- [ ] **19.** `🔥` **【核心仲裁题】** 长巷道几何特征单一导致激光定位飘移，同时轮式 Odom 仍在向前走，**如何判断是“车轮打滑”还是“激光定位丢失需要 Odom 拉回”**？（→ 见专题 4 & 源码手册专题 4）
- [ ] **20.** `🔥` 3D 转 2D 栅格地图出现**多层墙 / 重影**时，如何判断其是否与后端回环有关？`g2p5` 扩容错位的真实根因是什么？（→ 见模块 B-4 & 源码手册专题 5）

### 模块 4：室外定位、坐标系变换与室内外一体化（2 题）
- [ ] **21.** `🔥` **LLA（WGS84）→ ECEF → ENU → Map** 的完整坐标系转换链路是什么？为什么 ENU 本身已经是局部笛卡尔坐标系？（→ 见专题 11）
- [ ] **22.** `🔥🔥` 室内外一体化定位如何实现**无缝切换**？3D LIO 如何融合 **GPS / RTK**（对比松耦合级联 EKF、后端因子图融合与固定锚点硬切）？（→ 见专题 11）

### 模块 5：工程量化指标、算力性能与系统稳定性（8 题）
- [ ] **23.** `🔥` **SLAM 定位精度**与**导航控制到点精度**有何区别？无真值与有真值条件下如何定量评测定位精度（APE / RPE / `evo` / 重复回点误差）？（→ 见专题 5）
- [ ] **24.** `🔥` 大面积建图（如 500㎡、1000㎡ 及以上）的性能瓶颈在哪里？如何通过分块地图（TiledMap / Submap）控制内存与匹配耗时？（→ 见模块 A-5 / A-6）
- [ ] **25.** `🔥` 500㎡ 场景下 **2D PGM 与 3D PCD 地图文件**大致有多大？与栅格分辨率和体素滤波尺寸有何换算关系？（→ 见模块 A-6）
- [ ] **26.** `🔥` 端侧平台（如 Orin NX）上建图、定位、导航各模块的 **CPU 核数与内存占用**大致是多少？（→ 见模块 A-7）
- [ ] **27.** `🔥` 定位与建图算法有哪些常用的 **CPU 性能优化手段**（下采样、ROI、数据结构、关键帧策略、多线程/SIMD、零拷贝）？（→ 见模块 A-7）
- [ ] **28.** `🔥` 常用传感器（Livox Mid-360、单线雷达、内置/外置 IMU）的**标准输入帧率与数据特性**分别是多少？（→ 见模块 A-8）
- [ ] **29.** `🔥` 长时间老化测试与稳定性治理如何落地？Linux 下如何通过 `/proc` 监控 **CPU 负载、内存增长（`VmRSS`/`VmSize`）**，以及如何检测与排查**线程阻塞 / 死锁 / 孤儿进程**？（→ 见模块 C-1 & 源码手册专题 9）
- [ ] **30.** `🔥` 多目标跟踪（MOT）经典技术链路是什么（检测 + 卡尔曼预测 + 匈牙利/IOU + ReID，如 SORT / DeepSORT / ByteTrack）？（→ 见模块 C-2）

### 模块 6：C++ 底层与 ROS 1 / ROS 2 工程基础（10 题）
- [ ] **31.** `🔥🔥` **ROS 1 与 ROS 2 的核心架构差异**有哪些（Master vs DDS、QoS、Lifecycle Node、Composable Node 零拷贝）？（→ 见专题 8）
- [ ] **32.** `🔥` **C++ 三大特性**是什么？静态多态与动态多态的区别、成立条件及 **`vtable` / `vptr` 底层派发机制**是什么？（→ 见专题 14）
- [ ] **33.** `🔥` 常用**设计模式**（单例、工厂、生产者-消费者）的核心设计意图与作用域边界是什么？（→ 见模块 D-1）
- [ ] **34.** `🔥` 生产者-消费者模式中，如何用 **`std::condition_variable` + `std::unique_lock`** 实现消费者阻塞等待并防止**虚假唤醒**？（→ 见模块 D-2 & 源码手册专题 10）
- [ ] **35.** `🔥` 工厂模式涉及哪些 C++ 面向对象语法？**纯虚函数 `= 0` 与 `= default`** 有何区别？为什么多态基类必须声明**虚析构函数**？（→ 见专题 7）
- [ ] **36.** `🔥` ROS 2 中如何在**单进程内跨子模块共享同一个 `Node::SharedPtr`**？为什么 `shared_from_this()` 不能在构造函数中调用？（→ 见专题 8）
- [ ] **37.** `🔥` C++ 三大**智能指针**（`unique_ptr`、`shared_ptr`、`weak_ptr`）各自特性与引用计数机制是什么？**`shared_ptr` 有哪四大典型缺点**？（→ 见专题 7）
- [ ] **38.** `🔥` **浅拷贝与深拷贝**的本质区别是什么？浅拷贝在含指针成员时会引发什么内存风险？它与值传递/引用传递有何区别？（→ 见专题 7）
- [ ] **39.** `🔥` ROS 常用**四种通信机制**（Topic / Service / Action / Parameter）的语义与适用场景分别是什么？（→ 见模块 D-6）
- [ ] **40.** `🔥` ROS 2 单节点多订阅如何实现并发回调？**`MutuallyExclusive` 与 `Reentrant` 回调组**有何区别？**`MultiThreadedExecutor`** 默认并发线程数如何确定？（→ 见专题 8 & 源码手册专题 10）

### 模块 7：Cartographer 深度、FAST-LIO 流形、Nav2 与复杂场景专项（15 题）
- [ ] **41.** `🔥🔥` Cartographer **Local SLAM 与 Global SLAM 完整数据流**是什么？为什么必须先由 `PoseExtrapolator` 外推位姿再做点云运动去畸变？（→ 见专题 15）
- [ ] **42.** `🔥` Cartographer 支持哪些传感器输入？**纯激光（无 IMU / 无 Odom）与加入轮式 Odom** 各自存在哪些局限与工程隐患？（→ 见模块 F-2 & 专题 15）
- [ ] **43.** `🔥🔥` Cartographer **三大扫描匹配器**（`CeresScanMatcher2D`、`RealTimeCorrelativeScanMatcher2D`、`FastCorrelativeScanMatcher2D`）的原理、优缺点与适用场景分别是什么？（→ 见专题 15）
- [ ] **44.** `🔥🔥` Cartographer 中 **`num_range_data`（单子图大小）与 `max_submaps_to_keep`** 有何区别？单子图过大或过小分别会导致什么后果？（→ 见专题 16）
- [ ] **45.** `🔥🔥` Cartographer 的**标准调参顺序**是什么？为什么必须先设 `POSE_GRAPH.optimize_every_n_nodes = 0` 关闭后端回环？（→ 见专题 15）
- [ ] **46.** `🔥` Cartographer **未触发回环时单个 Submap 内部仍出现重影或漂移**（假设 CPU、队列与传感器硬件均正常），应按什么清单逐步排查？（→ 见专题 16）
- [ ] **47.** `🔥🔥` Cartographer **误闭环（False Loop Closure）**如何从事前门槛、后端鲁棒核（`huber_scale`）与几何/时序一致性（卡方检验 / PCM）三层进行检测与剔除？（→ 见专题 16）
- [ ] **48.** `🔥🔥🔥` **FAST-LIO2 中 IEKF / IESKF 相比标准 EKF 在更新步有什么本质区别**？对比 **FAST-LIO2（24D/23D）、Faster-LIO（18D）与 Lightning-LM（12D）** 状态量差异与工程取舍。（→ 见专题 17）
- [ ] **49.** `🔥🔥` 为什么旋转矩阵不能直接做普通加法更新？写出 **$SO(3)$ 流形上的广义加（$\boxplus$）与广义减（$\boxminus$）** 定义及物理含义。（→ 见专题 17）
- [ ] **50.** `🔥🔥` **Nav2 的核心架构**是什么？为什么引入 **Behavior Tree（行为树 `bt_navigator`）** 替代旧版硬编码状态机？（→ 见专题 18）
- [ ] **51.** `🔥🔥` **Nav2 Local Costmap 如何实现高频低耗时更新**？（`rolling_window` 滚动窗口 + `updateBounds`/`updateCosts` 脏区增量更新 + 膨胀距离查表 → 见专题 18）
- [ ] **52.** `🔥🔥` C++ **`std::map` 与 `std::unordered_map`** 的底层数据结构（红黑树 vs 哈希表）、时间复杂度、有序性与适用场景区别是什么？（→ 见专题 19）
- [ ] **53.** `🔥🔥` 单例模式中 **饿汉式（Eager）与懒汉式（Lazy）** 有何优缺点？手写现代 C++11 线程安全最优解 **Meyers' Singleton**。（→ 见专题 19）
- [ ] **54.** `🔥🔥` **高动态密集人流场景**下，2D 激光如何过滤动态移动人群防止定位飘移？（静态先验地图自由空间一致性过滤 + 帧间聚类 + 语义掩膜 + 顶视特征兜底 → 见专题 20）
- [ ] **55.** `🔥🔥` **狭小拥挤电梯跨楼层定位**如何设计状态机防止切图瞬移与跳变？**重定位多峰歧义门控（`second ≤ 0.85 × best`）与在线复验撤回（`JumpRelock`）** 如何形成闭环？（→ 见专题 20）
