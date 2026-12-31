# 小装甲板 yaw 一维优化：学长思路、接入当前代码与 Pi 3B 适配

- 日期：2026-12-31
- 目标仓库：`rm-gimbal-2026`（当前树莓派工程；板子上 `/home/gimbal/rm-gimbal-2026`）
- 当前代码状态（2026-12-29 的版本）：
  - 考核目标已确认为**小装甲板**，模型固定 135 mm / 55 mm；
  - `solveSmallArmorPnP()` 用 `solvePnPGeneric(..., SOLVEPNP_IPPE)` 保留最多两组解；
  - `SmallArmorPoseSelector` 按“重投影误差 + 与上一帧的连续性”选解；
  - `SmallArmorPoseSolution` 已分开保存 `armorNormalYawDeg`（板面法向 yaw）和三轴控制误差 `yawErrDeg/pitchErrDeg/rollErrDeg`；
  - 12 字节 v1.0 协议、颜色单字节、50Hz、100ms 失效保护已接入；
  - `main.cpp` 当前发送的 `target.yaw/pitch` 来自 `yawErrDeg/pitchErrDeg`，`target.roll` 固定 0。
- 本文是**可选的“法向 yaw 质量精修”**接入说明。它不是替代现有双 IPPE 解/时序选择，也不是改协议；第一版建议默认关闭或只记录/显示，A/B 验证后再决定是否启用。
- 相关参考：
  - 学长 2026-12-15 原话（见 §1）；
  - 同济大学 SuperPower `sp_vision_25/tasks/auto_aim/solver.cpp` 的 `optimize_yaw()` / `reproject_armor()`；
  - 本地实验版 `D:\Deepseek\deepseek harness\OpenCV学习\OpenCV_learn_second\src\main3_yaw_opt.cpp`（已实现固定 tvec + pitch=15° + roll=0 + 粗搜 + 高斯-牛顿，含自检；但用的是海康内参/OpenCV 5，不可直接编译进 Pi 工程）。

> 先读：§0（一句话和边界）、§3（三个 yaw 不要混）、§5（接入点）、§7（风险）、§8（测试）。§2/§4 是原理。

---

## 0. 一句话结论与边界

**学长的思路：4 点 PnP 的法向 yaw 有噪声；保留 PnP 的位置 t，利用“装甲板 pitch=15°、roll=0”的物理先验，把姿态降成只剩 yaw 1 个未知量；对 yaw 做一维粗搜 + 牛顿/高斯-牛顿，最小化 4 个模型角点投影回图像后的重投影误差；最后用最优 yaw 重新投影出 4 个角点。精度更稳，但每个候选都要投影，消耗 CPU。**

在本仓库落地时：

1. 这是对**板面法向 yaw**（`armorNormalYawDeg`）的精修，**不是**对控制 yaw（`yawErrDeg`）的精修；不要把它写进协议发送角度。
2. 不要绕过现有 `SmallArmorPoseSelector`；不要破坏现有双 IPPE 解和 `ambiguous` 的含义。
3. 不要改 12 字节协议、50Hz、100ms 失效保护、颜色命令、`target_ok` 语义。
4. 第一版只对**最终选中的目标**做，结果存放在独立字段中，默认不覆盖现有 yaw；先测量再决定是否让它参与目标过滤。
5. 15°/0° 先验属于**世界/云台坐标系**；当前 Pi 没有拿到云台角度/IMU（协议里没有），相机系版本只在“相机基本水平”时严格成立。这是最大风险，见 §7。

---

## 1. 学长的原话与逐句展开

2026-12-15 18:07:43 的原话：

> 那我听学长说什么 4 个角点 pnp 算出的 yaw 有噪声，要通过个什么方式在 0~30 度里面求每个 yaw，然后说车是 pitch=15, roll=0, yaw 在 15 度左右，接着算重投影误差，取到最优值，用牛顿法，然后什么降低自由度优化 yaw，再把 yaw 反推出 4 个角点，这样的 yaw 精度高，但是会耗点性能；其实我没怎么懂，你能推出在讲什么吗

逐词解释：

- **PnP**：3D 模型点 + 2D 图像点 → 6 自由度位姿。当前代码用 `solvePnPGeneric(..., SOLVEPNP_IPPE)`，小装甲板 4 个模型点（两灯条中心构成的矩形四角）。
- **yaw**：这里是**装甲板法线的朝向**（当前代码 `armorNormalYawDeg = atan2(R(0,0), R(2,0))`），不是“目标相对光轴的方向误差”（控制 yaw 用 `atan2(tvec.x, tvec.z)`）。
- **最小方式**：这里是**最小二乘 / 最小化重投影误差**，不是“最小自由度”；目标函数是四角重投影误差平方和。
- **牛顿法**：在 1 维情况下通常指高斯-牛顿/阻尼高斯-牛顿；真正牛顿法也可以（需要 E 的二阶导），但高斯-牛顿就够了。粗搜负责不跑偏，牛顿法负责收敛。
- **0~30°**：是学长那一次测试的搜索窗示例（例如 PnP 粗值 15°，就在 15°±15° 里逐个试）。**yaw 不是固定 15°**；生产代码应使用全范围或围绕上一帧/可信初值的窗口。
- **pitch=15°、roll=0**：普通装甲板的物理安装约定；前哨站是 −15°，平衡板 3/4/5 号不适用。当前考核已确认小装甲板，模型用 135/55。
- **把 yaw 反推出 4 个角点**：用最优 yaw 重新 `projectPoints` 得到 4 个“模型一致”的角点；用于画图、对比、替换/后续表示，不是重新检测。
- **耗性能**：每个候选都要投影 4 个点；如果每个检测到的装甲板、每个 IPPE 解都做 100 多个候选，在 Pi 3B 上会明显。优化策略见 §6。

---

## 2. 为什么法向 yaw 会有噪声（以及本仓库已有的应对）

- 4 个共面点只有 8 个像素坐标，要解 6 自由度，冗余只有 2；平面目标 IPPE 有两个候选解。
- yaw 信息主要来自“板宽随 yaw 变窄”和透视形变。距离越远/板越小/越正对，yaw 越弱。Pi 相机 `fx≈630.6`，2 m 处 135 mm 板宽只有约 42.6 px；只看宽度的话，1 px 误差在 yaw=15° 时约 5°、30° 时约 2.7°、45° 时约 1.9°（这是粗略量级；PnP 还会用四条边的透视，实际会好一些）。
- 当前代码已经做了两件事：
  1. `solvePnPGeneric` 保留两组解，分别算 `reprojectionRmsePx`；
  2. `SmallArmorPoseSelector` 在两组解误差接近时用上一帧的旋转/平移连续性来选，并给出 `ambiguous`。
- 学长的一维优化是**另一种互补的思路**：它用“pitch=15°、roll=0”的先验，不直接信 PnP 的法向 yaw，而是用四角重投影重新拟合 yaw。它可以在“近正面、两组解误差接近、法向 yaw 抖动”时提供更稳定的法向 yaw；但它**不是**替代双解选择的灵丹妙药：先验不成立时会带来偏差，而且像素信息量有限。
- **公平比较**：当前 `reprojectionRmsePx` 是**完整 6 自由度 PnP** 的重投影误差；学长模型的误差是**固定 pitch/roll、只优化 yaw** 的误差（自由度更少）。两者不能直接比大小。要用“同一个固定 pitch/roll 模型 + 同一个固定 t”分别算 PnP yaw 和优化 yaw 的误差，才是可比的。

---

## 3. **三个 yaw 不要混**（本仓库最重要的一点）

| 名称 | 当前字段/公式 | 含义 | 协议/本任务 |
|---|---|---|---|
| 控制 yaw | `yawErrDeg = atan2(t.x, t.z)`（`computeEulerErrors`） | 目标相对相机光轴的方向误差，右正 | 发到协议 `yaw`，**不能**被本优化替换 |
| 板面法向 yaw | `armorNormalYawDeg = atan2(R(0,0), R(2,0))`；`Armor::yaw` 就是它 | 装甲板朝向；只用于分析/可靠性/跟踪过滤 | 本优化精修的对象；不直接进协议 |
| 云台/世界 yaw | 当前代码没有 | 云台在世界的姿态；开源世界系方案需要 | 需要 IMU/编码器；当前没有 |

具体影响：

- `Armor::yaw` 是**法向 yaw**，`target_tracker.cpp` 里 `std::abs(a.yaw) > 60.0` 就是用它做跟踪过滤；`main.cpp` 的 `normalReliable = std::abs(a.yaw) < 60.0` 也用它。
- 协议发送的 `target.yaw` 是 `yawErrDeg`（控制 yaw），`target.pitch` 是 `pitchErrDeg`，`target.roll` 当前在 `main.cpp` 被固定为 `0.f`。即使法向 yaw 优化得很准，也**不要**把它当成控制 yaw 发出去。
- `rollErrDeg` 当前由 `R_camera_from_armor.col(2)` 算出，但协议发 0，第三轴还没启用。学长的 1 维优化固定 `roll=0`、`pitch=15°`；如果你用优化后的受限姿态去覆盖 `R_camera_from_armor`，当前算出的 roll 会变成 0，第三轴的语义就被改了。**第一版不要覆盖 R**；只存优化后的法向 yaw/误差字段。
- 当前 `SmallArmorPoseSelector` 的连续性依赖 `R_camera_from_armor` 和 `tvec`；如果你覆盖 R，selector 下一帧的连续性也会变。把优化结果放在独立字段里，selector 仍用原始 PnP R。

---

## 4. 数学模型与算法

### 4.1 模型点、坐标系

当前 `small_armor_pnp.cpp` 的约定：

- 相机系：x 右，y 下，z 前。
- 装甲板系：x 板面法线，y 指向画面左，z 沿灯条向上。
- `p_camera = R_camera_from_armor * p_armor + tvec`。
- 小装甲板模型：灯条中心距 135 mm，灯条中心上下间距 55 mm。物点顺序与 `solveSmallArmorPnP()` 一致：
  `(0, +w/2, -h/2), (0, +w/2, +h/2), (0, -w/2, +h/2), (0, -w/2, -h/2)`。
- 观测点顺序：左灯条下端、左灯条上端、右灯条上端、右灯条下端。

### 4.2 旋转矩阵

固定 `pitch p = 15°`、`roll = 0`，只剩 yaw ψ：

```text
R(ψ) = [ cp·sψ   -cψ    sp·sψ ]
       [ sp       0     -cp   ]
       [ cp·cψ    sψ    sp·cψ ]
```

第 1 列是法线 `n = (cp·sψ, sp, cp·cψ)`，所以 `atan2(n.x, n.z) = ψ`，与当前 `armorNormalYawDeg` 的定义一致。

可分解为 `R(ψ) = Ry(ψ)·R0(p)`：

```text
Ry(ψ) = [ cψ 0 sψ ; 0 1 0 ; -sψ 0 cψ ]
R0(p)  = [ 0 -1 0 ; sp 0 -cp ; cp 0 sp ]
```

性能优化时：每个候选只做一次绕 y 轴旋转；`R0·P_i` 可以预计算。

### 4.3 目标函数

固定 t（该 IPPE 解自己的 `tvec`，**原始值，不要用 `distance` 反推**；当前 `applySmallArmorPoseSolution()` 里的 `distance` 用的是扣掉 `g_camera_front_len` 的副本，本仓库当前该值为 0，旧工程可能设为 3 cm）：

```text
X_i = R(ψ)·P_i + t
p̂_i = project(X_i, K, D)
r = [p̂_0.x - p_0.x, p̂_0.y - p_0.y, ..., p̂_3.y - p_3.y]^T   (8×1)
E(ψ) = Σ_i ||p̂_i - p_i^det||²
```

- 观测点来自检测，顺序必须与物点一致（当前 `main.cpp` 的 `observedPoints` 已是该顺序）。
- 误差平方和是本方案默认；开源参考用的是四角距离之和（`Σ||r_i||`），极小值不完全一样。若仿照开源，请写清楚；不要混用。
- 对当前 PnP，观测点的 `p_i^det` 应是传给 `solveSmallArmorPnP` 的那 4 个点；`t` 应是被选中解/被精修解的 `tvec`。

### 4.4 粗搜 + 高斯-牛顿

粗搜：在 `[-90°, +90°]`（或围绕上一帧/可信初值的窗口）按 1° 或 2° 步长枚举，取 E 最小为 ψ0。

精修：

```text
J = dr/dψ ∈ R^8
g = Jᵀ r
H = Jᵀ J + λ
Δψ = -g / H
ψ ← ψ + clamp(Δψ, ±Δmax)
```

- 迭代 5～10 次；`Δmax` 例如 ±5°；`|Δψ|<1e-4°` 停；每次确认 E 下降，否则减半步长/增大 λ。
- 一维时 H 是标量，直接除；不需要矩阵求逆。
- 数值雅可比：`J ≈ (r(ψ+h) - r(ψ-h)) / (2h)`，h=1e-3°（double 可用；也可 0.01°）。
- 解析雅可比（Pi 推荐）：对无畸变针孔，

  ```text
  X' = (dR/dψ)·P_i, Z' = X'.z
  du/dψ = fx·(X'.x·Z - X.x·Z') / Z²
  dv/dψ = fy·(X'.y·Z - X.y·Z') / Z²
  dR/dψ = Ry'(ψ)·R0(p)
  ```

- **去畸变技巧**：先用 `cv::undistortPoints(obs, und, K, D, noArray(), K)` 把 4 个观测点变成理想像素坐标；优化内循环只做针孔投影，不带畸变；最后再用原 `K/D` 做一次 `projectPoints` 输出/对比。Pi 3B 上这个最省 CPU。
- 不要从 PnP yaw 直接牛顿；先粗搜。不要省略粗搜（近正面的局部极小/镜像解）。

### 4.5 反推角点与误差

```text
p̂_i* = project(R(ψ*)P_i + t, K, D)   → 4 个重投影角点
X_i* = R(ψ*)P_i + t                  → 相机系 3D 角点（可选）
```

质量指标：

- `err_pnp_mean`：用 **PnP 原始法向 yaw** 代入同一固定 pitch/roll 模型（固定 t）后的四角平均误差；
- `err_opt_mean`：用 ψ* 代入后的四角平均误差；
- 保留 `err_pnp_sq/err_opt_sq` 或 `err_opt_mean` 均可，但两个要同一口径。
- 不要拿它和当前 `reprojectionRmsePx`（完整 PnP）直接比。

### 4.6 接受/拒绝

- 4 点有限、`t.z > 0`、投影有限、E 有限。
- `err_opt_mean` 不应明显大于 `err_pnp_mean`；否则回退。
- 绝对门限（例如 2～3 px 起步，需实测）和 `|yaw| > 75°～80°` 的侧视门限。
- 时域门限（相对上一帧变化过大则不要直接信）；注意目标真实转动。
- 保留 `yaw_pnp` 与 `yaw_opt` 两份；失败时用 `yaw_pnp`。
- `ambiguous` 不能因为优化看起来有了“唯一 yaw”就被清除；它表示两组 IPPE 解在观测上接近，优化只是用了额外先验，不等于观测本身无歧义。

---

## 5. 接入当前代码（第一版推荐方案）

### 5.1 优化对象与最小接口

建议把纯数学函数做成独立模块（文件名自定，例如 `lib/yaw_opt.hpp` + `src/yaw_opt.cpp`），不依赖相机/串口/`main`：

```cpp
struct YawOptResult {
    bool ok = false;
    double yawPnpDeg = 0.0;
    double yawOptDeg = 0.0;
    double yawCoarseDeg = 0.0;
    double errPnpMeanPx = 0.0;
    double errOptMeanPx = 0.0;
    std::array<cv::Point2d, 4> projectedOpt;
};

YawOptResult optimizeArmorNormalYaw(
    const std::array<cv::Point2d, 4>& observedPoints,
    const cv::Mat& K, const cv::Mat& D,
    const cv::Vec3d& tvecRaw, double normalYawPnpDeg);
```

- 输入用 `SmallArmorPoseSolution` 对应的观测点、K/D、该解的 `tvec`、该解的 `armorNormalYawDeg`。
- 不要用 `armor.distance` 反推 t；当前 `applySmallArmorPoseSolution()` 里 `armor.tvec` 是原始 t，`distance` 用的是扣掉 `g_camera_front_len` 的副本（本仓库当前该值为 0），所以 `solution.tvec`/`armor.tvec` 都是可用的原始值。
- 输出只写新字段；不要改 `target.yaw`（控制 yaw）、`target.pitch`、`target.roll`、`protocol`。

### 5.2 插入位置

当前 `main.cpp` 的选择流程（2026-12-29 版本）：

- 约 305 行：`a.pnp = solveSmallArmorPnP(observedPoints, K, D);`；
- 约 310 行：先用 `preferredIndex` 调 `applySmallArmorPoseSolution(a, ...)` 做显示/候选字段；
- 约 356～378 行：`target` 确定后，`poseSelector.select(selectedArmor.pnp)` → `applySmallArmorPoseSolution(selectedArmor, solutionIndex)` → `poseSelector.accept(...)` → `target.yaw = selectedArmor.yaw_err; target.pitch = ...; target.roll = 0`。

第一版建议：

1. 只对**最终选中的目标/解**做优化（在 `poseSelector.select` 和 `applySmallArmorPoseSolution` 成功之后），避免每块板、每个 IPPE 解都算。
2. 把结果存到新增字段，例如：
   - `Armor::yaw_opt`（法向 yaw 优化值，单位度）
   - `Armor::yaw_opt_ok`、`Armor::err_pnp`、`Armor::err_opt`
   - 可选 `std::array<cv::Point2d,4> proj_opt`
3. 第一版**不覆盖** `selectedArmor.yaw`，也**不覆盖** `selectedArmor.pnp.solutions[...]` 的 `R_camera_from_armor`、`tvec`、`armorNormalYawDeg`；只显示/记录/比较。这样不改变当前跟踪器过滤、selector 连续性、roll/控制误差和协议。
4. A/B 通过后再决定是否让 `Armor::yaw`（`normalReliable` 和 `target_tracker` 的 60° 门限）改用优化值；那是独立改动，要重新测跟踪/选目标。
5. 如果优化结果很差/不通过门限：回退 `yawPnpDeg`，不要产生 NaN 或异常。

**不要**把优化放进 `solveSmallArmorPnP()` 里对每个解都做：Pi 3B 上会翻倍消耗，而且会把“质量精修”和“双解生成/选择”耦合在一起。

### 5.3 与双 IPPE 解/时序选择的关系

- 当前 `SmallArmorPoseSolution` 有两组解，`SmallArmorPoseSelector` 用误差 + 连续性选择。优化器第一版只作用于**选中解**；这样对现有选择逻辑侵入最小。
- 可选研究（不是第一版）：对两组解分别做约束优化，用“固定 pitch/roll 模型下的误差”作为第三组判据；或者看优化后的法向 yaw 是否更符合时序。**必须**先证明不会破坏 `ambiguous` 和现有选择。
- 近正面时两组解误差可能很近，优化后的法向 yaw 也可能仍不可区分；不要在 `ambiguous=true` 时宣称“已经解决”。

### 5.4 与 roll/三轴的关系

- 当前 `computeEulerErrors()` 的 roll 来自 `R_camera_from_armor.col(2)`；学长模型固定 roll=0。第一版不要覆盖 R；这样 roll 仍是原 PnP 的 roll，只是不发送（`target.roll=0`）。
- 如果以后要让优化模型直接替代姿态（得到受限的 R），必须重新定义/验证 roll 和第三轴；不要悄悄把 `rollErrDeg` 变成 0。
- 当前 `yawErrDeg`/`pitchErrDeg` 由 `tvec` 方向计算，与法向 yaw 精修独立；本次不改变它们的公式。

---

## 6. Pi 3B 性能与适配

**目标：验收要求 ≥15 fps；任务书写 Pi 3B，实际若用 Pi 4B 性能更好，但按 3B 的预算设计。** Pi 3B 比 4B 慢很多（CPU/内存都弱），当前代码每帧已经要对每个候选做 `solvePnPGeneric`（最多两组解）+ `projectPoints`，再加优化必须省。

建议：

1. **只对最终选中的目标做一次**（不是每块板、不是两个解都做）。
2. **搜索窗**：
   - 第一版可先全范围 `[-85°,+85°]`、步长 2°（86 个候选）+ GN 5 次，测耗时；
   - 若慢，改成以上一帧优化 yaw 为中心 ±25°～30°、步长 1°～2°；最优落在窗口边缘/误差大/目标刚恢复时回退全范围；
   - 或每 N 帧做一次全范围，其余用窄窗。
3. **内循环**：去畸变 + 纯针孔 + 解析雅可比；预计算 `R0·P_i`、fx/fy/cx/cy；不要每候选调用 `cv::projectPoints`、不要构造 cv::Mat/Rodrigues；避免动态分配。
4. **迭代**：GN 5～8 次足够；步长限幅；一维直接除。停止条件温和。
5. **线程**：优化在主循环；不要放进 `AimLink` 的 50Hz 发送线程；不要阻塞其 20ms 节拍。当前 `AimLink` 在视觉超过 100ms 没更新时会主动发 `target_ok=0`（`aim_link.cpp` 约 79～82 行）；如果优化让主循环变慢到 >100ms，会出现目标闪烁，必须在 Pi 3B 上实测。
6. **测量**：用现有 `cv::getTickCount`/`processMs`/FPS 统计；分别测优化关闭/开启；`GIMBAL_HEADLESS=1` 关窗测控制帧率（摄像头模式仍会开串口），视频模式可离线测。
7. **不要**为了算 yaw 优化而改变检测/PnP/协议；若性能不够，宁可默认关闭，也不要让主链路掉到 15 fps 以下。

---

## 7. 先验适用条件与风险（必须写进报告）

1. **先验属于世界/云台系**：`pitch=15°、roll=0` 是相对地面/机器人底盘的安装姿态。当前 Pi 代码没有云台 yaw/pitch 角度，也没有 IMU 数据（v1.0 协议只有视觉→电控的角度、电控→视觉的颜色字节）。相机装在云台（两轴）上，云台俯仰时，装甲板相对相机的有效 pitch 会变（约 15° − 相机 pitch）。还在相机系固定 15° 会把俯仰误差算进 yaw，产生偏差（云台俯仰越大、目标 yaw 越大，偏差可能越明显）。
   - 如果相机在测试/验收时基本水平，相机系版本可用，但要写清假设；
   - 如果云台会俯仰：最好拿到云台角度/IMU，再做世界系（参考 `sp_vision_25` 的 `R_gimbal2world` 等）；
   - 没有角度/IMU 时，可把“yaw + 有效 pitch”作为两参数扩展做调研，但那是另一个方案，不是学长原版 1 维；先不要复杂化。
2. **roll=0**：当前代码已计算 roll；本优化固定 roll=0。不要把优化模型直接替代现有 R（会改 roll/第三轴）。
3. **当前考核只小装甲板**：模型 135/55；不要切 225 大板。平衡板/前哨站（pitch=−15°）不适用；当前无数字识别，无法按 3/4/5 跳过。若验收目标可能包含它们，必须说明未覆盖。
4. **相机方向/内参**：图像 x 轴要对应云台 yaw、y 轴对应 pitch；侧装必须转正/重标。`camera.yml` 是 640×480 的 Pi 相机内参（fx=630.63, fy=628.99, cx=325.73, cy=226.06；D=[0.2471, −0.7225, −0.00611, −0.000579, 0.4192]；RMS≈0.4846 px）。不要用海康/笔记本内参。
5. **双解/近正面**：`ambiguous` 是观测本身的歧义；额外先验可以帮选 yaw，但不能创造信息。别把 `ambiguous` 当成“已解决”。
6. **固定 t 的偏差**：t 有误差（标定/`g_camera_front_len` 修正/模型宽度）会传到 yaw；优化用原始 `tvec`/`solution.tvec`，不要用 `distance` 反推（本仓库当前 `g_camera_front_len=0`，旧工程可能设为 3 cm）。
7. **协议**：法向 yaw 不是控制 yaw；不要把优化值塞进 v1.0 的 yaw 字段。详见同目录 `yaw优化_协议与边界注意.md`。

---

## 8. 测试与验收

### 8.1 合成自检（不需要相机）

- 用当前 `K/D` 和 135/55 模型，给定真值法向 yaw（如 −75°～+75°）、t（如 1～2.5 m），生成 4 个观测点，加 0.5/1/2 px 噪声。
- 走当前 `solveSmallArmorPnP()` 得到 `armorNormalYawDeg`；再用优化器得到 `yawOptDeg`；比较平均/最大 yaw 误差。
- **验证控制 yaw 不变**：优化前后 `yawErrDeg/pitchErrDeg`（tvec 方向）应完全不变；`target.yaw`（协议发送值）不应因优化改变。
- **错误 pitch 测试**：用 5° 或 25° 有效 pitch 生成，仍用 15° 模型优化，记录 yaw 偏差，量化 §7 的风险。
- 两组 IPPE 解、近正面、`ambiguous` 场景；确保不崩、不 NaN、不把 `ambiguous` 错误清除。
- 现有 `tools/test_small_armor_pnp.cpp` 可扩展，或新加独立 test 目标；不要改动相机/串口代码。

### 8.2 实拍/视频 A/B

- 用 Pi 现有 2 m 视频/实时摄像头；记录优化开关两种情况的 `armorNormalYawDeg` vs `yawOptDeg`：均值/标准差/相邻帧跳变率。
- 记录 `errPnpMeanPx`（同一固定 pitch/roll 模型）和 `errOptMeanPx`；不要与当前 `reprojectionRmsePx` 直接比。
- 观察 `ambiguous` 帧、近正面、侧视、目标快速转动时优化是否稳定；失败时是否回退。
- **回归**：识别、双解选择、`target_ok`、50Hz、CRC、颜色切换、丢失恢复、roll=0 发送、跟踪行为不变。
- 如果在 A/B 后要让优化值参与 `target_tracker` 的 `|yaw|<60` 或 `Armor::yaw`，单独测一轮，别和第一版混在一起。

### 8.3 Pi 3B 性能

- 编译/运行目标：`app` + 独立 test；`cmake --build build -j1`（3B 内存/散热有限，-j4 可能吃紧）。
- 测优化开/关的 `processMs`、FPS（长跑 1 分钟/10 分钟）；验收要求 ≥15 fps，建议留余量。
- 测主循环是否接近 100ms；`AimLink` 失效保护是否被触发（若优化使帧间隔 >100ms，会出现 target_ok 闪烁）。
- 如果 3B 上跑不动：默认关闭优化（或只记录/低频），不要牺牲主链路。

### 8.4 建议验收门槛（先记录数据再定）

- 合成自检：优化平均法向 yaw 误差 ≤ PnP（同噪声下），或至少不劣于；控制 yaw/协议完全不变。
- 实拍静态：法向 yaw 抖动（相邻帧差的标准差/跳变率）相对 PnP 改善或至少不恶化。
- 优化误差 `errOptMeanPx` 大多数帧在 2～3 px 内（按角点噪声调）。
- 性能：≥15 fps；优化开销可接受；无 target_ok 闪烁。
- 回归：双解选择/`ambiguous` 不退化；识别/协议/颜色/丢失恢复不变。

---

## 9. 交付物与推荐顺序（给接手 AI）

1. 先只读：`small_armor_pnp.*`、`main.cpp` 选择流程、`target_tracker.cpp` 过滤、`protocol.*`、`aim_link.cpp`。
2. 新建独立优化模块 + 合成自检；用当前 `K/D`、135/55 模型、当前 `SmallArmorPoseSolution`。
3. 第一版只对“最终选中解”计算，存独立字段，默认不覆盖任何现有字段/协议；显示 `yawPnp/yawOpt/err`。
4. 在 Pi 3B 上测自检、视频 A/B、FPS/`processMs`、回归；决定是否启用/是否参与过滤。
5. 报告：改了哪些文件；`target.yaw/pitch/roll` 未变的证据；`armorNormalYawDeg` 对比；`ambiguous`/双解回归；性能；先验坐标系限制（§7）；未覆盖（平衡板/前哨站/大装甲）。

---

## 附录 A：公式速查

```text
相机系 C：x 右，y 下，z 前。
装甲板系 A：x 法线，y 左，z 上。
小装甲板物点（与当前 solveSmallArmorPnP 一致）：
  LB=(0,+w/2,-h/2), LT=(0,+w/2,+h/2),
  RT=(0,-w/2,+h/2), RB=(0,-w/2,-h/2)
  w=0.135 m, h=0.055 m
观测点顺序：左灯条下端、左灯条上端、右灯条上端、右灯条下端

R(ψ) = [ cp·sψ  -cψ   sp·sψ ]
       [ sp      0    -cp   ]
       [ cp·cψ   sψ   sp·cψ ]
n = R·e1 = (cp·sψ, sp, cp·cψ)
ψ = atan2(n.x, n.z) = armorNormalYawDeg

R(ψ) = Ry(ψ)·R0(p)
Ry(ψ) = [ cψ 0 sψ ; 0 1 0 ; -sψ 0 cψ ]
R0(p) = [ 0 -1 0 ; sp 0 -cp ; cp 0 sp ]

X_i(ψ) = R(ψ)·P_i + tvec（原始 tvec）
p̂_i = project(X_i, K, D)
E(ψ) = Σ||p̂_i - p_i^det||²
J = dr/dψ ∈ R^8
GN: Δψ = -(JᵀJ + λ)^-1 Jᵀ r，ψ ← ψ + clamp(Δψ, ±Δmax)
（一维：H=JᵀJ+λ 是标量，Δψ = -Jᵀr / H）
```

## 附录 B：当前文件/参考索引

| 内容 | 位置 |
|---|---|
| 当前 PnP 接口/双解/selector | `lib/small_armor_pnp.hpp`、`src/small_armor_pnp.cpp` |
| 当前三轴误差与法向 yaw | `src/small_armor_pnp.cpp` 的 `computeEulerErrors()`（约 84～116 行） |
| 当前 PnP 选择器 | `SmallArmorPoseSelector::select/accept`（约 263 行起） |
| 把所选解写入 Armor | `src/armor.cpp` 的 `applySmallArmorPoseSolution()`（约 190～213 行） |
| 当前主循环 PnP/选择/发送 | `src/main.cpp` 约 298～382 行 |
| 跟踪过滤 `|a.yaw|<60` | `src/target_tracker.cpp` 约 37 行 |
| 协议打包/CRC | `src/protocol.cpp`；`lib/protocol.hpp` |
| 50Hz/100ms 保护 | `src/aim_link.cpp` 约 67～98 行 |
| 协议说明（已有） | `docs/项目说明.md` §5～§8；根目录 `舵机云台装甲板识别协议.md` |
| 同济开源参考 | `D:\Codex\RM大考核\sp_vision_25\tasks\auto_aim\solver.cpp` 的 `optimize_yaw`（约 196～218 行）、`reproject_armor`（约 90～127 行） |
| 本地已测试实验版（相机系，海康/OpenCV5，仅参考数学） | `D:\Deepseek\deepseek harness\OpenCV学习\OpenCV_learn_second\src\main3_yaw_opt.cpp`（`armorRotation`/`optimizeArmorYaw`/`runSelfTest`） |
| 本地旧版完整说明（Pi 4B/Hikvision 语境；本文以本仓库为准） | `D:\Deepseek\deepseek harness\OpenCV学习\装甲板yaw优化_完整思路与树莓派落地_2026-12-31.md` |
