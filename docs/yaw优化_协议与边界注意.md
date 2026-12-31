# yaw 优化接入时的协议与边界（冻结项）

- 日期：2026-12-31
- 适用：`rm-gimbal-2026` 当前代码（小装甲板 / 双 IPPE 解 / 时序选择 / v1.0 协议已接入）。
- 目的：在接入“法向 yaw 一维精修”时，**不要动坏**已经接通的协议、角度语义、线程和失效保护。本文是接入 yaw 优化时的检查清单；协议本身的完整说明见 `docs/项目说明.md` 第 5～8 节和根目录 `舵机云台装甲板识别协议.md`。

---

## 0. 设计意图（为什么协议长这样）

- **发误差角，不发绝对姿态**：云台是视觉闭环；STM32 只需要“目标相对光轴往哪偏多少”去做 PID/手动/回中。视觉不负责舵机 PWM 和绝对角度。
- **0.01° 的 int16**：`±180°→±18000`、`±90°→±9000`，在 int16 内覆盖协议范围且分辨率够用；STM32 解析简单。
- **大端**：与电控端约定一致；C++ 打包时先写高字节。
- **CRC16/CCITT-FALSE + 0D 帧尾**：串口线上有噪声/丢字节风险；CRC 覆盖全部有效载荷，帧尾只作固定结束标记（不是分隔符），接收端按固定长度 + CRC 校验，坏帧整帧丢弃。
- **50Hz + 无 ACK**：视觉感知可能只有 15～30fps，发送线程按 50Hz 重发最近一帧；不要求 ACK/重传，单帧丢失可由下一帧/STM32 侧超时保护吸收。
- **`target_ok` + 100ms 失效保护**：没有目标时电控不能用旧角度继续控制；视觉端超时主动发 0，STM32 侧也应独立做超时保护。
- **颜色反向单字节**：电控→视觉最简命令；没有帧头/CRC/ACK，因此不能和“手动/自动”的 0/1 复用同一根 RX 线。

理解这些意图，就知道“拉取/解析协议”和“yaw 质量优化”是两件事：**协议只管把控制误差可靠送到 STM32；学长 yaw 优化是 PnP 内部的质量精修，不改变协议字段的含义。**

---

## 1. 当前协议（冻结，不要改）

视觉 → 电控：固定 12 字节，50Hz，115200 8N1，`/dev/serial0`。

```text
AA 55 | target_ok | yaw(2B) | pitch(2B) | roll(2B) | CRC高 | CRC低 | 0D
```

- 字节序：所有多字节字段**大端**；
- 角度：**误差角**，单位 0.01°，有符号 int16；
  - yaw：目标在右为正，协议范围 ±180.00°；
  - pitch：抬头为正，范围 ±90.00°；
  - roll：右翼下沉为正，范围 ±180.00°；
- `target_ok=1` 有目标，`0` 无目标；为 0 时电控不得用角度控制（当前视觉发 0）；
- CRC：CRC-16/CCITT-FALSE（poly 0x1021，init 0xFFFF，不反转，xorout 0），覆盖前 9 字节（AA 55 到 roll 低字节），**高字节在前**；
- 帧尾只 `0D`（`0D` 是帧尾，不是分隔符；没有 `0A` 或长度字段）；
- 50Hz 固定节拍（20ms 一帧），无 ACK、无重发；
- 当前采样帧（已核对）：

  ```text
  AA 55 01 00 64 FF 9C 00 00 02 3E 0D
  → target_ok=1, yaw=+1.00°, pitch=-1.00°, roll=0, CRC=0x023E
  ```

- 视觉超过 100ms 没更新时，`AimLink` 发送线程主动发 `target_ok=0`（`src/aim_link.cpp` 约 79～82 行）。这可能是**帧率变慢**而不是目标丢失；测量时要区分。

电控 → 视觉（反向单字节，同一 UART 的 RX，STM32 PA9 → Pi GPIO15/pin10 + GND）：

```text
0 → 红色
1 → 蓝色
其他字节忽略
```

- 没有帧头、CRC、ACK；
- 如果同一根 RX 还要发“手动/自动”的 0/1，会和颜色命令冲突，必须另开一路或加类型/帧头；
- 当前视觉默认颜色是蓝（以代码为准）。

代码位置：

| 内容 | 文件 |
|---|---|
| 12 字节打包 / CRC | `src/protocol.cpp`（约 24～41 行）；`lib/protocol.hpp` |
| 50Hz 发送 / 100ms 保护 / 颜色线程 | `src/aim_link.cpp`（约 47～98 行）；`lib/aim_link.hpp` |
| 颜色接收 | `src/color_receiver.cpp` |
| 串口打开与读写 | `src/serial_port.cpp` |

---

## 2. 协议里的角度是什么（与 yaw 优化的关系）

**协议里的 `yaw/pitch` 是“目标相对相机光轴的方向误差”，不是装甲板法向的朝向。**

当前 `computeEulerErrors()`（`src/small_armor_pnp.cpp` 约 84～116 行）的公式：

```text
d = tvec
yawErrDeg   = atan2(d.x, d.z)                 // 右转为正
pitchErrDeg = atan2(-d.y, sqrt(d.x^2 + d.z^2)) // 抬头为正
rollErrDeg  = 由 R_camera_from_armor.col(2) 变换后 atan2(u.x, -u.y) // 右翼下沉为正
```

- `yawErrDeg/pitchErrDeg` 由 **tvec 方向**决定，是控制误差；
- `armorNormalYawDeg = atan2(R(0,0), R(2,0))` 是**板面法向 yaw**，存到 `SmallArmorPoseSolution`，同时 `Armor::yaw` 也是它；只用于分析/`normalReliable`/跟踪过滤，**不进协议**；
- 学长说的“4 点 PnP 的 yaw 有噪声 → 重新算 yaw”指的是**板面法向 yaw**，不是控制 yaw；
- 所以本次 yaw 优化只精修 `armorNormalYawDeg`（或新字段 `armorNormalYawOptDeg`）；**不要**改 `yawErrDeg/pitchErrDeg` 的公式，**不要**把优化 yaw 写入协议 `yaw`；
- 当前 `main.cpp` 约 369～371 行发送 `target.yaw = selectedArmor.yaw_err; target.pitch = selectedArmor.pitch_err; target.roll = 0.f;`。`rollErrDeg` 虽然已算出，但协议仍发 0；先不要打开第三轴，除非电控确认了符号/量程/闭环。

> 记住：协议 `yaw` ≠ `armorNormalYawDeg`。如果让优化后的法向 yaw 参与 `target_tracker.cpp` 的 `|a.yaw| < 60` 或 `Armor::yaw`，它会改变目标选择，从而间接改变发送帧；这是独立改动，必须单独 A/B，第一版不要混进去。

---

## 3. 当前主流程与插入点（不要破坏）

```text
main.cpp
  ├─ 读摄像头（libcamerasrc 640×480@30）
  ├─ light / armor 检测与配对
  ├─ 对每个 armor：a.pnp = solveSmallArmorPnP(4 点, K, D)   ← 双 IPPE 解
  ├─ 先用 preferredIndex 调 applySmallArmorPoseSolution(a, ...)  （显示/候选）
  ├─ target = selectAimTarget / TargetTracker
  ├─ 对目标：poseSelector.select(selectedArmor.pnp)
  │          applySmallArmorPoseSolution(selectedArmor, solutionIndex)
  │          poseSelector.accept(...)
  │          target.yaw = selectedArmor.yaw_err
  │          target.pitch = selectedArmor.pitch_err
  │          target.roll = 0
  ├─ link.publishTarget(target.found, target.yaw, target.pitch, target.roll)
  └─ 显示/录制
```

第一版 yaw 优化的接入建议：

- 在 `poseSelector.select()` + `applySmallArmorPoseSolution()` 成功之后，用**最终选中解**的 `tvec`（原始值）和 `armorNormalYawDeg` 调用优化；
- 结果写入新增字段（如 `yaw_opt`、`yaw_opt_ok`、`err_pnp`、`err_opt`、`proj_opt`）；
- **不覆盖** `selectedArmor.pnp.solutions[...]` 的 `R_camera_from_armor`、`tvec`、`armorNormalYawDeg`；
- **不覆盖** `selectedArmor.yaw`（第一版）和 `target.yaw/pitch/roll`；
- **不改变** `SmallArmorPoseSelector` 的选择、`ambiguous` 语义、`target_ok`、协议；
- 只显示/记录 `yaw_pnp` vs `yaw_opt`、`err_pnp` vs `err_opt`，先看数据。

`applySmallArmorPoseSolution()`（`src/armor.cpp` 约 190～213 行）会把解的 `armorNormalYawDeg` 写进 `armor.yaw`、控制误差写进 `yaw_err/pitch_err/roll_err`，并扣 `g_camera_front_len` 算 `distance`。注意：

- `armor.tvec` / `solution.tvec` 是**原始 tvec**（米）；
- `armor.distance` 用的是扣掉 `g_camera_front_len` 的副本（本仓库当前该值为 0；旧工程可能设为 3 cm）；
- yaw 优化用**原始 tvec**，不要用 `distance` 反推；
- 当前 `armor.yaw`（法向）会被 `target_tracker.cpp` 约 37 行的 `std::abs(a.yaw) > 60.0` 过滤；修改它等于改目标选择，先别做。

---

## 4. 线程与时间（Pi 3B 注意事项）

- `AimLink` 的发送线程固定 20ms 节拍；**yaw 优化必须在主循环，不能放进发送线程**，否则会破坏 50Hz/串口节拍；
- 主循环每完成一次 `publishTarget()` 才更新 `stampMs_`；如果主循环超过 100ms 没有更新，发送线程会自动发 `target_ok=0`。因此优化导致的卡顿会表现成“目标时有时无”，不要误判成检测/识别问题；
- Pi 3B 上先测优化开/关的 `processMs` 和 FPS；验收要求 ≥15 fps。如果 3B 跑不动，默认关闭优化或只记录/低频，不要牺牲主链路；
- `GIMBAL_HEADLESS=1` 可关窗口测控制帧率（摄像头模式仍会打开串口）；视频模式没有串口，适合离线 A/B；
- 颜色命令来自另一个线程（`colorLoop`）；不要因为 yaw 优化改动颜色字节或 `g_detect_color`。

---

## 5. 不要改的清单

- [ ] 不改 12 字节帧格式、字段顺序、字节序、单位、范围、帧尾；
- [ ] 不改 CRC 多项式/初值/覆盖范围/高低字节顺序；
- [ ] 不改 50Hz、115200 8N1、`/dev/serial0`；
- [ ] 不改 `target_ok`、100ms 失效保护、无 ACK/无重发；
- [ ] 不改颜色单字节（0/1）及其串口/接线；
- [ ] 不改 `yawErrDeg/pitchErrDeg` 公式与协议 `yaw/pitch`；
- [ ] 不改 `target.roll=0`（除非用户明确要开第三轴并完成电控确认）；
- [ ] 不改 `target_tracker`/`SmallArmorPoseSelector` 的选择逻辑作为第一版；
- [ ] 不把优化后的法向 yaw 当成控制 yaw 发出去；
- [ ] 不把 `a.yaw`/`armorNormalYawDeg` 与 `yawErrDeg` 混淆；
- [ ] 不把优化结果覆盖 `R_camera_from_armor`（会改 roll/三轴和 selector 连续性）；
- [ ] 不改检测阈值、PnP 双解生成、`ambiguous` 语义（除非另立任务）。

---

## 6. 协议不变性的验收方法

1. **回归**：优化关闭/开启，保持同一段视频、同一目标，记录发送帧（或 `publishTarget` 入参）：
   - `target_ok` 相同；
   - `target.yaw/pitch/roll` 相同（因为本优化不碰控制 yaw/roll）；
   - CRC 样例仍为 `AA 55 01 00 64 FF 9C 00 00 02 3E 0D`；
   - 50Hz 发送节拍与 100ms 保护正常。
2. **注意间接影响**：如果优化值被用于 `Armor::yaw` 的 60° 过滤或 `TargetTracker` 选择，`target_ok` 和发送帧可能变——这属于第二阶段的改动，必须单独测试并在报告中写明。
3. **颜色**：电控发 0/1，确认 `requestedColor()` 与检测颜色切换仍正常。
4. **丢失**：目标移出画面/超过 100ms，确认 `target_ok=0` 且角度 0。

---

## 7. 一句话总结

**协议只传“目标方向误差”；学长方法精修的是“装甲板法向 yaw”。把两者分开：优化值单独存、单独显示、单独 A/B；协议、控制误差、roll=0、双解选择、50Hz/100ms 全部保持不动。**
