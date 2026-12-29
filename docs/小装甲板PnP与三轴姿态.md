# 小装甲板 PnP、协议误差与三轴跟踪

## 1. 范围

最终视觉到电控协议为 v1.0：12 字节固定帧、115200 8N1、50 Hz，无 ACK。
协议发送的是**目标相对相机光轴的控制误差**，不是云台绝对姿态，也不是装甲板法线角。

字段约定：

- yaw：目标在右为正；
- pitch：目标在上、抬头为正；
- roll：右翼下沉为正；
- 单位 0.01°，大端 `int16`；
- 无目标时 `target_ok=0`，当前发送端将角度清零。

小装甲板 PnP 固定使用灯条中心距 135 mm、灯条中心上下间距 55 mm，不按
Large/Small 标签切换 225 mm 模型。

## 2. 模块分层

```text
灯条与装甲板几何
→ small_armor_pnp：双 IPPE、R/tvec、重投影误差、时序选择
→ gimbal_error_mapper：协议 v1.0 相对误差与 roll 交叉检查
→ target_tracker：目标关联与 yaw/pitch/roll 角度跟踪
→ AimLink/protocol：限幅、量化、打包、CRC、50 Hz 发送
```

### small_armor_pnp

只负责相机坐标系中的几何观测：

- 调用 `solvePnPGeneric(SOLVEPNP_IPPE)`；
- 最多保留两组正深度解；
- 输出 `rvec/tvec/R_camera_from_armor`；
- 输出重投影 RMSE 和最大重投影误差；
- 保留 `armorNormalYawDeg` 作为解质量分析，不把它作为控制 yaw；
- 根据上一帧姿态决定近等误差的 IPPE 解，并给出 `ambiguous` 标记。

### gimbal_error_mapper

负责把相机系观测变成协议已经确认的相对误差。当前 v1.0 保持：

```text
yawErr   = atan2(tvec.x, tvec.z)
pitchErr = -atan2(tvec.y, tvec.z)
```

这里不静默使用球形 pitch。旧公式可能在大角度横向偏转时与正式顺序 Euler 有差别，
但它是电控当前已经确认的字段语义。若未来升级为严格的 yaw→pitch→roll 相对旋转，
必须同时更新协议版本和电控解析/控制定义。

roll 的默认观测来自图像中左右灯条中心连线：

```text
dx = right.x - left.x
dy = right.y - left.y
roll = atan2(dy, dx)
```

图像 y 向下，因此右灯条更低时 roll 为正，正好对应“右翼下沉为正”。

PnP 的装甲板上方向 `R_camera_from_armor.col(2)` 会独立给出 `pnpRollDeg`，用于与
灯条连线的 `rollDeg` 做交叉检查。默认容差为 5°；超过时 `rollCrossCheckOk=false`，
便于发现 IPPE 歧义、错误投影或异常几何。

### target_tracker

先用 x、y、距离一维状态维持同一块装甲板，再对选中目标的 yaw、pitch、roll 做角度
跟踪：

- 有目标时更新角度滤波器；
- 丢失时立即返回 `found=false`，协议层马上发送 `target_ok=0`；
- 短时遮挡期间只保留内部预测，不拿预测驱动舵机；
- 连续丢失超过阈值后重置关联和角度状态；
- roll 内部按连续角度展开，避免 +179° 与 -179° 之间产生 358° 假误差。

roll 的协议输出目前仍被策略层固定为 0。角度跟踪和显示可以观察 roll，但在真实相机
确认右翼下沉符号和第三轴 PID 方向之前，不把它送进闭环。

## 3. 坐标与旋转

相机坐标使用 OpenCV 约定：

```text
x：画面向右
y：画面向下
z：沿光轴向前
```

装甲板物点坐标：

```text
x：板面法线
y：画面向左
z：沿灯条向上
```

PnP 的旋转和平移满足：

```text
p_camera = R_camera_from_armor * p_armor + tvec
```

距离为米，重投影误差为像素。协议出口才将角度转换为 0.01° 的整数。

## 4. 两组 IPPE 解

每组解独立保存：

```text
rvec / tvec
R_camera_from_armor
reprojectionRmsePx / reprojectionMaxPx
armorNormalYawDeg
```

时序选择规则：

1. 两组解误差差超过 `max(0.25 px, 2% × 最小误差)` 时，选误差更小的解。
2. 误差接近时，选择与上一帧旋转、平移更连续的解。
3. 误差接近且旋转相差至少 10° 时，`ambiguous=true`。
4. 短时遮挡保留先验，连续 10 帧无目标后清除。

`ambiguous=true` 说明本帧几何观测本身不唯一；历史先验只能防跳，不能消除平面位姿的
物理歧义。

## 5. 协议输出位置

- `Armor::pnp.solutions[0/1]`：两组 IPPE 候选。
- `Armor::pnp.activeSolution()`：当前选择解。
- `Armor::gimbal_error.yawDeg/pitchDeg/rollDeg`：协议相对误差。
- `Armor::gimbal_error.pnpRollDeg/rollDifferenceDeg/rollCrossCheckOk`：roll 交叉检查。
- `Armor::yaw_err/pitch_err/roll_err`：给现有目标选择和显示使用的快捷字段。
- `TargetTracker`：过滤后的 yaw/pitch 协议控制量；roll 只内部跟踪。

## 6. 验证

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1 --target test_small_armor_pnp test_gimbal_error_mapper test_target_tracker test_protocol_v1
./build/test_small_armor_pnp
./build/test_gimbal_error_mapper
./build/test_target_tracker
./build/test_protocol_v1
```

测试覆盖：

- 小装甲板合成投影、tvec、重投影误差和双 IPPE 候选；
- 近正面两组解连续性选择；
- v1.0 yaw、pitch 公式与右翼下沉为正的 roll；
- 灯条连线 roll 与 PnP roll 交叉检查；
- yaw、pitch、roll 角度平滑及 roll 跨 ±180°；
- 目标丢失立即无效、短时保持和长时重置；
- 12 字节黄金帧、丢目标安全帧、CRC、量化和限幅。

## 7. 参考资料

- OpenCV `solvePnPGeneric`、`SOLVEPNP_IPPE` 与 `projectPoints` 文档。
- Collins 与 Bartoli：Infinitesimal Plane-Based Pose Estimation。
- 工作区 `sp_vision_25/tasks/auto_aim/solver.cpp`：PnP、旋转平移和时间状态分离；
  本项目不引入其 IMU、World 坐标和整车 EKF。
- 工作区 `sp_vision_25/tools/math_tools.cpp`：Euler 顺序和奇异处理必须显式定义。
