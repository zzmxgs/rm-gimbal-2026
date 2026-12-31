# 跟踪滤波方案：同济思路与 Pi 3B 适配

- 状态：方案记录，尚未替换当前 `TargetTracker`
- 日期：2026-12-31
- 目标：在不引入 IMU、World 坐标和整车 EKF 的前提下，改善小装甲板三轴相对角的平滑、异常帧抑制、丢失恢复和延迟评估。

## 1. 同济方案的可借鉴点

同济 `tasks/auto_aim/target.cpp` 使用 11 维 EKF，估计整车旋转中心的
`x/vx/y/vy/z/vz`、小车旋角 `angle/omega`、半径和装甲板几何偏置。它服务于
多装甲板、整车旋转、小陀螺和弹道提前量，不能直接用于当前只有一块小装甲板的云台。

值得移植的是方法和工程质量控制：

1. 每轴状态包含位置与速度，用角加速度过程噪声吸收机动。
2. 每帧有时间戳，预测和观测按真实 `dt` 更新。
3. 测量噪声按姿态质量和距离调整，而不是所有 PnP 测量等权。
4. 用 NIS 新息检验识别异常测量。
5. 使用 `lost / detecting / tracking / temp_lost` 状态机管理初始化、短暂遮挡、
   长时间丢失和重新捕获。
6. 只对需要补偿的已确认延迟预测未来；预测值不用于目标已经丢失后的闭环输出。

## 2. 推荐的六状态线性卡尔曼

```text
x = [yaw, pitch, roll, yaw_rate, pitch_rate, roll_rate]
z = [yaw_measurement, pitch_measurement, roll_measurement]
```

状态转移为每轴匀速角速度模型：

```text
angle(k+1) = angle(k) + rate(k) * dt
rate(k+1)  = rate(k)
```

过程噪声使用分段白噪声：

```text
Q_axis =
[ dt^4 / 4   dt^3 / 2 ]
[ dt^3 / 2   dt^2     ] * acceleration_variance
```

与当前三个独立一维 Kalman 相比，六状态滤波器保留角度与角速度、三轴之间的协方差，
并在一次 3 维观测更新中同时估计三个角度及角速度。固定 6 维状态只需要求逆 3×3
矩阵，适合 Pi 3B，不需要引入 Eigen 或同济的动态 11 维 EKF。

## 3. 目标关联与控制角估计分开

- 第一层继续用相机系 `x/y/距离` 选择同一块小装甲板。
- 第二层只对选中目标的协议 yaw、pitch、roll 做六状态跟踪。
- 控制 yaw 来自 `tvec`，不是 PnP 法向 yaw；未来法向 yaw 优化也不能直接写入控制 yaw。
- `yaw/pitch/roll` 的观测按现有 `GimbalErrorMapper` 产生。

## 4. 测量质量与 NIS

更新前计算：

```text
innovation = z - Hx
S = HPH^T + R
NIS = innovation^T S^-1 innovation
```

建议按测量质量调整 `R`：

- 重投影误差增大时提高测量噪声；
- IPPE `ambiguous=true` 时提高噪声；
- `rollCrossCheckOk=false` 时重点降低 roll 权重；
- 可选的固定 `R` 作为第一阶段基线，避免一次加入过多参数。

单帧 NIS 过高时只预测、不吸收该观测；连续异常达到阈值时判为不可靠目标。
阈值应采用正确自由度的卡方分位数并从实测数据校准，不直接复制同济代码中的
`0.711` 数值。

## 5. 丢失与初始化策略

建议状态机：

```text
LOST -> DETECTING -> TRACKING -> TEMP_LOST -> TRACKING/LOST
```

- `DETECTING` 可先积累 2～3 帧有效观测，减少捕获瞬间的噪声尖峰。
- 没有视觉观测时仍立即发送 `target_ok=0`。
- `TEMP_LOST` 只保留内部状态，方便重新捕获，不继续控制舵机。
- 长时间丢失或 `dt` 明显异常时重置。
- roll 跨 ±180° 时按圆形角度展开；协议输出 roll 的开关仍保持关闭。

## 6. 延迟预测

六状态滤波器可输出三个角速度，但第一版不应直接使用预测提前量。应先测出：

- 相机曝光到图像可用；
- 检测/PnP/映射/滤波；
- 串口 50 Hz；
- STM32 控制与舵机响应。

只有确认总延迟且闭环稳定后，才考虑按固定时间预测小提前量。

## 7. 离线落地与验收

替换 Pi 主循环前，先记录真实 Pi Camera 数据并保存每帧：

```text
timestamp、原始 yaw/pitch/roll、重投影误差、IPPE 两解误差、
ambiguous、roll 交叉检查、目标位置
```

同一数据离线比较当前 3 个一维滤波器和六状态滤波器的：

- 静止 1 分钟角度标准差与峰峰值；
- 匀速横移的跟随误差和延迟；
- 异常帧 NIS 拒绝情况；
- 遮挡重捕时间；
- Pi 3B 的矩阵计算耗时。

只有离线数据和 Pi 实测都改善后，再替换 `TargetTracker` 中的三个角滤波器。
