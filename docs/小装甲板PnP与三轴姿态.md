# 小装甲板 PnP 与三轴姿态

## 1. 范围

当前考核目标已经确认为小装甲板，因此 PnP 固定使用：

- 两根灯条中心距：135 mm；
- 灯条中心上下间距：55 mm；
- 不根据画面中的 Large/Small 分类切换 225 mm 模型。

本次只实现完整视觉观测，不改变视觉到电控的 12 字节帧格式。roll 已经计算并保存在
`Armor::roll_err`，但 `TargetTracker` 仍向协议发送 `roll=0`。在真实相机上确认
“右翼下沉为正”以及电控第三轴 PID 方向后，再单独打开 roll 输出。

## 2. 坐标与旋转约定

相机坐标：

```text
x：画面向右
y：画面向下
z：沿光轴向前
```

装甲板物体坐标：

```text
x：板面法线
y：画面向左
z：沿灯条向上
```

`R_camera_from_armor` 和 `tvec` 满足：

```text
p_camera = R_camera_from_armor * p_armor + tvec
```

单位均为米。旋转矩阵由 `rvec` 经 Rodrigues 变换得到。

## 3. 三轴相对控制误差

三轴顺序固定为 yaw → pitch → roll：

- yaw：右转为正；
- pitch：抬头为正；
- roll：右翼下沉为正。

令 `d = normalize(tvec)`：

```text
yaw   = atan2(d.x, d.z)
pitch = atan2(-d.y, sqrt(d.x^2 + d.z^2))
```

装甲板物点 `+z` 沿灯条向上，因此 `R_camera_from_armor.col(2)` 是画面中装甲板的上方向。
将它变换到完成 yaw、pitch 后的相机坐标：

```text
u1 = Rx(-pitch) * Ry(-yaw) * R_camera_from_armor.col(2)
roll = atan2(u1.x, -u1.y)
```

装甲板法线 yaw 另存为 `armorNormalYawDeg`，只用于判断 PnP 朝向和分析，不能拿来代替
控制 yaw。

## 4. 两组 IPPE 解

`solveSmallArmorPnP()` 调用 `cv::solvePnPGeneric(... SOLVEPNP_IPPE)`，最多保留两组
`tvec.z > 0` 的解。每组解独立保存：

```text
rvec / tvec
R_camera_from_armor
重投影 RMSE（像素）
最大重投影误差（像素）
armorNormalYawDeg
yawErrDeg / pitchErrDeg / rollErrDeg
```

重投影误差通过把四组物体点重新 `projectPoints`，再与观测点计算距离得到。它不是
`solvePnP` 的优化代价函数本身，便于跨解直接比较，单位是像素。

## 5. 近正面防跳变

单帧重投影误差不能总是区分两组镜像位姿，尤其目标接近正面时两者误差可能只差不到
一个像素。`SmallArmorPoseSelector` 因此保存上一帧已接受目标的选择结果：

1. 两组解误差差超过 `max(0.25 px, 2% * 最小误差)` 时，仍选重投影更小的解。
2. 两组解误差接近时，选择与上一帧旋转和平移更连续的解。
3. 两组解误差接近且旋转相差至少 10° 时，`ambiguous=true`。
4. 没有目标超过 10 帧后清空先验；短时遮挡保留历史，便于重捕后继续连续选择。

`ambiguous=true` 表示观测本身存在物理歧义，并不表示选择器失败。历史先验可以减少
跳变，但不能凭空创造深度或姿态可观测性。

## 6. 当前输出位置

- `Armor::pnp.solutions[0/1]`：两组 IPPE 解。
- `Armor::pnp.activeSolution()`：首帧首选解，或时序选择后的最终解。
- `Armor::pnp.ambiguous`：当前帧是否存在近等误差、明显不同的两组解。
- `Armor::tvec / yaw_err / pitch_err / roll_err`：最终选中解的快捷字段。

离线测试和摄像头模式都会计算两组解；只有最终选定用于跟踪的目标会更新连续先验。

## 7. 验证

不需要相机即可运行合成投影测试：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1 --target test_small_armor_pnp
./build/test_small_armor_pnp
```

测试覆盖：

- 已知 `tvec`、零 roll 和小 roll 的合成投影恢复；
- 重投影 RMSE；
- 目标偏离光轴时 yaw/pitch 指向与 roll 解耦；
- 近等误差时选择器优先保持上一帧姿态，而不是跳向另一组镜面解。

## 8. 参考资料

- OpenCV `solvePnPGeneric`、`SOLVEPNP_IPPE` 与 `projectPoints` 文档。
- Collins 与 Bartoli 的 IPPE：平面目标产生两个候选姿态的原始方法。
- 工作区 `sp_vision_25/tasks/auto_aim/solver.cpp`：把 PnP 得到的旋转和平移保存为
  独立位姿，再做坐标系变换；本项目的 `R_camera_from_armor + tvec` 采用相同分层。
- 工作区 `sp_vision_25/tasks/auto_aim/tracker.cpp`：候选选择和状态估计分开；本项目
  的 IPPE 解选择器也只为当前跟踪目标维护先验。
