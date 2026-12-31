# 法向 yaw 一维优化：合成自检、实拍 A/B 与 Pi 3B 报告

- 日期：2026-12-31
- 硬件：Raspberry Pi 3 Model B Plus Rev 1.3，64-bit Raspberry Pi OS
- 工具链：本机 OpenCV 4.10，`CMAKE_BUILD_TYPE=Release`，Pi 上使用 `-j1` 编译
- 范围：只优化最终选中 IPPE 解的法向 yaw；不改变控制 yaw、PnP 位姿、双解选择和 v1.0 协议

## 1. 实现结果

新增独立模块：

```text
lib/yaw_opt.hpp
src/yaw_opt.cpp
tools/test_yaw_opt.cpp
```

算法：

1. 使用选中解的原始 `tvec`，固定 `pitch=15°`、`roll=0`。
2. 固定小装甲板模型 135 mm / 55 mm。
3. 先对四个检测角点去畸变，优化内循环使用纯针孔投影和解析雅可比。
4. 在 `[-85°, +85°]` 内以 2° 步长粗搜。
5. 从粗搜最优点开始执行最多 6 次阻尼高斯-牛顿，单步最多 5°。
6. 回到原 `K/D` 用 `projectPoints` 反推四个角点。
7. 在同一固定 pitch/roll/tvec 模型下计算 `err_pnp` 和 `err_opt`。
8. 优化误差若比 PnP yaw 误差更差，则 `yaw_opt_ok=false` 并保留 PnP yaw。

接入方式：

- 只在 `SmallArmorPoseSelector` 与 `applySmallArmorPoseSolution` 成功后，对最终选中的目标/解执行一次。
- 结果写入独立 `Armor::yaw_opt`。
- 不覆盖 `Armor::pnp`、`Armor::yaw`、`tvec`、`R_camera_from_armor`、`yaw_err/pitch_err/roll_err`。
- 不赋写 `target.yaw/pitch/roll`，不进入 `AimLink` 或协议打包。
- 默认关闭计算；只有显式设置 `GIMBAL_YAW_OPT=1` 才运行。
- 该固定 pitch/roll 先验只对应比赛装甲板安装姿态；面对任意正对/倾斜的考核目标时，
  不把它的结果用于控制或作为通用姿态质量结论。
- `GIMBAL_YAW_OPT_LOG=<path>` 输出逐帧 CSV，包含原始控制角、发送角、协议量化值和耗时。

## 2. 合成自检

执行：

```bash
./build/test_yaw_opt
```

Pi 3B 上的结果：

```text
near-frontal 1px noise mean error:
  PnP = 18.9522 deg
  opt =  6.97249 deg
  samples = 200

wrong pitch prior:
  actual pitch=5 deg  -> optimized yaw=13.4763 deg
  actual pitch=25 deg -> optimized yaw=16.1434 deg

yaw optimizer throughput: 0.0886259 ms/call
PASS
```

说明：

- 200 个样本来自 `-30°、-15°、0°、15°、30°` 法向 yaw、1 px 高斯角点噪声。
- 数据由同一个 `pitch=15°` 模型生成，因此这项测试证明公式与求解器正确，不代表真实画面一定提高同样幅度。
- `tvec` 方向控制角在优化前后按同一 `atan2(t.x,t.z)` 计算，结果完全相同。
- 错误 pitch 先验测试只验证数值安全，并显示先验不成立会带来偏差。

## 3. Pi Camera 实拍视频 A/B

素材：Pi Camera 拍摄的 `videos/test_2m.mjpeg`，589 帧，蓝色目标。

执行：

```bash
GIMBAL_YAW_OPT=0 GIMBAL_YAW_OPT_LOG=/tmp/yaw_off_final.csv \
  ./build/app videos/test_2m.mjpeg blue

GIMBAL_YAW_OPT=1 GIMBAL_YAW_OPT_LOG=/tmp/yaw_on_final.csv \
  ./build/app videos/test_2m.mjpeg blue
```

两遍都检测/选中 166 帧。优化开启时 166 次调用，165 次成功；第 154 帧因
`optimized_error_worse_than_pnp` 按设计回退。

### 3.1 同一个固定模型的重投影误差

这不是完整 6 自由度 `reprojectionRmsePx`，不能与它直接比较。

| 指标 | PnP yaw 代入固定模型 | 优化 yaw |
|---|---:|---:|
| 每角点平均误差均值 | 4.598 px | 3.825 px |
| 中位数 | 3.590 px | 2.878 px |
| P95 | 11.554 px | 8.640 px |
| 最大值 | 15.062 px | 14.386 px |

### 3.2 法向 yaw 变化与连续性

- PnP 法向 yaw 与优化 yaw 的绝对差：平均 24.43°，中位数 1.51°，最大 118.98°。
- 在 103 对相邻且均成功的检测帧中，相邻帧法向 yaw 变化均值：
  - PnP：23.92°；
  - 优化：10.86°。
- 这段视频本身包含手持移动、侧转和遮挡，因此相邻帧变化不只是测量噪声；该指标说明
  优化结果更符合固定 pitch/roll 的连续模型，但不能单独当作真实法向角准确度。
- 166 个已选帧中有 36 帧 `ambiguous=true`，这些帧没有被优化器清除或改写歧义标记。

## 4. 控制与协议完全不变的证据

对优化关/开两遍 CSV 的全部 589 帧逐行比较，以下字段均 0 差异：

```text
found
armor_index
control_yaw_raw / control_pitch_raw / control_roll_raw
target_yaw_sent / target_pitch_sent / target_roll_sent
sent_yaw_raw / sent_pitch_raw / sent_roll_raw
```

其中 `sent_*_raw` 是最终送入 v1.0 帧的量化 `int16` 值。结果表明：

- 识别与最终目标选择不变；
- 由 `tvec` 得到的控制误差不变；
- `TargetTracker` 输出到发送层的 yaw/pitch 不变；
- `target.roll` 与量化后的 roll 仍为 0；
- 优化法向 yaw 没有进入协议。

## 5. Pi 3B 性能

### 5.1 实拍离线 A/B

| 项目 | 优化关 | 优化开 |
|---|---:|---:|
| 视频处理吞吐 | 11.65 FPS | 11.67 FPS |
| 平均 `processMs` | 20.236 ms | 20.202 ms |
| `processMs` P95 | 22.774 ms | 23.187 ms |
| `processMs` 最大 | 61.693 ms | 24.898 ms |

优化开启时：

```text
调用：166 次
平均：0.250 ms/次
中位数：0.245 ms/次
P95：0.329 ms/次
最大：0.436 ms/次
```

视频处理吞吐包含 MJPEG 解码和结果 AVI 写入，不能当作摄像头实时 FPS。用于 100 ms
失效保护判断的是单帧处理耗时。

### 5.2 真实摄像头 headless 60 秒

执行：

```bash
GIMBAL_HEADLESS=1 GIMBAL_YAW_OPT=1 \
GIMBAL_YAW_OPT_LOG=/tmp/yaw_camera_60s.csv \
./build/app
```

当前镜头前没有目标，运行约 60 秒：

- 记录 1185 个完整处理帧；
- 每秒报告 FPS 共 58 组：平均 19.53，最低 18.9，最高 21.9；
- `processMs`：平均 20.056 ms，中位数 20.512 ms，P95 21.171 ms，最大 30.808 ms；
- 优化调用 0 次，因为没有最终选中目标；
- 视觉没有目标，`target_ok` 全程合法为 0，没有错误发送旧目标。

该长跑说明真实采集、检测和发送主链路在无目标场景达到 15 FPS 以上，且没有任何帧
接近 100 ms。由于当前场景无目标，不能据此报告目标跟踪时 `target_ok` 的闪烁统计；
带目标 166 帧的录像 A/B 则证明优化没有增加掉检。

## 6. 先验坐标系限制与未覆盖范围

`pitch=15°、roll=0` 是普通装甲板相对地面的物理安装姿态。当前 v1.0 没有向视觉回传
云台俯仰角或 IMU，因此第一版把该先验近似放在相机系使用，只在相机基本水平时成立。

- 云台俯仰后，装甲板相对相机的有效 pitch 约为 `15° - 相机pitch`，固定 15° 会把
  俯仰差投影到 yaw，产生随视角增大的偏差。
- 错误 pitch 合成测试已经显示这种风险；实车云台俯仰时不能用本结果替代世界系姿态。
- `roll=0` 是优化模型先验；原始 PnP roll 仍由原 `R_camera_from_armor` 计算且不发送。
- 只覆盖普通小装甲板 135/55 mm。
- 未覆盖大装甲板、平衡板、前哨站（pitch=-15°）以及需要数字识别跳过特定编号的场景。
- 固定使用 PnP 的 `tvec`，因此 `tvec` 的标定、模型尺寸和距离误差会传入优化 yaw。
- 优化不能消除双 IPPE 的观测歧义；`ambiguous` 保持原语义。

## 7. 后续启用原则

第一版只用于质量记录和 A/B。若以后让优化值参与 `Armor::yaw`、`|yaw|<60°` 过滤或
目标跟踪，必须单独立项，并完成：

1. 相机基本水平、不同目标俯仰下的真值标定。
2. 长期实拍中法向 yaw 标准差、跳变率和控制稳定性对比。
3. 云台角度/IMU 回传后的世界系模型。
4. 回归双解选择、目标切换、丢失重捕和协议发送。
