# rm-gimbal-2026

舵机云台视觉跟踪大考核（Let`Go组）。

## 目标硬件

- Raspberry Pi 4B（题目原始要求为 3B，经学长确认 4B 也可）
- Raspberry Pi Camera Module v1.3（OV5647）
- Raspberry Pi OS Lite 64-bit
- 无显示器运行

程序默认通过 **GStreamer + libcamerasrc** 使用树莓派 CSI 摄像头，640×480、30 fps。开发机上可用 `--camera usb` 临时使用笔记本摄像头。

## 依赖

```bash
sudo apt update
sudo apt install -y build-essential cmake git libopencv-dev \
  gstreamer1.0-libcamera gstreamer1.0-tools \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good
```

检查：

```bash
gst-inspect-1.0 libcamerasrc
pkg-config --modversion opencv4
```

## 编译

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
```

## 运行

树莓派上默认使用 CSI 摄像头；没有 `DISPLAY` 时自动进入无界面模式：

```bash
# 处理 60 帧后退出，并保存最后一帧识别结果
./build/app --headless --frames 60 --snapshot result.jpg

# 红色/蓝色选择（当前版本通过启动参数选择）
./build/app --headless --frames 60 --color red
./build/app --headless --frames 60 --color blue

# 开发机（虚拟机）上使用笔记本摄像头
./build/app --camera usb
```

常用参数：

```text
--camera pi|usb    默认 pi
--color red|blue   默认 red
--headless         无界面；没有 DISPLAY 时自动启用
--gui              强制打开参数窗口
--frames N         处理 N 帧后退出，0 表示不限
--snapshot PATH    保存最后一帧识别结果
--calib PATH       指定被测相机的标定文件
```

> `libcamera-hello` 是旧系统的命令；新系统使用 `rpicam-hello`。

## 相机标定

主程序不再内置任何摄像头内参。没有有效的 `camera.yml` 时会打印警告并跳过 PnP，二维检测仍会运行。

在树莓派上，用 Pi Camera 以 **运行时相同的分辨率 640×480** 采集 20～30 张棋盘格图片：

```bash
mkdir -p calib_imgs
# 每次移动棋盘格后执行一次，生成不同角度/距离的图片
rpicam-still --nopreview --width 640 --height 480 -o calib_imgs/frame_01.jpg
```

然后：

```bash
./build/calib calib calib_imgs
./build/app --headless --frames 60 --calib camera.yml
```

也可以生成棋盘格：

```bash
./build/calib gen
```

`./build/calib capture <dir>` 是带预览窗口的采集模式，适合有显示器/VNC 时使用；无显示器时请用 `rpicam-still`。

标定后要确认：

- RMS 重投影误差合理（建议小于 0.5 px）；
- 用已知距离验证；
- 重新调整红蓝阈值和 Top-Hat 参数；
- 不能沿用笔记本、海康或任何其他摄像头的内参。

## 目录

```text
src/        主程序、灯条/装甲板检测实现
lib/        头文件与参数
tools/      相机标定工具
build/      本地编译目录（不提交）
```

## Git 约定

- `main/master` 不作为开发分支；
- 开发在 `develop` 进行；
- 每次有意义的修改单独提交，保留完整历史；
- 不提交 `build/`、视频素材和本地备份文件。
