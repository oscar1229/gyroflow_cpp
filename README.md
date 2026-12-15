# C++ 在线视频增稳 Demo

本工程只保留有限 IMU 前瞻的逐帧增稳路径。程序按 JSON 时间戳读取陀螺仪与加速度计，用在线 VQF 估计姿态，再按帧 PTS 渲染增稳画面。完整时序和代码说明见[在线处理流程](docs/online-stabilization.md)。

## 下载示例视频

首次运行前，在包含 `CMakeLists.txt` 的 EIS 项目根目录执行以下命令。脚本需要 `curl`、`sha256sum` 和 `flock`，可在 Ubuntu 或 Debian 上用 `sudo apt install curl coreutils util-linux` 安装。

```bash
./data/download.sh
```

脚本将 [GoPro Hero 6.MP4](https://archive.spacemit.com/spacemit-ai/model_zoo/eis/GoPro%20Hero%206.MP4)（约 269 MiB）下载到 `data/GoPro Hero 6.MP4`。配套的 `data/gopro6_imu_reference.json` 已随仓库提供，下载完成后可直接使用 `config/gopro6_online.json`。

网络中断后，重新执行同一命令可从 `data/GoPro Hero 6.MP4.part` 续传。脚本在 SHA-256 校验通过后才将临时文件改为正式文件名。已有视频通过校验时会跳过下载。若校验失败，请将提示中的文件移走再重新运行脚本。

## 构建和运行

在同一项目根目录执行以下命令。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure
./build/imu_stabilizer config/gopro6_online.json
```

输入是 GoPro HERO6 视频和同一拍摄片段的 IMU JSON。`output.mode=display` 会打开窗口预览。设为 `video` 时保存 1920×1080 H.264 到 `output.video`。`processing.frame_limit` 设为 90 可测试前 90 帧，设为 0 会处理完整视频。输出文件已存在时程序拒绝覆盖。

要直接预览，在 `config/gopro6_online.json` 中设置 `"output": { "mode": "display" }`，运行同一条命令。窗口按视频时间戳播放，按 Esc 或关闭窗口可提前结束。预览只读取输入，`output.video` 可以省略。日志中的 `Decoder` 和 `Vulkan display` 给出实际使用的解码器和显示设备。H.264 预览在 SpacemiT 平台优先尝试 FFmpeg 的 `h264_stcodec`；未安装或无法打开时使用软件解码。如需对照，可设置 `processing.hardware_decode=false`。进度日志每满 30 帧显示这 30 帧的实际 FPS，包含解码、增稳和显示等待，不含初始化；不要用各增稳阶段的耗时之和推算播放帧率。

### 从 SSH 启动板端预览

先用同一用户登录板端 Wayland 桌面并保持会话运行。在 SSH 终端中设置示例配置的 `output.mode` 为 `display`，执行 `./build/imu_stabilizer config/gopro6_online.json`。程序会在当前用户的运行目录中查找 Wayland 套接字，窗口显示在板子连接的显示器上。

如果同时运行多个 Wayland 桌面，在目标桌面的终端查看 `echo "$WAYLAND_DISPLAY"`，然后在 SSH 命令前指定对应名称，例如 `WAYLAND_DISPLAY=wayland-0 ./build/imu_stabilizer config/gopro6_online.json`。

## 配置

配置使用按功能分组的 JSON 对象。旧的扁平格式不再接受。

| 分组 | 参数 |
|---|---|
| `input` | `video` 为恒帧率 8-bit YUV420 输入 MP4；`imu_json` 为递增时间戳的 IMU 样本 |
| `output` | `mode` 选择 `video` 编码或 `display` Vulkan 预览；`video` 为输出路径；`width`、`height` 为偶数输出尺寸 |
| `processing` | `frame_limit` 限制处理帧数，0 表示整段；`profile_stabilization` 输出各增稳阶段耗时 |
| `timing` | `video_fps` 是输入帧率，示例为 30 fps |
| `synchronization` | `lookahead_ms` 设置 IMU 前瞻，示例为 100 ms；`offsets_ms` 是以毫秒记录的视频与 IMU 时钟同步锚点 |
| `imu` | `sample_rate_hz` 为 IMU 频率，示例 200 Hz；另含坐标轴、单位和陀螺仪 bias |
| `camera` | 鱼眼镜头模型、输入尺寸、内参、畸变系数、视场限制和滚动快门读出参数 |
| `stabilization` | `zoom` 为放大倍率上限，`adaptive_zoom_window_ms` 控制动态裁切回放宽的速度（为 0 时使用固定倍率）。另含 `optical_correction` 和 Gyroflow Default `smoothing` 参数 |
| `encoding` | `bitrate_mbps` 为 H.264 目标码率，只在 `output.mode=video` 时使用 |

示例输入为 2704×2028、约 66 Mbps，输出为 1920×1080。按像素数量比例估算，等效码率约为 25 Mbps，因此配置为 24 Mbps。该值保留了原片每像素大致相当的编码预算，适合作为 H.264 1080p 输出起点。编码器实际码率会随画面复杂度变化。

IMU JSON 每行依次为时间 ms、三轴角速度 rad/s、三轴加速度 m/s²，坐标为 x 右、y 下、z 前：

```json
[
  [0.0, 0.01, 0.02, -0.03, 0.0, 0.0, -9.81],
  [5.0, 0.01, 0.01, -0.02, 0.0, 0.0, -9.81]
]
```

同步按视频 PTS、IMU 时间戳及 `synchronization.offsets_ms` 完成。所有输入和输出路径相对于运行配置文件所在目录。

## 依赖

需要 C++17、CMake、Eigen3、nlohmann-json、OpenCV 4（core、imgproc、video）、pkg-config、FFmpeg 开发库及 libx264。程序按平台性能运行，配置中的 30 fps 为输入视频的标称帧率。

```bash
sudo apt install build-essential cmake libeigen3-dev nlohmann-json3-dev libopencv-dev \
  pkg-config libavcodec-dev libavformat-dev libavutil-dev
```

VQF 使用 `third_party/vqf` 中的在线 C++ 实现。

姿态平滑移植 Gyroflow Default 的速度自适应、双向平滑和可选第二轮。在线版本保留约 `5 × max_smoothness_ms` 的历史，并且最多读取到 `synchronization.lookahead_ms` 截止点。Gyroflow 离线版本处理完整轨迹并使用裁切限制反馈，因此窗口边缘及高动态镜头运动下的结果仍会有差异。扁平配置已停用。

新构建目录检测到 Vulkan、SDL2 和 `glslangValidator` 时默认编译预览后端。Ubuntu 上对应的依赖包是 `libvulkan-dev libsdl2-dev glslang-tools`。预览需要图形会话和支持 Vulkan 呈现的驱动。复用曾关闭预览的构建目录时，执行 `cmake -S . -B build -DEIS_VULKAN_DISPLAY=ON` 更新缓存，再重新编译。

缺少预览依赖时，新构建目录默认编译纯 CPU 版本。也可用 `cmake -S . -B build -DEIS_VULKAN_DISPLAY=OFF` 显式关闭预览，并设置 `output.mode=video` 在无显示器的机器上导出增稳 MP4。
