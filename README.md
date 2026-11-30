# C++ 在线视频增稳 Demo

本工程只保留有限 IMU 前瞻的逐帧增稳路径。程序按 JSON 时间戳读取陀螺仪与加速度计，用在线 VQF 估计姿态，再按帧 PTS 渲染增稳画面。完整时序和代码说明见[在线处理流程](docs/online-stabilization.md)。

## 构建和运行

在 `cpp_demo` 目录执行：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure
./build/imu_stabilizer config/gopro6_online.json
```

输入是 GoPro HERO6 视频和同一拍摄片段的 IMU JSON。示例配置当前设为 `display`，会打开窗口预览。设为 `video` 时保存 1920×1080 H.264 到 `output_video`。`frame_limit` 设为 90 可测试前 90 帧，设为 0 会处理完整视频。输出文件已存在时程序拒绝覆盖。

要直接预览，在 `config/gopro6_online.json` 中把 `"render_mode": "video"` 改为 `"render_mode": "display"`，运行同一条命令。窗口按视频时间戳播放，按 Esc 或关闭窗口可提前结束。预览只读取输入，`output_video` 可以省略。日志中的 `Vulkan display` 给出实际使用的设备。

## 配置

| 参数 | 用途 |
|---|---|
| `render_mode` | `video`（默认）保存 H.264 MP4；`display` 使用 Vulkan 实时预览 |
| `input_video` | 恒帧率、8-bit YUV420 输入 MP4 |
| `imu_json` | 按时间戳递增的七列 IMU JSON |
| `fps` | 输入图像的标称帧率，示例为 30 fps |
| `imu_hz` | VQF 使用的 IMU 频率，示例为 200 Hz |
| `delay_ms` | 每帧增稳可使用的未来 IMU 数据时间，示例为 100 ms |
| `smoothness` | Gyroflow Default 全局平滑强度，默认 0.5 |
| `smoothness_pitch`、`smoothness_yaw`、`smoothness_roll` | `per_axis` 为 `true` 时的轴向平滑强度，默认均为 0.5 |
| `max_smoothness` | 低速时的平滑时间常数，默认 1.0 秒 |
| `alpha_0_1s` | 高速时的平滑时间常数及角速度、姿态偏移曲线的平滑常数，默认 0.1 秒 |
| `per_axis` | 是否按 pitch、yaw、roll 分别计算平滑 |
| `second_pass` | 是否启用基于姿态偏移距离的第二轮平滑，默认开启 |
| `optical_correction` | 默认 `false`。设为 `true` 后用相邻帧 KLT 光流辅助修正 IMU 旋转 |
| `zoom` | 固定裁切倍率 |
| `output_width`、`output_height` | 输出尺寸，必须为偶数 |
| `bitrate_mbps` | 目标平均码率，示例为 24 Mbps，按 Gyroflow 的 1024² 换算 |

示例输入为 2704×2028、约 66 Mbps，输出为 1920×1080。按像素数量比例估算，等效码率约为 25 Mbps，因此配置为 24 Mbps。该值保留了原片每像素大致相当的编码预算，适合作为 H.264 1080p 输出起点。编码器实际码率会随画面复杂度变化。

IMU JSON 每行依次为时间 ms、三轴角速度 rad/s、三轴加速度 m/s²，坐标为 x 右、y 下、z 前：

```json
[
  [0.0, 0.01, 0.02, -0.03, 0.0, 0.0, -9.81],
  [5.0, 0.01, 0.01, -0.02, 0.0, 0.0, -9.81]
]
```

同步按视频 PTS、IMU 时间戳及配置中的 `offsets` 完成。所有输入和输出路径相对于运行配置文件所在目录。

## 依赖

需要 C++17、CMake、Eigen3、nlohmann-json、OpenCV 4（core、imgproc、video）、pkg-config、FFmpeg 开发库及 libx264。程序按平台性能运行，配置中的 30 fps 为输入视频的标称帧率。

```bash
sudo apt install build-essential cmake libeigen3-dev nlohmann-json3-dev libopencv-dev \
  pkg-config libavcodec-dev libavformat-dev libavutil-dev
```

VQF 使用 `third_party/vqf` 中的在线 C++ 实现。

姿态平滑移植 Gyroflow Default 的速度自适应、双向平滑和可选第二轮。在线版本保留约 `5 × max_smoothness` 的历史，并且最多读取到 `delay_ms` 截止点。Gyroflow 离线版本处理完整轨迹并使用裁切限制反馈，因此窗口边缘及高动态镜头运动下的结果仍会有差异。旧配置如果只提供 `smoothing_seconds`，继续使用原有固定时间常数平滑。

默认构建包含 Vulkan 预览。在 Ubuntu 安装 `libvulkan-dev libsdl2-dev glslang-tools`，运行预览时需要图形会话和支持 Vulkan 呈现的驱动。只需要保存视频时，可使用 `cmake -S . -B build -DEIS_VULKAN_DISPLAY=OFF` 构建。重新启用时把该选项设为 `ON`。
