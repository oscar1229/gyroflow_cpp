# C++ 在线增稳

在 `cpp_demo` 目录构建并运行。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
./build/imu_stabilizer config/gopro6_online.json
```

示例以 MP4 和单独的 IMU JSON 模拟连续输入，默认输出 `output/gopro6_online_1080p_24mbps.mp4`。
快速验证可将 `processing.frame_limit` 设为 90。设为 0 时逐帧处理到视频 EOF。
输入支持已标定的恒帧率 8-bit YUV420 MP4。路径相对于运行配置所在目录。

| 分组.参数 | 示例值 | 含义 |
|---|---:|---|
| `timing.video_fps` | 30 | 图像标称帧率。实际 30000/1001 fps 的样片落在 0.11% 容差内 |
| `imu.sample_rate_hz` | 200 | VQF 使用的固定采样率，积分步长为 5 ms |
| `synchronization.lookahead_ms` | 100 | 每帧允许查阅的未来时间，单位 ms，可设为 0 |
| `synchronization.offsets_ms` | 数组 | 同步锚点，IMU 时间和视频减 IMU 时间都以 ms 表示 |
| `input.imu_json` | `../data/gopro6_imu_reference.json` | 与输入画面对应的时序 IMU 样本 |
| `stabilization.smoothing.algorithm` | `gyroflow_default` | 在线姿态平滑算法 |
| `stabilization.smoothing.smoothness` | 0.5 | Gyroflow Default 全局平滑强度 |
| `stabilization.smoothing.direction_window_ms` | 500 | 在已读姿态中比较净转角和累计转角。方向反复变化时降低跟随权重，持续同向转动时保留原权重。设为 0 或省略可关闭 |
| `stabilization.smoothing.smoothness_pitch/yaw/roll` | 0.5 | `per_axis=true` 时分别控制三个轴 |
| `stabilization.smoothing.max_smoothness_ms` | 1000 | 低速时的平滑时间常数，单位 ms |
| `stabilization.smoothing.alpha_0_1s_ms` | 100 | 高速时的时间常数及运动权重曲线平滑常数，单位 ms |
| `stabilization.smoothing.per_axis` | `false` | 是否分别平滑 pitch、yaw、roll |
| `stabilization.smoothing.second_pass` | `true` | 是否按原始与首轮平滑姿态距离执行第二轮平滑 |
| `stabilization.optical_correction` | `false` | 设为 `true` 后启用相邻帧 KLT 光流修正 |
| `stabilization.zoom` | 1.3 | 动态裁切的最大放大倍率，对应原版工程的 `max_zoom = 130`（百分比）；关闭动态裁切时为固定倍率 |
| `stabilization.adaptive_zoom_window_ms` | 4000 | 动态裁切放宽视场的时间常数，单位 ms。设为 0 或省略时使用固定倍率 |
| `stabilization.zoom_step_percent` | 3 | 动态裁切时每 1/30 秒放大倍率的软上限（百分比），按实际帧间隔换算。设为 0 或省略时关闭姿态让步 |
| `stabilization.pose_response_ms` | 45 | 联合控制中保持上一帧转速的时间常数，单位 ms。设为 0 或省略时恢复原有姿态让步和裁切行为 |
| `encoding.bitrate_mbps` | 24 | H.264 目标平均码率，按 1024² 换算 |

示例原片为 2704×2028、约 66 Mbps，缩至 1920×1080 后像素数量约为原来的 37.8%。按像素比例估算得到约 25 Mbps，因此采用 24 Mbps 作为清晰度与文件大小的折中起点。编码器实际输出码率会随画面复杂度变化。旧的 `gopro6_online.mp4` 是 960×540、约 10 Mbps 的测试成片，不代表当前配置。

IMU JSON 格式与工程已有的七列样本相同。陀螺仪单位为 rad/s，加速度为 m/s²，坐标为 x 右、y 下、z 前。
每行的 `time_ms` 必须严格递增，使用 IMU 时钟。空的数据文件会报错。

```json
[
  [0.0, 0.01, 0.02, -0.03, 0.0, 0.0, -9.81],
  [5.0, 0.01, 0.01, -0.02, 0.0, 0.0, -9.81]
]
```

同步使用解码后帧的实际 PTS 和 IMU JSON 的实际时间戳。`fps` 校验输入视频的标称频率，
`imu_hz` 决定 VQF 步长。30 fps 与 200 Hz 表示每帧期间平均有约 6.67 个 IMU 样本，
因此按时间戳对齐。实际处理吞吐由平台决定。
GoPro 示例的 IMU 实际间隔约 5.027 ms，因此定位样本时使用这些原始间隔，姿态积分仍采用配置的 200 Hz。
实机应提供实际采集时间戳，并将 `imu_hz` 设为对应的固定传感器频率。

## 每帧的计算

1. 解码并交付一帧，读取该帧相对视频轨道起点的 PTS。[视频循环](../src/video/video.cpp)
2. 计算 `motion_time(PTS + synchronization.lookahead_ms)`，用配置中的 `synchronization.offsets_ms` 把这个截止点从视频时钟反算到 IMU 时钟。[在线估计器](../src/pipeline/online_stabilizer.cpp)
3. 顺序读取截止点以内的样本。读取器预读下一条的时间戳，将六轴读数留到截止点覆盖该条时解析。[JSON 读取器](../src/input/imu_json.cpp)
4. 每条新样本只送入在线 VQF 一次，得到实际姿态。Gyroflow Default 模式在保留的历史和前瞻窗口内按角速度调整平滑权重，执行正向与反向姿态平滑，并可按原始/平滑轨迹距离再平滑一轮。
5. 开启光学修正时，用上一帧和当前帧的亮度图估计帧间旋转，把视觉和 IMU 的旋转差用于修正当前帧映射。[光学修正](../src/motion/optical_correction.cpp)
6. 根据目标姿态和各行曝光时刻生成滚动快门旋转矩阵。在当前帧输出矩形的四边取样，用这些矩阵和鱼眼模型反查输入坐标，搜索可覆盖的最大居中视场，预留与原版相同的 3 像素边缘余量。视场可以大于标称值 1，以利用鱼眼解畸变后的有效范围。覆盖不足时立即收紧，范围变宽时通过 4000 ms 和 200 ms 两级包络滤波逐渐放开。Vulkan 显示和 MP4 保存共用每帧的结果。[动态裁切](../src/mapping/adaptive_zoom.cpp)

开启姿态让步时，如果当前帧需要的放大步长过大，在线裁切器从平滑目标朝帧中心的实际相机姿态做球面插值，用边界采样寻找足以覆盖画面的最小让步量。各行共用这个目标修正，保留行间滚动快门补偿。边界压力消退后，修正按 200 ms 时间常数释放。这会在急转时保留更多相机转动。若完全让步仍无法满足边界，沿用动态裁切的安全视场估计和最大放大倍率，缩放步长可能超限，极端情况仍可能露边。

原版对全片的视场曲线做双向包络滤波，并可在触及缩放限制时迭代减弱姿态平滑。在线裁切只沿时间正向更新，不增加 IMU 前瞻。

当 `pose_response_ms`、`zoom_step_percent` 和 `adaptive_zoom_window_ms` 都为正时，控制器根据最近两帧最终渲染朝向外推当前姿态，按实际帧间隔与平滑目标融合，再检查逐行边界。它还使用已读 IMU 窗口中两个时刻的姿态估算接下来可能需要的裁剪，提前量受配置前瞻、已有样本范围和三个帧间隔共同限制。未来视场用帧中心姿态估算，当前帧的覆盖检查使用实际逐行矩阵。Vulkan 预览和 MP4 导出共用这个结果。[实验对照](stabilization-quality.md)

### 输出到窗口或 MP4

`output.mode` 默认为 `video`。CPU 生成逐像素映射，对 Y、U、V 三个平面执行 Lanczos4 重采样，随后 FFmpeg 用 libx264 编码并写入 `output.video`。已有同名文件时程序会提示更换路径。[视频循环](../src/video/video.cpp)

设为 `display` 时，FFmpeg 优先使用可用的 SpacemiT `h264_stcodec` 解码 H.264，未安装或打开失败时使用软件解码。可设置 `processing.hardware_decode=false` 强制使用软件解码。预览支持平面 YUV420 和 NV12。CPU 完成姿态估计和逐行矩阵计算后，把原始 YUV 和矩阵上传到 Vulkan。计算着色器为每个输出像素做鱼眼投影、滚动快门行选择和双线性采样，再根据视频色彩范围与矩阵系数转换到 RGB。结果通过 Vulkan 交换链呈现在 SDL2 窗口中。双线性采样用于降低预览开销，细节锐度可能与 Lanczos4 成片不同。[着色器](../src/video/remap.comp) · [Vulkan 窗口](../src/video/vulkan_display.cpp)

预览按帧 PTS 安排呈现；处理超出一帧的时间预算时会按平台实际速度播放。`synchronization.lookahead_ms` 限制可见的未来 IMU 范围。Gyroflow Default 平滑保留约五个 `stabilization.smoothing.max_smoothness_ms` 时间常数的历史。窗口边界和离线 Gyroflow 会因完整轨迹与裁切限制反馈不可用而有差异。`processing.frame_limit` 对两种模式都有效，按 Esc 或关闭窗口可提前结束预览。`output.video` 和编码码率只用于保存模式。

例如帧 PTS 为 1000 ms，延迟为 100 ms，同步偏移为 +50 ms，则允许使用到 IMU 时间 1050 ms 的读数。
VQF 的滤波状态跨帧保留全部已读样本的历史影响。滚动快门插值保留第一行时刻之前最近的姿态样本；Gyroflow Default 另外保留约五个时间常数的姿态窗口，每帧在窗口内重算平滑轨迹。
当当前帧的行时间不在姿态覆盖范围内时保持端点姿态。首帧没有可用 IMU 时只做镜头映射和裁切。

当前前瞻使用未来 IMU。光学修正最多使用上一帧和当前帧。MP4 的探测、B 帧重排和系统 I/O 仍可产生底层读缓冲。
`synchronization.lookahead_ms` 约束增稳算法可使用的采集时间范围。文件回放按 PTS 推进，实际摄像头接入时需在采集侧按同样的时钟等待截止点。
运行速度、传感器交付、解码和编码开销会影响实际端到端延迟。

若设置的延迟不足以覆盖滚动快门最后几行及紧随其后的 IMU 样本，部分行会使用端点姿态。
固定裁切在大幅运动时也可能出现黑边。

## 增稳耗时

在运行配置中设置 `"processing": { "profile_stabilization": true }`。结束时，终端按已完成帧数报告各阶段的累计毫秒数和平均毫秒/帧。省略该字段时关闭。可设置 `processing.frame_limit` 在相同输入区间重复测量。

两种模式都统计 IMU 同步与读取、VQF、姿态平滑和逐行滚动快门矩阵。启用光学修正时，还统计特征跟踪和旋转修正，包括尝试后回退到 IMU 的帧。CPU 保存路径另计鱼眼映射和 Lanczos4 采样。Vulkan 预览在开启统计时把鱼眼映射与双线性采样单独提交，按两种口径计时：

- `GPU warp (submit-to-fence wall time, upper bound)`：从主机提交映射任务到 fence 确认完成的时长，含提交、排队和唤醒开销，是 GPU 执行时间的上界。输入上传、获取交换链图像、YUV 转 RGB、复制到交换链和呈现都不在这次提交中。
- `GPU warp (device timestamps)`：只对设备时间戳差值为正且不超过该帧实测上界的样本求平均，并打印有效帧数。驱动计时不可用时不猜测换算系数。这两个数是同一任务的不同测量，不相加。

关闭统计后，预览恢复单次融合提交，不等待额外的 fence。无论是否开启分项统计，进度日志每完成 30 帧追加一次 FPS，用 30 除以这 30 帧的实际处理秒数，不含初始化。末尾不足 30 帧不单独报告帧率。

## 光学修正

开启后，程序把 Y 平面缩放到长边至多 640 像素，检测角点，用金字塔 LK 做往返跟踪。
鱼眼标定把可靠匹配点还原为单位光线，RANSAC 用这些光线拟合两帧之间的一个三维旋转。内点角误差阈值约为 0.86°，至少需要 20 个内点，且内点须占有效匹配的 60%。
当两帧中心都有 IMU 姿态、拟合获得足够内点且视觉与 IMU 的旋转差在 3° 以内时，程序用一半的旋转差修正当前帧映射。
首帧、IMU 覆盖不足或匹配失败的帧使用原有 IMU 映射。结束日志给出应用修正和使用 IMU 映射的帧数。

这是逐帧的全局旋转修正，原有逐行滚动快门映射会继续应用。
显著视差或大面积运动物体可能影响旋转估计。跟踪会增加每帧计算耗时。
