# 自瞄项目持续维护参考

> 文档用途：给后续 AI 和开发者提供可持续读取的项目上下文、已完成修改、验证证据和下一步优化路线。
>
> 最近整理：2026-12-17。若代码提交、配置或实机结论发生变化，先更新本文件再继续交接。

## 2026-12-17 当前状态覆盖（优先于下文旧记录）

后续 AI 先阅读 `docs/AI_CONTINUATION_PROMPT.txt`；本节用于覆盖本文较早章节中仍可能出现的旧基线或旧配置。

- 已提交基线是 `8339c5b fix: add stable host control fallback and H7 handoff record`，不是下文旧的 `4cf3a8d`。当前分支仍为 `sentry-pnp-jump-test-upload`，推送目标是 `userfork/sentry-pnp-jump-test-upload`。
- 当前工作区还有未提交的控制稳定性改动：AutoArmor 长间隔/脱锁斜率保护、SerialPort 写线前 yaw 12°/pitch 9° 单包限幅、主循环可选限频、命中圆容差、预瞄点保持/8 cm 步长限制、相机设备/帧率初始化修复和 camera profile version 9 全流程耗时/脱锁/俯仰误差元数据。它们尚未在 Ubuntu 完成新的 CMake 编译，不能提前宣称已验证。
- 当前 `text.yaml` 的权威值包括：`Algorithm.backend=peer`、`USBCamera.enabled=false`、`Control.profile=stable`（内部 profile 3，主机命令斜率兜底）、`Runtime.max_loop_hz=0.0`（0 表示不限频）、`Camera.frame_rate=165.0`、`Control.command_slew_max_interval_s=0.05`、`Aim.hit_circle_radius_m=0.03`、`Aim.armor_tolerance_radius_m=0.06`、`Aim.max_preview_point_step_m=0.08`、`Transmit.enable_fire=true`、`Transmit.fire_simulation=true`。H7 源码没有独立的甲/乙俯仰 PID；当前推荐物理组合是左拨片 UP、右拨片 MID（`s[0]=UP,s[1]=MID`；H7 数值为 UP=1、MID=3、DOWN=2），主机不能通过 USB 反馈自动识别或切换它。旧章节中写 `Transmit.enable_fire=false` 的地方均以此覆盖；射击行为仍需遵守 H7 安全门控，不得擅自绕过。
- 当前主机不能识别用户命名的拨片组合：21 字节协议没有遥控器拨片/Gimbal_Mode 字段。源码推断左 UP/右 MID 在自动条件失效时回退到 Follow_Chassis，且电机输出分支仍发送三轴电流；左 DOWN/右 UP 会进入扫描/导航，双 UP 会进入零力矩保持。H7 门控、PID、pitch 输出和模式切换建议只记录在 `docs/电控待修改记录_2026-12-16.txt`，本仓库没有修改 H7 源码。
- 12/14 的旧 camera profile 没有 command 角度列，不能直接证明当日线缆跳变；12/16 21:48 的日志存在 `vision_ms≈1204.5 ms` 的视觉长阻塞。中值滤波 raw/median 平均差小于约 0.2°，不是 20–80° 命令跳变的主因。
- 12/16 下午与晚间的帧率差异已分段核对：下午 action loop 约 95–103 FPS、相机捕获约 160–165 FPS；晚间 action loop 与相机捕获均约 24 FPS，`camera_query_ms` 约 12–14 ms，而 `vision_ms` 仅约 1–3 ms、显示约 6 ms。晚间下降首先发生在相机输出，不是命中容差/预瞄点几何计算导致。此前 `HikRobot` 忽略配置的 VID:PID、只打开枚举第一个设备，并且只调用旧 `MV_CC_SetFrameRate` 且不检查结果；本轮已改为按 VID:PID 选择设备、关闭触发模式、同时设置新旧帧率 API、启动抓流后读取 `ResultingFrameRate`，并取消可能限速的强制两节点/LatestImagesOnly策略（主机一槽队列仍丢弃旧帧）。需在 Ubuntu/实机查看启动日志确认实际结果。
- 版本同步时使用 `userfork`，不要照抄下文旧的 `git push origin HEAD`。不经用户明确授权，不自动 commit/push。
- 本轮（2026-12-17）新增的控制稳定性修改尚未提交、尚未在 Ubuntu 编译：脱锁搜索改为至少
  5 秒的主机视觉租约，在 ±10° 范围内连续反向折返，持续发送主相机 `found=1/fire=0`，不因
  单次模型不一致交给电控保持态；重新锁定需连续 3 帧确认。重新锁定时主机和串口写线限幅器
  都从滤波反馈重新起算，避免旧俯仰命令逐包追赶。日志升级为 `camera_profile_version=9`，
  增加搜索持续时间/重捕获计数、`command_found/fire` 和俯仰目标-反馈、命令-目标误差列。

### 2026-12-17 相机帧率回落复核

- 12/14 的 camera profile version 3 有效 action loop 为约 100 FPS（例如
  `16-14-42` 为 5949 行/约 59.3 s）；12/17 version 8 的四份记录只有约
  23.3--24.2 FPS，`capture_get_avg_ms` 约 40.9 ms，视觉/AutoAim 仍约 2--3 ms。
  `captured_frames` 与 `queried_frames` 基本同步、覆盖率接近零，因此不是
  识别变慢或主机队列积压，而是相机 SDK/USB 链路本身只产生约 24 FPS。
- 12/17 记录中每分钟有 562--718 次 `CAMERA_TIMEOUT`；这与 USB2 有效带宽
  承载 1440x1080 Bayer8 的约 24 FPS 上限相符。VMware 配置存在 speed=2 的
  USB hub；实机/虚拟机必须把主相机连接到 USB3/xHCI 的 speed=4 端口，不能
  只在视觉代码中调参解决物理带宽限制。
- `io/src/hikrobot.cpp` 现同时调用旧 `MV_CC_SetFrameRate` 和
  `AcquisitionFrameRate`，保留 TriggerMode=Off 的数值回退；取消强制两节点
  `LatestImagesOnly` 策略，启动抓流后重新读取 `ResultingFrameRate`，并在
  SDK 采集线程每 60 帧记录实测 FPS。若仍低于请求值的 80%，日志会明确提示
  VMware USB3、线缆、曝光和 ROI，而不是误判为神经网络耗时。

## 基线

- 项目目录：`D:/robot/main_work/sentry_04fcc30`
- 分支：`sentry-pnp-jump-test-upload`
- 当前已提交基线：`8339c5b fix: add stable host control fallback and H7 handoff record`
- 上游：`userfork/sentry-pnp-jump-test-upload`
- 代码基线此前已通过 `git diff --check`，并已上传到对应分支；本轮控制稳定性代码和本提示词/记录仍需以 `git status` 判断是否未提交。
- 用户已在 Ubuntu 环境完成一次 CMake 编译，`pnp_jump_test` 和 `action` 均出现构建完成信息。
- Windows 主机用于编辑和版本管理，Ubuntu/实机用于依赖环境编译、运行和运动效果验证。

虚拟机文件清理属于主机空间管理，不属于代码基线。旧的 `D:\robot\VMware 17.0` 虚拟机文件已删除，保留的备份目录是 `D:\robot\Ubuntu-22.04-RoboMaster-backup-20261029`。

## 实机记录和问题定位

### 数据对应关系

`1204` 目录中的 TXT 与录像不是同一次采集。TXT 只用于流程耗时定量分析，录像只用于观察目标平移、脱锁和左侧偏置现象。不能根据录像时间去索引 TXT 帧。

### TXT 耗时摘要

两份长记录各约 1419 个 action loop，持续约 58.8 秒，实际循环频率约 24.1 Hz。

| 记录 | 相机 Query 平均值 | Vision 平均值 | 检测段平均值 | 录制 | 串口 | 显示 | 完整检测 | EKF 预测 | 无完整模型 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 16:14:11 | 23.25 ms | 3.39 ms | 2.20 ms | 1.32 ms | 1.15 ms | 13.08 ms | 52.0% | 19.2% | 29.9% |
| 16:19:21 | 22.72 ms | 4.17 ms | 2.67 ms | 1.35 ms | 1.18 ms | 12.78 ms | 61.7% | 23.2% | 15.5% |

完整检测间隔中位数约 43 ms，95 分位约 210 ms，最大约 224 至 225 ms。两份记录还出现约 23.0 秒和 30.6 秒的连续完整检测，说明锁定条件经常失效并退化为逐帧完整检测。相机捕获和查询基本同步，`overwritten_frames` 运行期间为 11。日志显示实际相机输出约 24 FPS，和代码中的 165 FPS 配置不一致，需要单独确认触发、曝光、USB 和 SDK 设置。

### 原跟丢原因

旧流程在没有检测到装甲板时没有调用完整的目标丢失处理。健康的 EKF 最多预测 0.50 秒，状态机随后还能保持旧控制命令约 0.50 秒。EKF 的 NIS 规则也需要 15 帧窗口中累计 7 次异常才判失效。这种组合会造成目标向左离开后云台继续沿旧方向运动。

旧规划器在左右轨迹等距时固定选择左侧轨迹，形成了用户观察到的左侧倾向。`compensate_yaw=0.4` 度在 1 m 距离只对应约 7 mm，不能解释 30 cm 级稳态偏移。

## 已完成的代码修改

### ArmorTarget、ArmorEKF、ArmorPlanner、ArmorPredictor

- 使用检测序号到模型装甲板序号的映射进行 EKF 更新。
- 初始化每帧匹配评分，避免复用上一帧残留值。
- NIS 使用更新前协方差和对应残差维度的 95% 卡方阈值。
- 新建跟踪器时首帧时间间隔置零。
- 模型保存当前真实观测对应的装甲板序号。
- 规划器优先选择真实观测支持的模型装甲板，保留 `legacy-nearest` 作为 A/B 对照。
- 处理 yaw 跨越正负 pi 的连续展开。
- 输出 `plate`、`matched`、`legacy`、`legacy offset` 和 `model-observation` 诊断。
- 左右轨迹等距时使用中心轨迹，消除固定选左的规则。

### ArmorSolver 和测试程序

- PnP 连续性候选带使用 `PnP.yaw_error_band_px` 配置。
- `pnp_jump_test` 增加 `--pnp-band` 和 `--legacy-nearest`。
- 测试程序只读取相机和计算识别、PnP、EKF、规划结果，不发送云台控制。

### AutoArmor、State 和主循环

- 无有效模型、预测超时、非有限规划状态或跟踪失效时设置安全抑制，并清零视觉控制命令。
- 丢失或保持期间的开火位强制清零。
- 弹道无解使用有限的视线角备用值，但保持不可发射状态。
- 使用正确的 `chrono` 秒数计算帧间隔，恢复 `m_aim_id` 更新，并限制单帧送入 EKF 的装甲板数量。
- 加入阶段耗时和模型一致性诊断。
- 目标类型判断由时间周期改为 6 帧周期。每轮前 2 帧完整识别，后 4 帧复用模型预测。观测失败、脱锁、模式切换和模型不一致会清零相位。
- 脱锁时记录最近水平运动方向，沿反方向慢速搜索。搜索默认 10 度/秒、10 度范围，主相机搜索输出 `found=1`、`fire=0`；H7 的 `found=2` 保留给辅助/Omni 转向。重新识别后清除旧运动增量，避免把云台搜索运动当成目标运动。
- `State` 增加 `LostSearch` 状态，防止搜索命令被旧的安全保持逻辑覆盖。

### 可视化、性能和开火模拟

- 主相机使用原始图像完成识别、标定和录像，只在 `imshow` 前按比例缩小显示图像。
- `Camera.display_max_width` 和 `Camera.display_max_height` 默认是 960x720，视角和宽高比保持不变。
- `Camera.show_motion_state=0` 时不创建白底姿态窗口，也不调用它的绘制和显示路径。
- `Transmit.fire_simulation=true` 时，窗口显示当前帧是否满足开火条件。`field:1` 只是模拟字段，`tx_fire` 仍受 `Transmit.enable_fire=false` 控制。

### Tongji 视觉识别融合

只引入 Tongji 分支的图像识别部分：

- YOLO11/OpenVINO 运行时。
- 640x640 letterbox、NMS、类别置信度过滤和四角点输出。
- HikRobot RGB 到模型输入的转换。
- Tongji 点序转换为当前 PnP 的 `BL, TL, TR, BR` 顺序。
- `text.yaml` 的 `Algorithm.backend` 选择 `peer`、`tongji` 或 `legacy`。
- `configs/tongji_vision.yaml` 保存模型路径、设备、置信度和 ROI 配置。

当前项目继续使用原有 PnP、EKF、规划、串口和底盘/云台接口。Tongji 目录中的 Tracker、Target、EKF、Solver、Planner 没有接入主流程。

### 同伴仓库视觉处理替换

已按 `Kisketch/rm_vision_aim` 的最新主线导入纯 C++ 视觉检测部分，并通过
`PeerVisionDetector` 接到现有 `ArmorDetector` 接口：

- 导入 `TinyOnnxMlp`、SIMD 通道差分、灯条匹配、角点细化、ROI/fallback 和数字分类实现。
- 导入 peer 的 `DetectorConfig`/OpenCV FileStorage 配置加载器、面积缩放实现和 `mlp.onnx` 模型。
- 保持当前项目的颜色约定、`BL, TL, TR, BR` 点序、装甲类型和 `Armor` 数据结构。
- 主相机 RGB 输入在适配层转换为 peer 检测器所需的 BGR；USB 相机仍按 BGR 直接输入。
- 保留当前 PnP、EKF、目标管理、规划、串口和安全状态机；peer 仓库的独立 Tracker/Pose 不直接替换控制链路。
- 正常模式继续排除 `negative/outpost/base`，模式 3 只接受 `outpost`。

当前 `text.yaml` 默认 `Algorithm.backend=peer`，配置为 `configs/peer_vision.yaml`；`tongji` 和
`legacy` 仍可通过配置回退。该替换目前只有静态接口检查，必须在 Ubuntu 依赖环境编译并用 1209
同类数据和真实相机复测召回率、延迟、丢失重捕获和 PnP 稳定性。Peer 后端把完整检测耗时写入
`detector_total_ms`，旧的灯条/匹配/分类分项暂不伪造填值。

### 2026-12-17 命中容差和预瞄点稳定化（当前未编译）

- `ArmorPlanner` 调试信息新增命中时刻和选中合成装甲板的 `predict_yaw`，供主机计算命中射线与装甲板平面的交点。
- `AutoArmor` 使用装甲板平面内的米制几何判定：半径 3 cm 的命中圆必须完全落在装甲板投影矩形外扩 6 cm 的容差区域内。
- 如果上一帧的实际预瞄点仍在当前容差区域，保持上一帧 target/manage yaw 和 pitch；离开容差、目标丢失、模式切换或几何无效时才允许更新。
- 新预瞄点与旧预瞄点的三维位移每个 action loop 最多 8 cm；不新增预瞄点速度平滑，但仍保留既有角速度、可选主循环限频和串口 12°/9°安全层。
- 保持预瞄点时，三秒脱锁运动历史仍取规划器原始 target yaw；保持射线在移动装甲板上的实际交点会刷新 applied point，避免后续步长从过期坐标计算。
- `camera_profile_version=8` 在保留 version 7 的预瞄点字段基础上，增加总循环、帧间隔/即时 FPS、累计和最近 1 s 捕获/消费/覆盖率、SDK 获取与 Bayer 转换平均耗时、AutoArmor、ROS/辅助、状态机、导航订阅、串口写线和显示绘制/等待耗时；各阶段速度可按头部 `stage_rate_hz=1000 / *_ms` 直接换算；相机超时会以 `# event=CAMERA_TIMEOUT` 注释行写入同一文本。该改动目前只有 Windows 静态检查证据，必须在 Ubuntu 编译和实机确认。

### 编译和头文件修复

- `io/include/SerialPort.h` 补充 `<thread>` 和 `<atomic>`，修复 `std::thread` 类型缺失。
- 同济 `Armor` 的四个构造函数按成员声明顺序初始化，消除 `-Wreorder`。
- `class_id` 与 `armor_properties.size()` 比较前转换为 `std::size_t`，保留负数检查，消除 `-Wsign-compare`。
- `ArmorDetector` 的构造函数按成员声明顺序初始化。

### 2026-12-17 晚间帧率根因与相机初始化修复（当前未编译）

- 12/16 下午日志约 95–103 FPS，捕获约 160–165 FPS；晚间日志捕获和主循环均约 24 FPS，`camera_query_ms` 约 12–14 ms，而 `vision_ms` 约 1–3 ms、显示约 6 ms。因此晚间下降首先发生在相机输出，不是预瞄容差几何计算导致。
- `HikRobot` 之前忽略配置的 VID:PID、始终打开枚举第一个 USB 设备，并只调用不检查结果的旧 `MV_CC_SetFrameRate`。现改为按 VID:PID 选择设备，关闭触发模式，同时调用旧/新帧率 API，启动抓流后读取并记录 `ResultingFrameRate`，并取消可能限速的强制两节点/LatestImagesOnly策略（主机一槽队列仍只保留最新帧）。
- 采集线程不再在阻塞式 `MV_CC_GetImageBuffer` 前固定睡眠 1 ms，避免无限制模式平白损失帧率和增加帧龄。
- `Runtime.max_loop_hz=0` 现在表示不限频；设为 60.0 仍可做稳定性对照。相机目标由 `Camera.frame_rate=165.0` 控制。需在 Ubuntu/实机启动日志确认 `ResultingFrameRate`，再判断能否恢复约 100 FPS。

### 2026-12-17 直连 USB 后的俯仰与脱锁修复（当前未编译）

- 1217 的 18:12、18:15 两份日志仍约 24 FPS；18:17 主相机直连 USB 后主循环约 98 FPS、相机约 162--165 FPS，说明此前瓶颈是 USB 拓展坞/USB2 链路而非识别耗时。
- `Track.lost_search_min_duration_s`、`lost_search_timeout_s` 默认均为 5 s，`lost_search_adaptive_duration_s` 覆盖整个租约；边界处反向折返，不再回跳搜索原点。目标重新出现时要连续 3 帧一致才退出搜索。
- 脱锁搜索固定俯仰为最后有效目标俯仰，仅改变 yaw；若 5 s 内没有稳定重捕获，搜索结束后进入安全抑制，避免无限转圈。
- `SerialPort::LimitCommandAngles` 在 `found=0/2 -> found=1` 时以最新滤波反馈为斜率种子，避免 9°/包限幅把旧俯仰命令重放成半秒级大幅追赶。
- 新日志字段包括 `lost_search_elapsed_s`、`lost_search_reacquire_streak`、`command_found`、`command_fire`、`pitch_target_feedback_error_deg` 和 `pitch_command_target_error_deg`，用于区分视觉俯仰误差与 H7 输出/模式问题。

## 重要入口和配置

| 目的 | 文件 |
|---|---|
| 主视觉和控制循环 | `Backbone/src/main.cpp` |
| 跟踪、预测、脱锁搜索、开火模拟 | `Backbone/src/AutoArmor.cpp`、`Backbone/include/AutoArmor.h` |
| 状态机和 LostSearch | `Backbone/include/State.h` |
| PnP、EKF、规划 | `Armor/src/ArmorSolver.cpp`、`Armor/src/ArmorEKF.cpp`、`Armor/src/ArmorPlanner.cpp`、`Armor/src/ArmorTarget.cpp` |
| Tongji 接口 | `Armor/src/TongjiVisionDetector.cpp`、`Armor/include/TongjiVisionDetector.h` |
| Peer 检测适配 | `Armor/src/PeerVisionDetector.cpp`、`Armor/include/PeerVisionDetector.h` |
| Peer 检测核心 | `Armor/src/peer_detector.cpp`、`Armor/src/peer_config.cpp`、`Armor/include/peer/autoaim/` |
| 串口协议 | `io/src/SerialPort.cpp`、`io/include/SerialPort.h` |
| 性能记录 | `tools/camera_profile.cpp`、`tools/camera_profile.hpp` |
| 运行配置 | `text.yaml`、`configs/tongji_vision.yaml` |
| 构建开关 | `CMakeLists.txt` |
| 实机实验步骤 | `Test/全自动自瞄实验步骤.txt` |

当前默认值如下：

```yaml
Algorithm.backend: peer
Track.redetect_cycle_frames: 6
Track.redetect_active_frames: 2
Track.max_prediction_hold_s: 0.50
Track.lost_search_span_deg: 10.0
Track.lost_search_speed_deg_s: 10.0
Camera.display_max_width: 960
Camera.display_max_height: 720
Camera.show_motion_state: 0
USBCamera.enabled: false
PnP.yaw_error_band_px: 0.3
Planer.prefer_tracked_armor: true
Transmit.enable_fire: true
Transmit.fire_simulation: true
Runtime.max_loop_hz: 0.0（0 表示不限频；设置 60.0 可做 60 Hz 稳定性 A/B）
Camera.frame_rate: 165.0（启动时记录 SDK ResultingFrameRate）
Control.profile: stable（主机命令斜率策略；物理 H7 组合推荐左 UP/右 MID）
Control.command_slew_max_interval_s: 0.05
Aim.hit_circle_radius_m: 0.03
Aim.armor_tolerance_radius_m: 0.06
Aim.max_preview_point_step_m: 0.08
```

Peer 模型和标签文件分别为 `model/peer_mlp.onnx` 与 `model/peer_label.txt`，由
`configs/peer_vision.yaml` 引用。模型文件来自同伴仓库，尚未针对当前相机重新训练。

`USBCamera.enabled=false` 是当前临时安全默认值：主程序不会打开 `video0`、`video2`，也不会创建两个侧面相机的异步推理线程。侧面相机修复后，将该值改为 `true`，确认设备名和画面方向后再做独立 A/B 测试。

## 实机验证顺序

在 Ubuntu 环境执行：

```bash
cd ~/rm_projects/yiheng_autoaim_2026
source /opt/ros/humble/setup.bash
cmake -S . -B build -DAUTO_AIM_TONGJI_VISION=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build --target pnp_jump_test -j2
cmake --build build --target action -j2
```

先运行 `pnp_jump_test` 做无控制验证，再在禁用发射机构、底盘架空或安全测试区运行 `action`。当前配置的 `Transmit.enable_fire=true` 是代码状态，不等于 H7 已开放射击；仍须由电控安全门控决定是否实际发射，任何改动都要明确记录。

下一次实机记录重点查看 `logs/camera_profile/*.txt` 中的：

- `tracking_frame_phase` 是否按 0、1、2、3、4、5 循环。
- `detection_ran` 是否主要出现在相位 0、1。
- `prediction_only` 是否主要出现在相位 2 至 5。
- `observer_lost`、`model_available`、`safety_suppressed` 和 `state_mode` 的时间关系。
- `lost_search_active`、`lost_search_direction`、`lost_search_yaw_deg` 是否与脱锁前目标方向相反，且搜索偏移不超过 10 度。
- `target_yaw_deg`、`manage_yaw_deg`、`observed_yaw_deg` 的差值是否符合正常提前量。
- `model_observation_error_m` 是否在稳定静态目标上回到约 0.05 m 以下。
- `camera_query_ms`、`display_ms`、实际捕获 FPS 和 `overwritten_frames`。

## 版本同步和交接命令

新增或修改参考文档后，先检查状态和空白字符，再按项目约定提交；不要用清理命令覆盖用户已有改动：

```bash
git status --short
git diff --check
git add docs/AI_CONTINUATION_PROMPT.txt docs/AI_PROJECT_HANDOFF.md
git commit -m "docs: add AI continuation handoff"
git push -u userfork HEAD:sentry-pnp-jump-test-upload
```

如果没有明确要求上传，只完成文件整理和本地验证，不自动执行 `commit` 或 `push`。提交后把“基线提交”更新为新的短哈希，并在交接记录中写明验证范围。

## 后续优化思路

### P0 实机闭环验证

1. 用固定底盘和单板水平平移验证 6 帧周期，统计完整检测在每个相位的分布。
2. 让装甲板从左向右移出视野，确认脱锁后云台沿反方向搜索，角度达到 10 度后停止扩大。
3. 让目标重新进入视野，确认状态回到 `MainTrack`，搜索命令停止，旧运动方向不会污染新方向估计。
4. 在静态 1 m、2 m 和左右 20 度、45 度位置记录 `model-observation` 与 `plan-LOS`，区分检测匹配、规划预测和外参误差。

### P1 运行稳定性和安全模式

1. 增加无底盘视觉调试模式。当前主程序会创建 `/dev/ttyACM0` 串口，缺少底盘时串口线程仍会运行并可能在超时后退出。视觉回放和 pnp_jump_test 应能独立运行。
2. 让安全抑制、丢失保持、脱锁搜索和真实开火位继续保持独立状态，增加单元测试覆盖 `fire=0` 和 `found=0/2` 的边界。
3. 将串口设备路径、是否启用串口和是否发送控制从运行配置读取，减少无硬件测试时的手工改代码。

### P1 性能和帧率

1. 先使用 `USBCamera.enabled=false`、`Camera.show=0` 采集同样的 1209 测试动作，记录循环频率、`detector_total_ms`、`classify_ms`、`display_ms`、捕获 FPS 和覆盖帧数，建立纯主视觉基线。
2. 真实数据表明主完整检测约 65–70 ms（P95 约 82–86 ms），PnP/EKF/规划通常小于 2 ms；因此优先验证 Tongji/OpenVINO 推理，而不是先改控制器。
3. 12/16 的分段数据表明晚间约 24 FPS 是相机实际输出瓶颈（下午约 160–165 FPS 捕获、95–103 FPS 主循环），不是视觉处理耗时。当前相机初始化已设置触发关闭、AcquisitionFrameRate、ResultingFrameRate 诊断和最新帧策略；实机仍需确认 USB3 带宽、曝光上限和 SDK 结果。最新帧策略造成的覆盖是预期的丢帧现象，但要保持帧龄低。
4. 以 camera profile 的 `display_ms` 为依据比较关闭显示、缩放显示和完整显示的循环频率；当前显示 P95 约 48–55 ms，可能是第二大耗时来源。
5. 在保持召回率的前提下 A/B 测试 Tongji OpenVINO `inference_threads`、输入尺寸和 ROI；随后再评估 6 帧周期（当前 2 帧完整检测 + 4 帧预测）。任何 ROI 或降采样优化都要检查脱锁重捕获时间。
6. 侧面相机修复后单独打开 `USBCamera.enabled=true` 测试，确认两路异步检测不会再次抢占主视觉 CPU，并比较启用前后的主循环频率和检测召回率。

### P2 识别、预测和规划质量

1. 对 6 帧周期做可配置参数实验。目标快速运动、远距离小目标和遮挡场景可能需要更短周期或临时恢复完整检测。
2. 对 `max_prediction_hold_s`、搜索速度和搜索范围做矩阵测试，使用丢失后重捕获时间和错误搜索距离作为指标。
3. 继续检查 Tongji 38 类类别表与现有 `ArmorName` 映射，特别是英雄、哨兵、前哨和 base 的大小类型。
4. 将相机外参、云台反馈零点、角度符号和弹道提前量分别记录，避免用 `compensate_yaw` 掩盖机械或坐标问题。

### P2 工程质量

1. 为 frame-cycle、LostSearchDirection、Armor 构造函数和 fire simulation 增加不依赖相机的测试。
2. 在 Ubuntu CI 中执行 `git diff --check`、CMake configure、`pnp_jump_test` 编译和 `action` 编译。
3. 逐步将头文件使用的标准库类型改为直接包含对应标准库头，减少依赖传递包含导致的跨环境编译差异。
4. 每次实机测试保存 commit、`text.yaml`、`configs/tongji_vision.yaml`、camera profile 和终端日志，确保 TXT 与录像是否同次采集有明确标记。

## 维护规则

- 修改前先检查当前分支和工作区状态。
- 代码修改后先做静态检查和 `git diff --check`，再在 Ubuntu 构建。
- 实机结论必须标记为静态检查、编译通过、虚拟机运行或真实底盘测试。
- 记录中出现的录像、TXT、提交和配置必须注明来源与是否同一次采集。
- 代码、实验记录和运行配置保持同一提交，方便后续 AI 按 commit 复现。
- 每次新增结论标注证据级别：`静态检查`、`Ubuntu 编译`、`虚拟机运行`、`真实底盘测试` 或 `待实测`。
- 实机数据必须同时保存 commit、配置、camera profile、终端日志，并明确 TXT 与录像是否同次采集。
