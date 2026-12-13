# Tongji 视觉识别融合记录

## 范围

本次只移植 `sentry毅同融合` 历史提交中的 YOLO11/OpenVINO 图像识别部分：

- 640×640 letterbox 前处理；
- YOLO11 目标框、38 类别和四角点输出；
- NMS、类别置信度过滤、关键点排序；
- RGB（HikRobot 输出）到 BGR 的输入转换；
- 输出转换回当前 PnP 所需的 `BL, TL, TR, BR` 点顺序。

没有引入该分支的 Tracker、Target、EKF、Solver、Planner、串口或底盘/云台逻辑。

## 代码入口

- `Armor/include/TongjiVisionDetector.h`
- `Armor/src/TongjiVisionDetector.cpp`
- `ArmorDetector::Detect` 通过 `text.yaml:Algorithm.backend` 选择视觉后端（`peer`、`tongji` 或 `legacy`）。
- 主相机 `AutoArmor` 和丢失时启用的 USB 辅助相机 `Perceptron` 都读取同一后端选择；USB 相机保持 BGR 输入，主相机按 HikRobot 的 RGB 输出转换。
- `configs/tongji_vision.yaml` 保存 YOLO11/OpenVINO 配置。
- `third_party/tongji/` 只保留 YOLO11 所需的视觉源文件和模型。

## 运行配置

```yaml
Algorithm:
  backend: tongji
  config: configs/tongji_vision.yaml
```

将 `backend` 改为 `legacy` 可回退旧灯条+MLP识别。两种后端共用当前项目的 PnP、EKF、规划和电控接口。

CMake 默认开启 `AUTO_AIM_TONGJI_VISION=ON`。如果目标环境暂时没有
OpenVINO，可用 `-DAUTO_AIM_TONGJI_VISION=OFF` 编译纯旧后端；此时还必须
把 `text.yaml` 中的 `Algorithm.backend` 改为 `legacy`。

## 性能记录

YOLO11 后端将前处理、OpenVINO 推理、后处理和总耗时映射到现有 camera profile 的阶段字段：

- `find_light_ms`：图像裁剪/缩放/填充；
- `classify_ms`：OpenVINO YOLO11 推理；
- `find_armor_ms`：输出解析和 NMS；
- `detector_total_ms`：完整视觉识别耗时。

当前 Windows 主机没有 CMake/OpenVINO 编译环境，因此本机只能完成源代码和配置检查；应在装有 ROS2/OpenVINO 的 Ubuntu 虚拟机或实机上配置编译后再做实测。

