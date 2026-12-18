#include <chrono>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "hikrobot.hpp"

namespace
{
using clock = std::chrono::steady_clock;

constexpr char kVidPid[] = "2bdf:0001";
constexpr double kExposureUs = 2500.0;
constexpr double kRequestedFps = 165.0;
constexpr double kWarmupSeconds = 2.0;
constexpr double kMeasureSeconds = 10.0;

// The camera is requested at 165 FPS.  A healthy USB3 path should provide
// enough frames for the host to process at roughly 100 FPS.  These thresholds
// deliberately leave margin for scheduling and Bayer conversion.
constexpr double kMinCaptureFps = 120.0;
constexpr double kMinQueryFps = 80.0;

struct Result
{
  double elapsed_s = 0.0;
  double capture_fps = 0.0;
  double query_fps = 0.0;
  double overwrite_fps = 0.0;
  double capture_get_ms = 0.0;
  double capture_convert_ms = 0.0;
  std::uint64_t captured = 0;
  std::uint64_t queried = 0;
  std::uint64_t overwritten = 0;
  std::uint64_t query_timeouts = 0;
};

double Rate(std::uint64_t count, double seconds)
{
  return seconds > 0.0 ? static_cast<double>(count) / seconds : 0.0;
}

void PrintProgress(
    const io::HikRobot::CameraStats &start,
    const io::HikRobot::CameraStats &current,
    double elapsed_s)
{
  const auto captured = current.captured_frames - start.captured_frames;
  const auto queried = current.queried_frames - start.queried_frames;
  const auto overwritten =
      current.overwritten_frames - start.overwritten_frames;
  std::cout << "\r[相机测试] " << std::setw(4) << std::fixed
            << std::setprecision(1) << elapsed_s << " / "
            << kMeasureSeconds << " s  capture=" << std::setw(6)
            << Rate(captured, elapsed_s) << " FPS  query=" << std::setw(6)
            << Rate(queried, elapsed_s) << " FPS  overwrite=" << std::setw(6)
            << Rate(overwritten, elapsed_s) << " FPS" << std::flush;
}

Result RunTest(io::HikRobot &camera)
{
  std::cout << "预热 " << kWarmupSeconds
            << " 秒，期间不计入结果……" << std::endl;
  std::this_thread::sleep_for(
      std::chrono::duration<double>(kWarmupSeconds));

  const auto start_stats = camera.GetStats();
  const auto start_time = clock::now();
  auto next_report = start_time + std::chrono::seconds(1);
  std::uint64_t query_timeouts = 0;
  cv::Mat image;
  time_point timestamp{};

  while (true) {
    if (!camera.Query(image, timestamp)) {
      ++query_timeouts;
    }

    const auto now = clock::now();
    const double elapsed_s =
        std::chrono::duration<double>(now - start_time).count();
    if (now >= next_report) {
      PrintProgress(start_stats, camera.GetStats(), elapsed_s);
      next_report += std::chrono::seconds(1);
    }
    if (elapsed_s >= kMeasureSeconds) break;
  }
  std::cout << std::endl;

  const auto end_stats = camera.GetStats();
  const double elapsed_s =
      std::chrono::duration<double>(clock::now() - start_time).count();
  Result result;
  result.elapsed_s = elapsed_s;
  result.captured = end_stats.captured_frames - start_stats.captured_frames;
  result.queried = end_stats.queried_frames - start_stats.queried_frames;
  result.overwritten =
      end_stats.overwritten_frames - start_stats.overwritten_frames;
  result.query_timeouts = query_timeouts;
  result.capture_fps = Rate(result.captured, elapsed_s);
  result.query_fps = Rate(result.queried, elapsed_s);
  result.overwrite_fps = Rate(result.overwritten, elapsed_s);
  if (result.captured > 0) {
    result.capture_get_ms =
        static_cast<double>(end_stats.capture_get_us - start_stats.capture_get_us) /
        static_cast<double>(result.captured) / 1000.0;
    result.capture_convert_ms =
        static_cast<double>(
            end_stats.capture_convert_us - start_stats.capture_convert_us) /
        static_cast<double>(result.captured) / 1000.0;
  }
  return result;
}

void WriteReport(const Result &result)
{
  std::error_code error;
  std::filesystem::create_directories("logs", error);
  std::ofstream report("logs/camera_usb_speed_test_latest.txt");
  if (!report) return;
  report << std::fixed << std::setprecision(3);
  report << "requested_fps=" << kRequestedFps << '\n';
  report << "vid_pid=" << kVidPid << '\n';
  report << "elapsed_s=" << result.elapsed_s << '\n';
  report << "capture_fps=" << result.capture_fps << '\n';
  report << "query_fps=" << result.query_fps << '\n';
  report << "overwrite_fps=" << result.overwrite_fps << '\n';
  report << "capture_get_ms=" << result.capture_get_ms << '\n';
  report << "capture_convert_ms=" << result.capture_convert_ms << '\n';
  report << "captured_frames=" << result.captured << '\n';
  report << "queried_frames=" << result.queried << '\n';
  report << "overwritten_frames=" << result.overwritten << '\n';
  report << "query_timeouts=" << result.query_timeouts << '\n';
  report << "pass_capture_fps="
         << (result.capture_fps >= kMinCaptureFps ? 1 : 0) << '\n';
  report << "pass_query_fps="
         << (result.query_fps >= kMinQueryFps ? 1 : 0) << '\n';
}
}  // namespace

int main()
{
  std::cout << "========================================\n"
            << "HikRobot USB 相机速率测试\n"
            << "VID:PID=" << kVidPid << "  请求帧率=" << kRequestedFps
            << " FPS\n"
            << "测试不会启动自瞄、电控或模型，约需 "
            << (kWarmupSeconds + kMeasureSeconds) << " 秒。\n"
            << "========================================" << std::endl;

  try {
    io::HikRobot camera(kExposureUs, 0.0, kVidPid, kRequestedFps);
    const Result result = RunTest(camera);
    WriteReport(result);

    std::cout << std::fixed << std::setprecision(1)
              << "\n结果：\n"
              << "  SDK 实际采集：" << result.capture_fps << " FPS\n"
              << "  主线程取帧：  " << result.query_fps << " FPS\n"
              << "  队列覆盖：    " << result.overwrite_fps << " FPS\n"
              << "  SDK 取帧耗时： " << result.capture_get_ms << " ms/帧\n"
              << "  Bayer 转换：   " << result.capture_convert_ms << " ms/帧\n"
              << "  取帧超时：     " << result.query_timeouts << " 次\n";

    if (result.capture_fps >= kMinCaptureFps &&
        result.query_fps >= kMinQueryFps) {
      std::cout << "PASS：USB 链路达到主机约 100 FPS 的要求。\n";
      return 0;
    }

    if (result.capture_fps < 60.0) {
      std::cout << "FAIL：相机实际采集低于 60 FPS，优先检查 USB3 直连、"
                   "VMware USB 控制器、触发模式和相机协商帧率。\n";
    } else if (result.capture_fps >= kMinCaptureFps &&
               result.query_fps < kMinQueryFps) {
      std::cout << "FAIL：相机采集足够，但主机取帧不足；检查显示窗口、"
                   "CPU 占用和主线程阻塞。\n";
    } else {
      std::cout << "FAIL：相机采集帧率不足；检查 USB 口/线缆/拓展坞、"
                   "曝光限制和 TriggerMode。\n";
    }
    return 2;
  } catch (const std::exception &error) {
    std::cerr << "相机测试启动失败：" << error.what() << std::endl;
    return 1;
  }
}
