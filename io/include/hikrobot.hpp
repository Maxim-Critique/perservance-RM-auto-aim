#ifndef IO__HIKROBOT_HPP
#define IO__HIKROBOT_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include "Base.h"
#include "MvCameraControl.h"
#include "thread_safe_queue.hpp"

namespace io
{
class HikRobot 
{
public:
  struct CameraStats
  {
    std::uint64_t captured_frames = 0;
    std::uint64_t overwritten_frames = 0;
    std::uint64_t queried_frames = 0;
    // Cumulative time spent inside the SDK wait and Bayer conversion stages.
    // These counters are in microseconds so they can be read atomically.
    std::uint64_t capture_get_us = 0;
    std::uint64_t capture_convert_us = 0;
  };

  // frame_rate is the requested AcquisitionFrameRate in the camera SDK.
  // It remains optional so the standalone PnP test keeps its old interface.
  HikRobot(double exposure_us, double gain, const std::string & vid_pid,
           double frame_rate = 165.0);
  ~HikRobot();
  // Return false when no frame arrives before the timeout.  The camera
  // daemon can be reconnecting, so callers must not block the control loop
  // indefinitely while waiting for a frame.
  bool Query(cv::Mat& img,time_point& timestamp);
  void SetExposure(double exposure_us);
  CameraStats GetStats() const noexcept;

private:
  struct CameraData
  {
    cv::Mat img;
    time_point timestamp;
  };

  double exposure_us_;
  double gain_;
  double frame_rate_;

  std::thread daemon_thread_;                        // 采集线程监控线程
  std::atomic<bool> daemon_quit_;                    // 守护线程退出标志

  void * handle_ = nullptr;
  bool device_open_ = false;
  std::thread capture_thread_;                       // 图像采集线程
  std::atomic<bool> capturing_;                      // 相机是否正在正常进行图像采集
  std::atomic<bool> capture_quit_;                   // 相机推出采集
  tools::ThreadSafeQueue<CameraData, true> queue_;

  std::atomic<std::uint64_t> captured_frames_{0};
  std::atomic<std::uint64_t> overwritten_frames_{0};
  std::atomic<std::uint64_t> queried_frames_{0};
  std::atomic<std::uint64_t> capture_get_us_{0};
  std::atomic<std::uint64_t> capture_convert_us_{0};

  int vid_, pid_;

  void capture_start();
  void capture_stop();

  void set_float_value(const std::string & name, double value);
  void set_enum_value(const std::string & name, unsigned int value);

  void set_vid_pid(const std::string & vid_pid);
  void reset_usb() const;
};

}  // namespace io

#endif  // IO__HIKROBOT_HPP
