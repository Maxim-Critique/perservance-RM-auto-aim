#include "hikrobot.hpp"

#include <libusb-1.0/libusb.h>

#include "logger.hpp"

using namespace std::chrono_literals;

namespace io
{
HikRobot::HikRobot(double exposure_us, double gain, const std::string & vid_pid,
                   double frame_rate)
: exposure_us_(exposure_us), gain_(gain),
  frame_rate_(frame_rate > 0.0 ? frame_rate : 165.0),
  daemon_quit_(false), queue_(1), vid_(-1), pid_(-1)
{
  set_vid_pid(vid_pid);
  if (libusb_init(NULL)) tools::logger()->warn("Unable to init libusb!");

  daemon_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's daemon thread started.");

    capture_start();

    while (!daemon_quit_) {
      std::this_thread::sleep_for(100ms);

      if (capturing_) continue;

      capture_stop();
      reset_usb();
      capture_start();
    }

    capture_stop();

    tools::logger()->info("HikRobot's daemon thread stopped.");
  }};
}

HikRobot::~HikRobot()
{
  daemon_quit_ = true;
  if (daemon_thread_.joinable()) daemon_thread_.join();
  tools::logger()->info("HikRobot destructed.");
}

bool HikRobot::Query(cv::Mat & img, time_point & timestamp)
{
  CameraData data;
  // A camera reconnect can take considerably longer than one frame period.
  // Keep the action loop responsive and let it send a safe no-target command
  // instead of blocking the UI/control thread for the whole reconnect.
  if (!queue_.pop_for(data, 30ms)) {
    static auto last_timeout_log = std::chrono::steady_clock::time_point{};
    const auto now = std::chrono::steady_clock::now();
    if (last_timeout_log.time_since_epoch().count() == 0 ||
        now - last_timeout_log >= 1s) {
      tools::logger()->warn(
          "HikRobot frame timeout; camera may be reconnecting");
      last_timeout_log = now;
    }
    return false;
  }
  queried_frames_.fetch_add(1, std::memory_order_relaxed);

  img = data.img;
  timestamp = data.timestamp;
  return true;
}

HikRobot::CameraStats HikRobot::GetStats() const noexcept
{
  CameraStats stats;
  stats.captured_frames = captured_frames_.load(std::memory_order_relaxed);
  stats.overwritten_frames = overwritten_frames_.load(std::memory_order_relaxed);
  stats.queried_frames = queried_frames_.load(std::memory_order_relaxed);
  stats.capture_get_us = capture_get_us_.load(std::memory_order_relaxed);
  stats.capture_convert_us =
      capture_convert_us_.load(std::memory_order_relaxed);
  return stats;
}

void HikRobot::SetExposure(double exposure_us)
{
  exposure_us_ = exposure_us;
  set_float_value("ExposureTime", exposure_us_);
}

void HikRobot::capture_start()
{
  capturing_ = false;
  capture_quit_ = false;
  // Never deliver a frame captured before a camera reconnect.
  queue_.clear();

  unsigned int ret;

  MV_CC_DEVICE_INFO_LIST device_list;
  ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_EnumDevices failed: {:#x}", ret);
    return;
  }

  if (device_list.nDeviceNum == 0) {
    tools::logger()->warn("Not found camera!");
    return;
  }

  // The previous implementation always opened the first enumerated USB
  // device.  Enumeration order changes when cameras are unplugged or when
  // the side cameras are present, so the main camera could silently inherit
  // another device's trigger/frame-rate configuration.  Prefer the requested
  // VID:PID and keep a safe first-device fallback for old deployments.
  MV_CC_DEVICE_INFO *selected_info = nullptr;
  for (unsigned int i = 0; i < device_list.nDeviceNum; ++i) {
    auto *candidate = device_list.pDeviceInfo[i];
    if (!candidate) continue;
    if (vid_ >= 0 && pid_ >= 0 &&
        candidate->nTLayerType == MV_USB_DEVICE &&
        candidate->SpecialInfo.stUsb3VInfo.idVendor ==
            static_cast<unsigned short>(vid_) &&
        candidate->SpecialInfo.stUsb3VInfo.idProduct ==
            static_cast<unsigned short>(pid_)) {
      selected_info = candidate;
      tools::logger()->info(
          "Selected HikRobot USB camera {:04x}:{:04x} at index {}",
          vid_, pid_, i);
      break;
    }
  }
  if (!selected_info) {
    selected_info = device_list.pDeviceInfo[0];
    tools::logger()->warn(
        "Requested HikRobot camera {:04x}:{:04x} was not found; "
        "falling back to enumerated device 0",
        vid_, pid_);
  }

  ret = MV_CC_CreateHandle(&handle_, selected_info);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_CreateHandle failed: {:#x}", ret);
    handle_ = nullptr;
    return;
  }

  ret = MV_CC_OpenDevice(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_OpenDevice failed: {:#x}", ret);
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    return;
  }
  device_open_ = true;

  set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
  set_enum_value("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_enum_value("GainAuto", MV_GAIN_MODE_CONTINUOUS);
  set_float_value("ExposureTime", exposure_us_);

  // Explicitly force free-run acquisition.  A camera left in trigger mode can
  // report a healthy connection while delivering only ~24 FPS, which makes
  // the host loop appear to have stalled even though vision takes a few ms.
  ret = MV_CC_SetEnumValueByString(handle_, "TriggerMode", "Off");
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetEnumValueByString(TriggerMode=Off) failed: {:#x}", ret);
  }

  ret = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
  if (ret != MV_OK) {
    tools::logger()->warn(
        "MV_CC_SetBoolValue(AcquisitionFrameRateEnable=true) failed: {:#x}",
        ret);
  }

  ret = MV_CC_SetFloatValue(
      handle_, "AcquisitionFrameRate", static_cast<float>(frame_rate_));
  if (ret != MV_OK) {
    tools::logger()->warn(
        "MV_CC_SetFloatValue(AcquisitionFrameRate={}) failed: {:#x}; "
        "trying legacy frame-rate API",
        frame_rate_, ret);
    const auto legacy_ret = MV_CC_SetFrameRate(
        handle_, static_cast<float>(frame_rate_));
    if (legacy_ret != MV_OK) {
      tools::logger()->warn("MV_CC_SetFrameRate failed: {:#x}", legacy_ret);
    }
  }

  MVCC_FLOATVALUE resulting_frame_rate{};
  ret = MV_CC_GetFloatValue(
      handle_, "ResultingFrameRate", &resulting_frame_rate);
  if (ret == MV_OK) {
    tools::logger()->info(
        "HikRobot frame-rate request {:.1f} FPS, resulting {:.1f} FPS",
        frame_rate_, resulting_frame_rate.fCurValue);
    if (resulting_frame_rate.fCurValue < frame_rate_ * 0.80) {
      tools::logger()->warn(
          "HikRobot resulting frame rate is far below request; "
          "check USB3 link, trigger state and exposure limits");
    }
  } else {
    tools::logger()->warn(
        "Unable to read ResultingFrameRate after configuration: {:#x}", ret);
  }

  // Keep only the newest SDK image.  This prevents an output-buffer backlog
  // from turning a temporary processing overrun into a multi-second lag.
  ret = MV_CC_SetGrabStrategy(handle_, MV_GrabStrategy_LatestImagesOnly);
  if (ret != MV_OK) {
    tools::logger()->warn(
        "MV_CC_SetGrabStrategy(LatestImagesOnly) failed: {:#x}", ret);
  }
  ret = MV_CC_SetImageNodeNum(handle_, 2);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetImageNodeNum(2) failed: {:#x}", ret);
  }

  ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StartGrabbing failed: {:#x}", ret);
    return;
  }

  capture_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's capture thread started.");

    capturing_ = true;

    MV_FRAME_OUT raw;
    while (!capture_quit_) {
      // GetImageBuffer blocks until a frame arrives; an extra fixed sleep here
      // only adds latency and reduces the attainable unlimited-loop rate.
      unsigned int ret;
      unsigned int nMsec = 100;

      const auto get_begin = std::chrono::steady_clock::now();
      ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);
      const auto get_end = std::chrono::steady_clock::now();
      if (ret != MV_OK) {
        tools::logger()->warn("MV_CC_GetImageBuffer failed: {:#x}", ret);
        break;
      }
      capture_get_us_.fetch_add(
          static_cast<std::uint64_t>(std::chrono::duration_cast<
              std::chrono::microseconds>(get_end - get_begin).count()),
          std::memory_order_relaxed);

      auto timestamp = std::chrono::steady_clock::now();
      cv::Mat img(cv::Size(raw.stFrameInfo.nWidth, raw.stFrameInfo.nHeight), CV_8U, raw.pBufAddr);
      const auto & frame_info = raw.stFrameInfo;
      auto pixel_type = frame_info.enPixelType;
      cv::Mat dst_image;
      const static std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
        {PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2RGB},
        {PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2RGB},
        {PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2RGB},
        {PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2RGB}};
      const auto convert_begin = std::chrono::steady_clock::now();
      cv::cvtColor(img, dst_image, type_map.at(pixel_type));
      const auto convert_end = std::chrono::steady_clock::now();
      capture_convert_us_.fetch_add(
          static_cast<std::uint64_t>(std::chrono::duration_cast<
              std::chrono::microseconds>(convert_end - convert_begin).count()),
          std::memory_order_relaxed);
      img = dst_image;

      if (queue_.push({img, timestamp})) {
        overwritten_frames_.fetch_add(1, std::memory_order_relaxed);
      }
      captured_frames_.fetch_add(1, std::memory_order_relaxed);

      ret = MV_CC_FreeImageBuffer(handle_, &raw);
      if (ret != MV_OK) {
        tools::logger()->warn("MV_CC_FreeImageBuffer failed: {:#x}", ret);
        break;
      }
    }

    capturing_ = false;
    tools::logger()->info("HikRobot's capture thread stopped.");
  }};
}

void HikRobot::capture_stop()
{
  capture_quit_ = true;
  if (capture_thread_.joinable()) capture_thread_.join();

  // capture_start can fail before a handle is created (or before the device
  // is opened).  Do not call SDK stop/close functions on an invalid handle
  // while the daemon is retrying a disconnected camera.
  if (!device_open_ || handle_ == nullptr) {
    handle_ = nullptr;
    device_open_ = false;
    return;
  }

  unsigned int ret;

  ret = MV_CC_StopGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StopGrabbing failed: {:#x}", ret);
  }

  ret = MV_CC_CloseDevice(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_CloseDevice failed: {:#x}", ret);
  }

  ret = MV_CC_DestroyHandle(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_DestroyHandle failed: {:#x}", ret);
  }
  handle_ = nullptr;
  device_open_ = false;
}

void HikRobot::set_float_value(const std::string & name, double value)
{
  unsigned int ret;

  ret = MV_CC_SetFloatValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetFloatValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_enum_value(const std::string & name, unsigned int value)
{
  unsigned int ret;

  ret = MV_CC_SetEnumValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetEnumValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_vid_pid(const std::string & vid_pid)
{
  auto index = vid_pid.find(':');
  if (index == std::string::npos) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
    return;
  }

  auto vid_str = vid_pid.substr(0, index);
  auto pid_str = vid_pid.substr(index + 1);

  try {
    vid_ = std::stoi(vid_str, 0, 16);
    pid_ = std::stoi(pid_str, 0, 16);
  } catch (const std::exception &) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
  }
}

void HikRobot::reset_usb() const
{
  if (vid_ == -1 || pid_ == -1) return;

  // https://github.com/ralight/usb-reset/blob/master/usb-reset.c
  auto handle = libusb_open_device_with_vid_pid(NULL, vid_, pid_);
  if (!handle) {
    tools::logger()->warn("Unable to open usb!");
    return;
  }

  if (libusb_reset_device(handle))
    tools::logger()->warn("Unable to reset usb!");
  else
    tools::logger()->info("Reset usb successfully :)");

  libusb_close(handle);
}

}  // namespace io
