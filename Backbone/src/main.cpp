#include <unistd.h>
#include <fcntl.h>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <string>
#include <thread>
#include <linux/videodev2.h>
#include "AutoArmor.h"
#include "AutoBuff.h"
#include "hikrobot.hpp"
#include "usbcamera.hpp"
#include "exiter.hpp"
#include "SerialPort.h"
#include "ros2.hpp"
#include "perceptron.hpp"
#include "recorder.hpp"
#include "camera_profile.hpp"
#include "State.h"

struct ControlAngles {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
};

ControlAngles DecodeControlAngles(const Data_Get& dg) {
    const uint32_t x_u = (static_cast<uint32_t>(dg.raw_data[2]) << 24) |
                         (static_cast<uint32_t>(dg.raw_data[3]) << 16) |
                         (static_cast<uint32_t>(dg.raw_data[4]) << 8) |
                         static_cast<uint32_t>(dg.raw_data[5]);
    const uint32_t y_u = (static_cast<uint32_t>(dg.raw_data[6]) << 24) |
                         (static_cast<uint32_t>(dg.raw_data[7]) << 16) |
                         (static_cast<uint32_t>(dg.raw_data[8]) << 8) |
                         static_cast<uint32_t>(dg.raw_data[9]);
    return {
        static_cast<double>(static_cast<int32_t>(x_u)) * 1e-4,
        static_cast<double>(static_cast<int32_t>(y_u)) * 1e-4};
}


void drawAngleInfo(cv::Mat& img, const Data_Save& data, const Data_Get& dg) {
    cv::putText(img, cv::format("Y:%.1f P:%.1f R:%.1f", 
                tools::R2D(data.camera_yaw_angle), 
                tools::R2D(data.camera_pitch_angle), 
                tools::R2D(data.camera_roll_angle)),
                cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
    cv::putText(img, cv::format("Mode:%s", AimStateMachine::Instance().ModeName()),
                cv::Point(10, 60), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);

    const auto command = DecodeControlAngles(dg);
    cv::putText(img, cv::format("dg x:%.4f y:%.4f id:%u f:%u fire:%u",
                command.yaw_deg, command.pitch_deg,
                static_cast<unsigned>(dg.raw_data[17]),
                static_cast<unsigned>(dg.raw_data[18]),
                static_cast<unsigned>(dg.raw_data[19])),
                cv::Point(10, 90), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
}


int main()
{
    auto yaml = YAML::LoadFile(YamlPath);
    auto exposure_armor = yaml["Camera"]["exposure_armor"].as<double>();
    auto exposure_buff = yaml["Camera"]["exposure_buff"].as<double>();
    auto show = yaml["Camera"]["show"].as<int>();
    // The auxiliary USB cameras are optional.  Keep them disabled by default
    // while the two side cameras are being repaired; this also avoids opening
    // unavailable /dev/video devices and starting two extra inference threads.
    const auto usb_enabled_node = yaml["USBCamera"]["enabled"];
    const bool usb_camera_enabled = usb_enabled_node
        ? usb_enabled_node.as<bool>() : false;
    const auto display_width_node = yaml["Camera"]["display_max_width"];
    const auto display_height_node = yaml["Camera"]["display_max_height"];
    int display_max_width = display_width_node
        ? display_width_node.as<int>() : 960;
    int display_max_height = display_height_node
        ? display_height_node.as<int>() : 720;
    if(display_max_width <= 0) display_max_width = 960;
    if(display_max_height <= 0) display_max_height = 720;
    tools::Exiter exiter;
    std::unique_ptr<io::HikRobot> camera_ = std::make_unique<io::HikRobot>(exposure_armor, 0, "2bdf:0001");
    std::unique_ptr<io::SerialPort> serial_ = std::make_unique<io::SerialPort>("/dev/ttyACM0");
    std::unique_ptr<io::ROS2>ros2_ = std::make_unique<io::ROS2>();
    std::unique_ptr<AutoArmor> armor_ = std::make_unique<AutoArmor>();
    std::unique_ptr<AutoBuff> buff_ = std::make_unique<AutoBuff>();
    std::unique_ptr<io::USBCamera> usb_camera0;
    std::unique_ptr<io::USBCamera> usb_camera2;
    if (usb_camera_enabled) {
        usb_camera0 = std::make_unique<io::USBCamera>("video0", YamlPath);
        usb_camera2 = std::make_unique<io::USBCamera>("video2", YamlPath);
    }
    std::unique_ptr<Omniperception::Perceptron> perceptron; 
    Mat img;time_point t;Data_Save ds;Data_Get dg;
    int last_mode = -1;
    std::filesystem::path profile_project_root =
        std::filesystem::path(YamlPath).parent_path();
    const auto current_dir = std::filesystem::current_path();
    if(std::filesystem::exists(current_dir / "text.yaml")){
        profile_project_root = current_dir;
    }else if(current_dir.filename() == "build" &&
             std::filesystem::exists(current_dir.parent_path() / "text.yaml")){
        profile_project_root = current_dir.parent_path();
    }
    tools::CameraProfileWriter camera_profile(
        profile_project_root.string(), 60.0);
    std::uint64_t profile_frame_index = 0;
    tools::Recorder recorder(165);  // 30fps录制

    // One-second, low-overhead telemetry for the real-camera profiling script.
    auto profile_last_report = std::chrono::steady_clock::now();
    auto profile_last_camera_stats = camera_->GetStats();
    std::uint64_t profile_loop_count = 0;
    std::uint64_t profile_detection_count = 0;
    std::uint64_t profile_prediction_count = 0;
    double profile_camera_query_ms = 0.0;
    double profile_serial_query_ms = 0.0;
    double profile_record_ms = 0.0;
    double profile_vision_ms = 0.0;
    double profile_control_ms = 0.0;
    double profile_display_ms = 0.0;
    double profile_frame_age_ms = 0.0;
    double profile_frame_age_max_ms = 0.0;

    while(!exiter.exit()){
        double frame_camera_query_ms = 0.0;
        double frame_serial_query_ms = 0.0;
        double frame_record_ms = 0.0;
        double frame_vision_ms = 0.0;
        double frame_control_ms = 0.0;
        double frame_display_ms = 0.0;
        bool frame_detection_ran = false;
        bool frame_prediction_only = false;
        double frame_prediction_age_s = 0.0;
        bool frame_safety_suppressed = false;
        bool frame_lost_search = false;
        std::string frame_state_mode = "NonArmor";
        AutoArmor::StageProfile frame_stage_profile{};
        auto stage_begin = std::chrono::steady_clock::now();
        const bool camera_frame_available = camera_->Query(img,t);
        auto stage_end = std::chrono::steady_clock::now();
        frame_camera_query_ms = std::chrono::duration<double, std::milli>(
            stage_end - stage_begin).count();
        profile_camera_query_ms += frame_camera_query_ms;

        // A camera reconnect must not freeze the control/UI loop.  Send a
        // zeroed target command and keep repainting the last available frame
        // until the capture daemon supplies a new image.
        if (!camera_frame_available) {
            dg.Vision2Control();
            serial_->SendData(dg);
            if (show && !img.empty()) {
                cv::putText(
                    img, "CAMERA FRAME TIMEOUT / RECONNECTING",
                    cv::Point(10, 125), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                    cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
                cv::Mat display_img = img;
                if (img.cols > display_max_width ||
                    img.rows > display_max_height) {
                    const double scale = std::min(
                        static_cast<double>(display_max_width) / img.cols,
                        static_cast<double>(display_max_height) / img.rows);
                    cv::resize(img, display_img, cv::Size(), scale, scale,
                               cv::INTER_AREA);
                }
                imshow("image", display_img);
                cv::waitKey(1);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        const double frame_age_ms = std::chrono::duration<double, std::milli>(
            stage_end - t).count();
        profile_frame_age_ms += frame_age_ms;
        if (frame_age_ms > profile_frame_age_max_ms) {
            profile_frame_age_max_ms = frame_age_ms;
        }

        stage_begin = std::chrono::steady_clock::now();
        serial_->Query(ds,t);
        stage_end = std::chrono::steady_clock::now();
        frame_serial_query_ms = std::chrono::duration<double, std::milli>(
            stage_end - stage_begin).count();
        profile_serial_query_ms += frame_serial_query_ms;

        stage_begin = std::chrono::steady_clock::now();
        recorder.record(img, ds);
        stage_end = std::chrono::steady_clock::now();
        frame_record_ms = std::chrono::duration<double, std::milli>(
            stage_end - stage_begin).count();
        profile_record_ms += frame_record_ms;
        
        stage_begin = std::chrono::steady_clock::now();
        if(!ds.armor_or_buff||ds.armor_or_buff == 3){
            if(ds.armor_or_buff != last_mode) camera_->SetExposure(exposure_armor);
            armor_->AutoAim(img,ds,dg);
            frame_detection_ran = armor_->LastDetectionRan();
            frame_prediction_only = armor_->LastPredictionOnly();
            frame_prediction_age_s = armor_->LastPredictionAgeSeconds();
            frame_stage_profile = armor_->LastStageProfile();
            frame_safety_suppressed = armor_->SafetySuppressed();
            frame_lost_search = armor_->LostSearchActive();
            if (usb_camera_enabled && !perceptron) {
                perceptron = std::make_unique<Omniperception::Perceptron>(
                    usb_camera0.get(), usb_camera2.get(), ds.color, YamlPath);
            }
            auto& state = AimStateMachine::Instance();
            if (usb_camera_enabled && perceptron &&
                !frame_safety_suppressed && state.NeedPerceptron(dg)) {
                auto list = perceptron->GetDetectionQueue();
                if(!list.empty()) dg.Vision2Control((tools::R2D(_std_radian(ds.camera_yaw_angle+ list[0].delta_yaw)))*1e4,tools::R2D(list[0].delta_pitch)*1e4,0,2,0);
                ros2_->publish(ds.go_back);
            }else if(ds.go_back == 1) ros2_->publish(1);
            else ros2_->publish(0);
            if(frame_lost_search) state.LostSearch(dg);
            else if(frame_safety_suppressed) state.Suppress(dg);
            else state.Step(t, dg);
            frame_state_mode = state.ModeName();
            if (perceptron) perceptron->SetActive(state.UsbActive());
        }else{
            if(ds.armor_or_buff != last_mode) camera_->SetExposure(exposure_buff);
            ros2_->publish(ds.go_back);
            buff_->AutoAim(img,ds,dg);
        }
        stage_end = std::chrono::steady_clock::now();
        frame_vision_ms = std::chrono::duration<double, std::milli>(
            stage_end - stage_begin).count();
        profile_vision_ms += frame_vision_ms;
        if(frame_detection_ran) ++profile_detection_count;
        if(frame_prediction_only) ++profile_prediction_count;

        stage_begin = std::chrono::steady_clock::now();
        last_mode = static_cast<int>(ds.armor_or_buff);
        tools::logger()->debug("ds.go_back {} ,mode {}",ds.go_back,ds.armor_or_buff);

        std::vector<int16_t> received_data = ros2_->subscribe_autoaim_target();
        if(!received_data.empty()) {
            dg.Nav2Control(received_data[0],received_data[1]);
            tools::logger()->debug("received_data {} {}",received_data[0],received_data[1]);
        }

        serial_->SendData(dg);
        stage_end = std::chrono::steady_clock::now();
        frame_control_ms = std::chrono::duration<double, std::milli>(
            stage_end - stage_begin).count();
        profile_control_ms += frame_control_ms;

        stage_begin = std::chrono::steady_clock::now();
        if(show)
        {            
            drawAngleInfo(img, ds, dg);
            // Resize only the display copy. Detection, calibration and the
            // recorded camera frame keep their original pixels and field of
            // view; INTER_AREA preserves the complete view without cropping.
            cv::Mat display_img = img;
            if(!img.empty() &&
               (img.cols > display_max_width || img.rows > display_max_height)){
                const double scale = std::min(
                    static_cast<double>(display_max_width) / img.cols,
                    static_cast<double>(display_max_height) / img.rows);
                cv::resize(img, display_img, cv::Size(), scale, scale,
                           cv::INTER_AREA);
            }
            imshow("image", display_img);
            cv::waitKey(1);
        }
        stage_end = std::chrono::steady_clock::now();
        frame_display_ms = std::chrono::duration<double, std::milli>(
            stage_end - stage_begin).count();
        profile_display_ms += frame_display_ms;

        const auto frame_camera_stats = camera_->GetStats();
        const auto command_angles = DecodeControlAngles(dg);
        camera_profile.Record(
            profile_frame_index++, frame_age_ms,
            frame_camera_query_ms, frame_serial_query_ms, frame_record_ms,
            frame_vision_ms, frame_control_ms, frame_display_ms,
            frame_stage_profile.detector_total_ms,
            frame_stage_profile.find_light_ms,
            frame_stage_profile.find_armor_ms,
            frame_stage_profile.extract_numbers_ms,
            frame_stage_profile.classify_ms,
            frame_stage_profile.detector_visualize_ms,
            frame_stage_profile.solve_pnp_ms,
            frame_stage_profile.ekf_ms,
            frame_stage_profile.planner_ms,
            frame_camera_stats.captured_frames,
            frame_camera_stats.overwritten_frames,
            frame_camera_stats.queried_frames,
            frame_detection_ran, frame_prediction_only,
             frame_prediction_age_s, static_cast<int>(ds.armor_or_buff),
             frame_stage_profile.aim_locked,
             frame_stage_profile.observer_present,
             frame_stage_profile.observer_lost,
             frame_stage_profile.model_available,
             frame_stage_profile.plan_valid,
             frame_stage_profile.selected_index,
             frame_stage_profile.preferred_index,
             frame_stage_profile.legacy_nearest_index,
             frame_stage_profile.target_yaw_deg,
             frame_stage_profile.target_pitch_deg,
             frame_stage_profile.manage_yaw_deg,
             frame_stage_profile.observed_yaw_deg,
             command_angles.yaw_deg,
             command_angles.pitch_deg,
             tools::R2D(ds.raw_camera_yaw_angle),
             tools::R2D(ds.raw_camera_pitch_angle),
             tools::R2D(ds.camera_yaw_angle),
             tools::R2D(ds.camera_pitch_angle),
             frame_stage_profile.selection_offset_m,
             frame_stage_profile.model_observation_error_m,
             frame_safety_suppressed,
             frame_stage_profile.tracking_frame_phase,
             frame_stage_profile.lost_search_active,
             frame_stage_profile.lost_search_direction,
             frame_stage_profile.lost_search_yaw_deg,
             frame_stage_profile.control_profile,
             frame_stage_profile.radial_distance_m,
             frame_stage_profile.radial_distance_avg_3s_m,
             frame_stage_profile.tangent_speed_mps,
             frame_stage_profile.tangent_speed_avg_3s_mps,
             frame_stage_profile.lost_search_omega_deg_s,
             frame_stage_profile.command_yaw_rate_limit_deg_s,
             frame_stage_profile.command_pitch_rate_limit_deg_s,
             frame_state_mode);

        ++profile_loop_count;
        const auto profile_now = std::chrono::steady_clock::now();
        const double profile_window_s = std::chrono::duration<double>(
            profile_now - profile_last_report).count();
        if (profile_window_s >= 1.0) {
            const auto camera_stats = camera_->GetStats();
            const double capture_fps = static_cast<double>(
                camera_stats.captured_frames -
                profile_last_camera_stats.captured_frames) / profile_window_s;
            const double consume_fps = static_cast<double>(
                camera_stats.queried_frames -
                profile_last_camera_stats.queried_frames) / profile_window_s;
            const double overwritten_fps = static_cast<double>(
                camera_stats.overwritten_frames -
                profile_last_camera_stats.overwritten_frames) / profile_window_s;
            const double loop_fps = static_cast<double>(profile_loop_count) /
                profile_window_s;
            const double divisor = profile_loop_count == 0
                ? 1.0 : static_cast<double>(profile_loop_count);

            tools::logger()->info(
                "[CAMERA_PROFILE] window_s={:.2f} loop_fps={:.1f} "
                "capture_fps={:.1f} consume_fps={:.1f} "
                "overwritten_total={} overwritten_fps={:.1f} "
                "full_detection_fps={:.1f} prediction_fps={:.1f} "
                "frame_age_avg_ms={:.2f} frame_age_max_ms={:.2f} "
                "camera_query_ms={:.2f} serial_query_ms={:.2f} "
                "record_ms={:.2f} vision_ms={:.2f} control_ms={:.2f} "
                "display_ms={:.2f}",
                profile_window_s, loop_fps, capture_fps, consume_fps,
                camera_stats.overwritten_frames, overwritten_fps,
                static_cast<double>(profile_detection_count) / profile_window_s,
                static_cast<double>(profile_prediction_count) / profile_window_s,
                profile_frame_age_ms / divisor, profile_frame_age_max_ms,
                profile_camera_query_ms / divisor,
                profile_serial_query_ms / divisor,
                profile_record_ms / divisor,
                profile_vision_ms / divisor,
                profile_control_ms / divisor,
                profile_display_ms / divisor);

            profile_last_report = profile_now;
            profile_last_camera_stats = camera_stats;
            profile_loop_count = 0;
            profile_detection_count = 0;
            profile_prediction_count = 0;
            profile_camera_query_ms = 0.0;
            profile_serial_query_ms = 0.0;
            profile_record_ms = 0.0;
            profile_vision_ms = 0.0;
            profile_control_ms = 0.0;
            profile_display_ms = 0.0;
            profile_frame_age_ms = 0.0;
            profile_frame_age_max_ms = 0.0;
        }
    }
    return 0;
}


