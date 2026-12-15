#include "camera_profile.hpp"

#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fmt/chrono.h>
#include <fmt/format.h>
#include <iomanip>

#include "logger.hpp"

namespace tools {

CameraProfileWriter::CameraProfileWriter(const std::string &project_root,
                                         double duration_s)
    : start_time_(std::chrono::steady_clock::now()),
      duration_s_(duration_s > 0.0 ? duration_s : 60.0) {
    try {
        const char *override_dir = std::getenv("CAMERA_PROFILE_DIR");
        const std::filesystem::path output_dir = override_dir && *override_dir
            ? std::filesystem::path(override_dir)
            : std::filesystem::path(project_root) / "logs" / "camera_profile";
        std::filesystem::create_directories(output_dir);
        path_ = (output_dir / fmt::format(
            "auto_{:%Y-%m-%d_%H-%M-%S}.txt",
            std::chrono::system_clock::now())).string();
        writer_.open(path_, std::ios::out | std::ios::trunc);
        if (!writer_.is_open()) {
            tools::logger()->warn("Camera profile: cannot open {}", path_);
            return;
        }
        writer_ << std::fixed << std::setprecision(3);
        writer_ << "# camera_profile_version=6\n";
        writer_ << "# duration_s=" << duration_s_ << "\n";
        writer_ << "# tab-separated; one row per action loop\n";
        writer_ << "elapsed_ms\tframe_index\tframe_age_ms\t"
                   "camera_query_ms\tserial_query_ms\trecord_ms\t"
                   "vision_ms\tcontrol_ms\tdisplay_ms\t"
                   "detector_total_ms\tfind_light_ms\tfind_armor_ms\t"
                   "extract_numbers_ms\tclassify_ms\tdetector_visualize_ms\t"
                   "solve_pnp_ms\tekf_ms\tplanner_ms\t"
                   "captured_frames\toverwritten_frames\tqueried_frames\t"
                   "full_detection\tprediction_only\tprediction_age_ms\tmode\t"
                   "aim_locked\tobserver_present\tobserver_lost\t"
                   "model_available\tplan_valid\tselected_index\t"
                   "preferred_index\tlegacy_nearest_index\t"
                   "target_yaw_deg\ttarget_pitch_deg\tmanage_yaw_deg\t"
                   "observed_yaw_deg\t"
                   "command_yaw_deg\tcommand_pitch_deg\t"
                   "feedback_raw_yaw_deg\tfeedback_raw_pitch_deg\t"
                   "feedback_filtered_yaw_deg\tfeedback_filtered_pitch_deg\t"
                   "selection_offset_m\tmodel_observation_error_m\t"
                   "safety_suppressed\ttracking_frame_phase\t"
                   "lost_search_active\tlost_search_direction\t"
                   "lost_search_yaw_deg\tcontrol_profile\t"
                   "radial_distance_m\tradial_distance_avg_3s_m\t"
                   "tangent_speed_mps\ttangent_speed_avg_3s_mps\t"
                   "lost_search_omega_deg_s\t"
                   "command_yaw_rate_limit_deg_s\t"
                   "command_pitch_rate_limit_deg_s\tstate_mode\n";
        writer_.flush();
        tools::logger()->info("Camera profile: writing {}", path_);
    } catch (const std::exception &error) {
        tools::logger()->warn("Camera profile disabled: {}", error.what());
    }
}

CameraProfileWriter::~CameraProfileWriter() {
    if (writer_.is_open()) {
        writer_.flush();
        writer_.close();
    }
}

void CameraProfileWriter::Record(std::uint64_t frame_index,
                                 double frame_age_ms,
                                 double camera_query_ms,
                                 double serial_query_ms,
                                 double record_ms,
                                 double vision_ms,
                                 double control_ms,
                                 double display_ms,
                                 double detector_total_ms,
                                 double find_light_ms,
                                 double find_armor_ms,
                                 double extract_numbers_ms,
                                 double classify_ms,
                                 double detector_visualize_ms,
                                 double solve_pnp_ms,
                                 double ekf_ms,
                                 double planner_ms,
                                 std::uint64_t captured_frames,
                                 std::uint64_t overwritten_frames,
                                 std::uint64_t queried_frames,
                                 bool detection_ran,
                                 bool prediction_only,
                                 double prediction_age_s,
                                 int mode,
                                 bool aim_locked,
                                 bool observer_present,
                                 bool observer_lost,
                                 bool model_available,
                                 bool plan_valid,
                                 int selected_index,
                                 int preferred_index,
                                 int legacy_nearest_index,
                                 double target_yaw_deg,
                                 double target_pitch_deg,
                                 double manage_yaw_deg,
                                 double observed_yaw_deg,
                                 double command_yaw_deg,
                                 double command_pitch_deg,
                                 double feedback_raw_yaw_deg,
                                 double feedback_raw_pitch_deg,
                                 double feedback_filtered_yaw_deg,
                                 double feedback_filtered_pitch_deg,
                                 double selection_offset_m,
                                 double model_observation_error_m,
                                 bool safety_suppressed,
                                 int tracking_frame_phase,
                                 bool lost_search_active,
                                 int lost_search_direction,
                                 double lost_search_yaw_deg,
                                 int control_profile,
                                 double radial_distance_m,
                                 double radial_distance_avg_3s_m,
                                 double tangent_speed_mps,
                                 double tangent_speed_avg_3s_mps,
                                 double lost_search_omega_deg_s,
                                 double command_yaw_rate_limit_deg_s,
                                 double command_pitch_rate_limit_deg_s,
                                 const std::string &state_mode) {
    if (!writer_.is_open()) return;
    const double elapsed_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_time_).count();
    if (elapsed_s > duration_s_) return;

    writer_ << elapsed_s * 1000.0 << '\t'
            << frame_index << '\t'
            << frame_age_ms << '\t'
            << camera_query_ms << '\t'
            << serial_query_ms << '\t'
            << record_ms << '\t'
            << vision_ms << '\t'
            << control_ms << '\t'
            << display_ms << '\t'
            << detector_total_ms << '\t'
            << find_light_ms << '\t'
            << find_armor_ms << '\t'
            << extract_numbers_ms << '\t'
            << classify_ms << '\t'
            << detector_visualize_ms << '\t'
            << solve_pnp_ms << '\t'
            << ekf_ms << '\t'
            << planner_ms << '\t'
            << captured_frames << '\t'
            << overwritten_frames << '\t'
            << queried_frames << '\t'
            << (detection_ran ? 1 : 0) << '\t'
            << (prediction_only ? 1 : 0) << '\t'
            << prediction_age_s * 1000.0 << '\t'
            << mode << '\t'
            << (aim_locked ? 1 : 0) << '\t'
            << (observer_present ? 1 : 0) << '\t'
            << (observer_lost ? 1 : 0) << '\t'
            << (model_available ? 1 : 0) << '\t'
            << (plan_valid ? 1 : 0) << '\t'
            << selected_index << '\t'
            << preferred_index << '\t'
            << legacy_nearest_index << '\t'
            << target_yaw_deg << '\t'
            << target_pitch_deg << '\t'
            << manage_yaw_deg << '\t'
            << observed_yaw_deg << '\t'
            << command_yaw_deg << '\t'
            << command_pitch_deg << '\t'
            << feedback_raw_yaw_deg << '\t'
            << feedback_raw_pitch_deg << '\t'
            << feedback_filtered_yaw_deg << '\t'
            << feedback_filtered_pitch_deg << '\t'
            << selection_offset_m << '\t'
            << model_observation_error_m << '\t'
            << (safety_suppressed ? 1 : 0) << '\t'
            << tracking_frame_phase << '\t'
            << (lost_search_active ? 1 : 0) << '\t'
            << lost_search_direction << '\t'
            << lost_search_yaw_deg << '\t'
            << control_profile << '\t'
            << radial_distance_m << '\t'
            << radial_distance_avg_3s_m << '\t'
            << tangent_speed_mps << '\t'
            << tangent_speed_avg_3s_mps << '\t'
            << lost_search_omega_deg_s << '\t'
            << command_yaw_rate_limit_deg_s << '\t'
            << command_pitch_rate_limit_deg_s << '\t'
            << state_mode << '\n';
    ++records_;
    // Keep the file useful if the process is stopped or power is removed,
    // without forcing a flush on every camera frame.
    if ((records_ & 63U) == 0U) writer_.flush();
}

}  // namespace tools
