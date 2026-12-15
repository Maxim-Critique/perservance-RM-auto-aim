#ifndef TOOLS_CAMERA_PROFILE_HPP
#define TOOLS_CAMERA_PROFILE_HPP

#include <chrono>
#include <cstdint>
#include <fstream>
#include <string>

namespace tools {

// Lightweight per-frame telemetry for the first minute of a live action run.
// The file is plain tab-separated text so it can be copied from the robot and
// opened directly in a spreadsheet or processed with awk/python.
class CameraProfileWriter {
public:
    explicit CameraProfileWriter(const std::string &project_root,
                                 double duration_s = 60.0);
    ~CameraProfileWriter();

    void Record(std::uint64_t frame_index,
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
                const std::string &state_mode);

    bool Enabled() const { return writer_.is_open(); }
    const std::string &Path() const { return path_; }

private:
    std::ofstream writer_;
    std::string path_;
    std::chrono::steady_clock::time_point start_time_;
    double duration_s_;
    std::uint64_t records_ = 0;
};

}  // namespace tools

#endif  // TOOLS_CAMERA_PROFILE_HPP
