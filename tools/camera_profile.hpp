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
    // Timings that belong to the host pipeline rather than to the detector
    // itself.  All *_ms fields are wall-clock durations measured with
    // steady_clock.  A per-stage instantaneous rate is 1000 / *_ms when the
    // duration is nonzero; the *_fps fields are observed frame/loop rates.
    struct FrameTiming {
        double loop_total_ms = 0.0;
        double loop_interval_ms = 0.0;
        double loop_fps = 0.0;
        double capture_fps_total = 0.0;
        double consume_fps_total = 0.0;
        double overwritten_fps_total = 0.0;
        double loop_fps_1s = 0.0;
        double capture_fps_1s = 0.0;
        double consume_fps_1s = 0.0;
        double overwritten_fps_1s = 0.0;
        double capture_get_avg_ms = 0.0;
        double capture_convert_avg_ms = 0.0;
        bool camera_frame_available = false;
        double autoaim_ms = 0.0;
        double vision_aux_ms = 0.0;
        double state_ms = 0.0;
        double nav_subscribe_ms = 0.0;
        double serial_send_ms = 0.0;
        double display_draw_ms = 0.0;
        double display_wait_ms = 0.0;
    };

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
                int command_found,
                int command_fire,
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
                double lost_search_elapsed_s,
                int lost_search_reacquire_streak,
                int control_profile,
                double radial_distance_m,
                double radial_distance_avg_3s_m,
                double tangent_speed_mps,
                double tangent_speed_avg_3s_mps,
                double lost_search_omega_deg_s,
                double command_yaw_rate_limit_deg_s,
                double command_pitch_rate_limit_deg_s,
                double pitch_target_feedback_error_deg,
                double pitch_command_target_error_deg,
                double raw_preview_x_m,
                double raw_preview_y_m,
                double raw_preview_z_m,
                double applied_preview_x_m,
                double applied_preview_y_m,
                double applied_preview_z_m,
                double preview_step_m,
                double preview_speed_mps,
                double aim_tolerance_distance_m,
                bool aim_tolerance_pass,
                bool preview_point_held,
                int preview_update_reason,
                const std::string &state_mode,
                const FrameTiming &timing);

    // Keep camera reconnect/time-out events in the same text file.  They are
    // comment lines so existing TSV readers can skip them while humans still
    // see the exact wait and loop duration that caused the missing frame.
    void RecordCameraTimeout(std::uint64_t frame_index,
                             double loop_total_ms,
                             double loop_interval_ms,
                             double camera_query_ms);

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
