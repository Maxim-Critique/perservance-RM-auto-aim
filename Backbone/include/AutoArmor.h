#include "ArmorTarget.h"
#include "ArmorPlanner.h"
#include "ArmorSolver.h"
#include "ArmorTypes.h"
#include "ArmorDetector.h"
#include <algorithm>
#include <deque>
#include <cstddef>
#include <string>
#include <sys/time.h>

class AutoArmor{
public:
    struct StageProfile {
        double detector_total_ms = 0.0;
        double find_light_ms = 0.0;
        double find_armor_ms = 0.0;
        double extract_numbers_ms = 0.0;
        double classify_ms = 0.0;
        double detector_visualize_ms = 0.0;
        double solve_pnp_ms = 0.0;
        double ekf_ms = 0.0;
        double planner_ms = 0.0;
        // Tracking state and planner diagnostics are kept beside the timing
        // profile so the camera log can explain a lost-target frame without
        // requiring a second, unsynchronised debug stream.
        bool aim_locked = false;
        bool observer_present = false;
        bool observer_lost = false;
        bool model_available = false;
        bool plan_valid = false;
        int selected_index = -1;
        int preferred_index = -1;
        int legacy_nearest_index = -1;
        double target_yaw_deg = 0.0;
        double target_pitch_deg = 0.0;
        double manage_yaw_deg = 0.0;
        double observed_yaw_deg = 0.0;
        double raw_preview_x_m = 0.0;
        double raw_preview_y_m = 0.0;
        double raw_preview_z_m = 0.0;
        double applied_preview_x_m = 0.0;
        double applied_preview_y_m = 0.0;
        double applied_preview_z_m = 0.0;
        double preview_step_m = 0.0;
        double preview_speed_mps = 0.0;
        double aim_tolerance_distance_m = 0.0;
        bool aim_tolerance_pass = false;
        bool preview_point_held = false;
        int preview_update_reason = 0;
        double selection_offset_m = 0.0;
        double model_observation_error_m = 0.0;
        bool safety_suppressed = false;
        int tracking_frame_phase = 0;
        bool lost_search_active = false;
        int lost_search_direction = 0;
        double lost_search_yaw_deg = 0.0;
        // Time and confirmation state of the host-owned lost-search lease.
        double lost_search_elapsed_s = 0.0;
        int lost_search_reacquire_streak = 0;
        // Three-second motion summary used by adaptive lost-target search.
        // 0=auto, 1/2 are retained only for old configuration files, and 3
        // is the selected host-side stable profile. The current USB feedback
        // frame does not carry the H7 switch combination or Gimbal_Mode.
        int control_profile = 3;
        double radial_distance_m = 0.0;
        double radial_distance_avg_3s_m = 0.0;
        double tangent_speed_mps = 0.0;
        double tangent_speed_avg_3s_mps = 0.0;
        double lost_search_omega_deg_s = 0.0;
        double command_yaw_rate_limit_deg_s = 0.0;
        double command_pitch_rate_limit_deg_s = 0.0;
    };

    AutoArmor();
    bool AutoAim(Mat &img,const Data_Save &ds,Data_Get &dg);
    bool SafetySuppressed() const { return safety_suppressed_; }
    bool LostSearchActive() const { return lost_search_active_; }
    bool LastDetectionRan() const { return last_detection_ran_; }
    bool LastPredictionOnly() const { return last_prediction_only_; }
    double LastPredictionAgeSeconds() const { return last_prediction_age_s_; }
    StageProfile LastStageProfile() const { return last_stage_profile_; }
private:
    // 发ID
    int FoundID(string x);
    // 从多个装甲板中按照ID选择进整车观测的装甲板
    Armors ChooseProcess(Armors &armors,const Data_Save &ds);
    // 发送给电控
    void Transmit(const Gimbal_Angle &gimbal_angle,const Data_Save &ds,Data_Get &dg);
    // 读取配置文件
    YAML::Node readYAML(const std::string& filename);
    // 可视化
    void ShowArmors(const Armors &armor,Mat &img);
    struct MotionSample {
        time_point timestamp{};
        double radial_distance_m = 0.0;
        double tangent_speed_mps = 0.0;
    };

    struct MotionSummary {
        bool valid = false;
        std::size_t sample_count = 0;
        double radial_distance_m = 0.0;
        double tangent_speed_mps = 0.0;
        double radial_distance_avg_m = 0.0;
        double tangent_speed_avg_mps = 0.0;
    };

    // Estimate line-of-sight radial distance and tangential speed from the
    // kinematic model, retaining the last motion_window_s_ seconds.
    void UpdateTrackingMotion(
        const std::shared_ptr<KinematicModel> &model,
        int selected_index,
        double target_yaw,
        const time_point &timestamp);
    MotionSummary SummarizeTrackingMotion(const time_point &timestamp) const;
    void ResetTrackingMotion();
    // End a bounded lost-target search and invalidate its seed.  This must not
    // clear the three-second tracking history: that history is the input to
    // the next reverse-search seed.
    void EndLostSearch();
    int DetermineLostSearchDirection() const;
    bool BeginLostSearch(const Data_Save &ds);
    bool SendLostSearch(const Data_Save &ds, Data_Get &dg);
    double LostSearchElapsedSeconds(const time_point &timestamp) const;
    void ResetCommandSlewToFeedback(const Data_Save &ds);
    void ApplyCommandSlew(
        double desired_yaw_deg,
        double desired_pitch_deg,
        const time_point &timestamp,
        double &yaw_deg,
        double &pitch_deg);
    // Keep the predicted hit disk stable inside the projected armor tolerance
    // region, and cap only the spatial step when a new preview point is needed.
    bool ApplyPreviewPointPolicy(
        Gimbal_Angle &gimbal_angle,
        const ArmorPlanDebugInfo &plan,
        const Data_Save &ds);
    void ResetPreviewPoint();
    /////////////////////////////////变量/////////////////////////////
    double time_interval;                             // 两次时间间隔
    std::unique_ptr<Aim> aim_ptr;                     // 整车观测的指针
    std::unique_ptr<Planner> planner_ptr;             // 轨迹规划指针
    std::unique_ptr<Slover> solve_ptr;                // 姿态解算指针
    time_point last_time;                             // 上一次时间
    double compensate_pitch,compensate_yaw;           // pitch,yaw的补偿角
    std::unique_ptr<ArmorDetector> find_ptr;          // 识别指针（灯条+装甲板+数字分类）
    std::string vision_backend_ = "legacy";          // 当前图像识别后端
    std::string vision_config_path_;
    double m_next_shoot_time;                         // 下一次开火时间
    double show;                                      // 主相机可视化开关
    bool show_motion_state = false;                   // 白底运动状态窗口，默认关闭
    bool enable_fire = false;                         // 实验阶段是否允许视觉请求发射
    bool fire_simulation = true;                      // 只在画面显示开火条件，不发送真实开火
    bool safety_suppressed_ = false;                  // 硬故障时禁止状态机复用旧指令
    // A tight observation gate is for the fire request only.  Tracking must
    // tolerate normal EKF/PnP latency and close-range depth error; otherwise
    // a valid target is downgraded to yaw-only lost-search output.
    double max_model_observation_error_m = 0.15;
    double max_command_model_observation_error_m = 0.75;
    bool fire_suppressed_by_model_ = false;
    int m_aim_id = 0;                                 // 识别的ID
    int last_mode_ = 0;                               // 上一次的模式，用于检测模式切换
    int redetect_cycle_frames_ = 6;
    int redetect_active_frames_ = 2;
    int tracking_frame_phase_ = 0;
    double max_prediction_hold_s_ = 0.50;
    // A short mismatch grace period prevents one bad association from
    // cancelling an already active reverse search.  It never permits fire.
    int model_mismatch_grace_frames_ = 2;
    int model_mismatch_streak_ = 0;
    bool last_detection_ran_ = false;
    bool last_prediction_only_ = false;
    double last_prediction_age_s_ = 0.0;
    bool prediction_blocked_ = false;
    StageProfile last_stage_profile_;

    std::deque<MotionSample> motion_history_;
    double motion_window_s_ = 3.0;
    int motion_min_samples_ = 5;
    MotionSummary last_motion_summary_;
    bool has_last_tracking_yaw_ = false;
    double last_tracking_yaw_ = 0.0;
    time_point last_tracking_timestamp_{};
    int last_motion_direction_ = 0;

    bool lost_search_active_ = false;
    int lost_search_direction_ = 0;
    double lost_search_origin_yaw_ = 0.0;
    double lost_search_yaw_ = 0.0;
    time_point lost_search_start_time_{};
    time_point lost_search_last_update_time_{};
    double lost_search_span_deg_ = 10.0;
    double lost_search_speed_deg_s_ = 10.0;
    double lost_search_reverse_fraction_ = 0.5;
    double lost_search_min_range_m_ = 0.5;
    double lost_search_range_gain_m_ = 1.5;
    double lost_search_min_gain_ = 0.30;
    double lost_search_max_rate_deg_s_ = 90.0;
    double lost_search_max_accel_deg_s2_ = 360.0;
    double lost_search_adaptive_duration_s_ = 5.0;
    double lost_search_min_duration_s_ = 5.0;
    double lost_search_timeout_s_ = 5.0;
    double lost_search_last_omega_rad_s_ = 0.0;
    double lost_search_radial_distance_m_ = 0.0;
    double lost_search_tangent_speed_mps_ = 0.0;
    bool lost_search_motion_valid_ = false;
    int lost_search_sweep_count_ = 0;
    bool lost_search_exhausted_ = false;
    int lost_search_reacquire_confirm_frames_ = 3;
    int lost_search_reacquire_streak_ = 0;
    double lost_search_pitch_deg_ = 0.0;
    bool lost_search_pitch_valid_ = false;

    // The current USB feedback protocol does not expose the remote switch
    // position/Gimbal_Mode. Keep the host command policy explicit and log it.
    // Profile 3 is the selected conservative policy; the recommended H7
    // physical switch combination is left UP/right MID (s[0]=UP,s[1]=MID).
    int control_profile_ = 3;
    double command_yaw_rate_limit_deg_s_ = 240.0;
    double command_pitch_rate_limit_deg_s_ = 180.0;
    // Never turn a long camera/serial gap into a large one-frame command.
    // This is deliberately capped below one normal control period.
    double command_slew_max_interval_s_ = 0.05;

    // Geometry policy: a 3 cm hit disk must fit inside the 6 cm tolerance
    // dilation of the projected armor rectangle.  A replacement preview point
    // may move at most 8 cm per frame; velocity itself is not filtered here.
    double aim_hit_circle_radius_m_ = 0.03;
    double aim_armor_tolerance_radius_m_ = 0.06;
    double max_preview_point_step_m_ = 0.08;
    double default_plate_half_width_m_ = 0.065;
    double plate_half_height_m_ = 0.025;
    double last_plate_half_width_m_ = 0.065;
    bool preview_point_valid_ = false;
    bool preview_point_held_ = false;
    bool aim_tolerance_pass_ = false;
    int preview_update_reason_ = 0;
    Eigen::Vector3d raw_preview_point_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d applied_preview_point_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d last_raw_preview_point_ = Eigen::Vector3d::Zero();
    time_point last_raw_preview_timestamp_{};
    double preview_step_m_ = 0.0;
    double preview_speed_mps_ = 0.0;
    double aim_tolerance_distance_m_ = 0.0;
    double applied_preview_target_yaw_ = 0.0;
    double applied_preview_target_pitch_ = 0.0;
    double applied_preview_manage_yaw_ = 0.0;
    double last_valid_target_pitch_deg_ = 0.0;
    bool has_last_valid_target_pitch_ = false;
    bool has_last_command_ = false;
    double last_command_yaw_deg_ = 0.0;
    double last_command_pitch_deg_ = 0.0;
    time_point last_command_timestamp_{};
};
