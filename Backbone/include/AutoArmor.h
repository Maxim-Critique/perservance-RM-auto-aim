#include "ArmorTarget.h"
#include "ArmorPlanner.h"
#include "ArmorSolver.h"
#include "ArmorTypes.h"
#include "ArmorDetector.h"
#include <algorithm>
#include <deque>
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
        double manage_yaw_deg = 0.0;
        double observed_yaw_deg = 0.0;
        double selection_offset_m = 0.0;
        double model_observation_error_m = 0.0;
        bool safety_suppressed = false;
        int tracking_frame_phase = 0;
        bool lost_search_active = false;
        int lost_search_direction = 0;
        double lost_search_yaw_deg = 0.0;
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
    // Track target yaw over recent valid frames so a loss can start a bounded
    // reverse search without involving the electrical-control implementation.
    void UpdateTrackingMotion(double target_yaw, const time_point &timestamp);
    int DetermineLostSearchDirection() const;
    bool BeginLostSearch(const Data_Save &ds);
    bool SendLostSearch(const Data_Save &ds, Data_Get &dg);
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
    double max_model_observation_error_m = 0.15;      // 超限时抑制错误模型指令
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

    std::deque<double> recent_yaw_deltas_;
    bool has_last_tracking_yaw_ = false;
    double last_tracking_yaw_ = 0.0;
    time_point last_tracking_timestamp_{};
    int last_motion_direction_ = 0;

    bool lost_search_active_ = false;
    int lost_search_direction_ = 0;
    double lost_search_origin_yaw_ = 0.0;
    double lost_search_yaw_ = 0.0;
    time_point lost_search_start_time_{};
    double lost_search_span_deg_ = 10.0;
    double lost_search_speed_deg_s_ = 10.0;
};
