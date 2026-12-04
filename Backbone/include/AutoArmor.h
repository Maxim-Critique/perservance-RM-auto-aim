#include "ArmorTarget.h"
#include "ArmorPlanner.h"
#include "ArmorSolver.h"
#include "ArmorTypes.h"
#include "ArmorDetector.h"
#include <algorithm>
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
    };

    AutoArmor();
    bool AutoAim(Mat &img,const Data_Save &ds,Data_Get &dg);
    bool SafetySuppressed() const { return safety_suppressed_; }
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
    /////////////////////////////////变量/////////////////////////////
    double time_interval;                             // 两次时间间隔
    std::unique_ptr<Aim> aim_ptr;                     // 整车观测的指针
    std::unique_ptr<Planner> planner_ptr;             // 轨迹规划指针
    std::unique_ptr<Slover> solve_ptr;                // 姿态解算指针
    time_point last_time;                             // 上一次时间
    double compensate_pitch,compensate_yaw;           // pitch,yaw的补偿角
    std::unique_ptr<ArmorDetector> find_ptr;          // 识别指针（灯条+装甲板+数字分类）
    double m_next_shoot_time;                         // 下一次开火时间
    double show;                                      // 可视化开关
    bool enable_fire = false;                         // 实验阶段是否允许视觉请求发射
    bool safety_suppressed_ = false;                  // 硬故障时禁止状态机复用旧指令
    double max_model_observation_error_m = 0.15;      // 超限时抑制错误模型指令
    int m_aim_id = 0;                                 // 识别的ID
    int last_mode_ = 0;                               // 上一次的模式，用于检测模式切换
    double redetect_period_s_ = 0.20;
    double max_prediction_hold_s_ = 0.50;
    time_point last_detection_attempt_time_{};
    bool has_detection_attempt_ = false;
    bool last_detection_ran_ = false;
    bool last_prediction_only_ = false;
    double last_prediction_age_s_ = 0.0;
    bool prediction_blocked_ = false;
    StageProfile last_stage_profile_;
};
