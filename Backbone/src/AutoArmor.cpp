#include "AutoArmor.h"
#include <algorithm>
#include <cmath>
#include <exception>
#include <filesystem>
#include <limits>
#include <stdexcept>

namespace
{
double WrapYaw(double yaw)
{
    return std::remainder(yaw, 2.0 * PI);
}

bool ValidTimestamp(const time_point &timestamp)
{
    return timestamp.time_since_epoch().count() > 0;
}
}

AutoArmor::AutoArmor(){
    const auto yaml = readYAML(YamlPath);
    const auto algorithm = yaml["Algorithm"];
    const auto backend = algorithm && algorithm["backend"]
        ? algorithm["backend"].as<std::string>() : "legacy";
    if (backend == "tongji") {
        std::filesystem::path config_path = algorithm["config"].as<std::string>();
        if (config_path.is_relative()) {
            config_path = std::filesystem::path(YamlPath).parent_path() / config_path;
        }
        vision_config_path_ = std::filesystem::weakly_canonical(config_path).string();
        vision_backend_ = backend;
        find_ptr = std::make_unique<ArmorDetector>(vision_config_path_, true);
    } else if (backend == "peer") {
        std::filesystem::path config_path = algorithm["config"].as<std::string>();
        if (config_path.is_relative()) {
            config_path = std::filesystem::path(YamlPath).parent_path() / config_path;
        }
        vision_config_path_ = std::filesystem::weakly_canonical(config_path).string();
        vision_backend_ = backend;
        find_ptr = std::make_unique<ArmorDetector>(vision_config_path_, backend);
        // HikRobot::Query delivers RGB after Bayer conversion; the imported
        // detector's public contract is BGR.
        find_ptr->SetInputRgb(true);
    } else if (backend == "legacy") {
        vision_backend_ = backend;
        find_ptr = std::make_unique<ArmorDetector>(
            "../model/mlp.onnx", "../model/label.txt", 0.7, 180,
            std::vector<std::string>{"negative","outpost","base"});
    } else {
        throw std::invalid_argument("Unknown Algorithm.backend: " + backend);
    }
    planner_ptr = std::make_unique<Planner>();
    solve_ptr = std::make_unique<Slover>();
    last_time = std::chrono::steady_clock::now()-std::chrono::seconds(4);
    time_interval = 4.0; 
}
bool AutoArmor::AutoAim(Mat &img,const Data_Save &ds,Data_Get &dg){
    safety_suppressed_ = false;
    last_detection_ran_ = false;
    last_prediction_only_ = false;
    last_prediction_age_s_ = 0.0;
    last_stage_profile_ = StageProfile{};
    dg.Vision2Control();
    const bool mode_changed = ds.armor_or_buff != last_mode_;
    if(mode_changed){
        if (vision_backend_ == "legacy") {
            if(ds.armor_or_buff == 3) find_ptr = std::make_unique<ArmorDetector>(
                "../model/outpost.onnx", "../model/label.txt", 0.7, 100,
                std::vector<std::string>{"negative","base"});
            else find_ptr = std::make_unique<ArmorDetector>(
                "../model/mlp.onnx", "../model/label.txt", 0.7, 180,
                std::vector<std::string>{"negative","outpost","base"});
        } else if (vision_backend_ == "peer") {
            find_ptr->ResetState();
        }
        // A mode switch changes the detector/model semantics.  Never carry an
        // armor EKF into the new mode, and force a fresh full detection.
        aim_ptr.reset();
        tracking_frame_phase_ = 0;
        recent_yaw_deltas_.clear();
        has_last_tracking_yaw_ = false;
        last_motion_direction_ = 0;
        lost_search_active_ = false;
        model_mismatch_streak_ = 0;
        prediction_blocked_ = false;
        last_mode_ = ds.armor_or_buff;
    }

    const bool locked = aim_ptr && aim_ptr->m_model_observer &&
        !aim_ptr->m_model_observer->is_lost;
    last_stage_profile_.aim_locked = locked;
    last_stage_profile_.observer_present =
        aim_ptr && static_cast<bool>(aim_ptr->m_model_observer);
    last_stage_profile_.observer_lost =
        !last_stage_profile_.observer_present ||
        aim_ptr->m_model_observer->is_lost;
    // A locked target is reclassified only on the first two frames of each
    // six-frame cycle.  The remaining four frames use the existing EKF
    // prediction, unless the observer drops lock and forces an immediate
    // detection attempt.
    const int frame_phase = tracking_frame_phase_;
    const bool detection_due = !locked ||
        frame_phase < redetect_active_frames_;

    Armors armors_;
    std::shared_ptr<KinematicModel> model;
    bool prediction_only = false;
    bool fresh_observation_accepted = false;
    if(detection_due){
        last_detection_ran_ = true;

        const auto detector_begin = std::chrono::steady_clock::now();
        auto armors = find_ptr->Detect(img, ds.color, static_cast<int>(ds.armor_or_buff));
        const auto detector_end = std::chrono::steady_clock::now();
        const auto detector_profile = find_ptr->GetLastProfile();
        last_stage_profile_.detector_total_ms =
            std::chrono::duration<double, std::milli>(
                detector_end - detector_begin).count();
        last_stage_profile_.find_light_ms = detector_profile.find_light_ms;
        last_stage_profile_.find_armor_ms = detector_profile.find_armor_ms;
        last_stage_profile_.extract_numbers_ms =
            detector_profile.extract_numbers_ms;
        last_stage_profile_.classify_ms = detector_profile.classify_ms;
        last_stage_profile_.detector_visualize_ms =
            detector_profile.visualize_ms;
        if(!armors.empty()){
            const auto solve_begin = std::chrono::steady_clock::now();
            armors_ = ChooseProcess(armors,ds);
            last_stage_profile_.solve_pnp_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - solve_begin).count();
            if(!armors_.empty()){
                if(show)ShowArmors(armors_,img);
                const auto ekf_begin = std::chrono::steady_clock::now();
                model = aim_ptr->Estimate(
                    armors_, time_interval, show_motion_state);
                last_stage_profile_.ekf_ms =
                    std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - ekf_begin).count();
                fresh_observation_accepted = model && aim_ptr &&
                    aim_ptr->m_model_observer &&
                    !aim_ptr->m_model_observer->is_lost;
            }
        }
    }

    // Between full detections, continue the already locked EKF state instead
    // of repeating light-bar/number/DNN/PnP work on every camera frame.
    if(!model && !prediction_blocked_ && aim_ptr && aim_ptr->m_model_observer &&
       !aim_ptr->m_model_observer->is_lost){
        const double prediction_age = std::max(0.0,
            std::chrono::duration<double>(ds.timestamp - last_time).count());
        last_prediction_age_s_ = prediction_age;
        if(prediction_age <= max_prediction_hold_s_){
            time_interval = prediction_age;
            const auto ekf_begin = std::chrono::steady_clock::now();
            model = aim_ptr->Predict(prediction_age);
            last_stage_profile_.ekf_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - ekf_begin).count();
            prediction_only = static_cast<bool>(model);
            last_prediction_only_ = prediction_only;
        }
    }

    last_stage_profile_.observer_present =
        aim_ptr && static_cast<bool>(aim_ptr->m_model_observer);
    last_stage_profile_.observer_lost =
        !last_stage_profile_.observer_present ||
        aim_ptr->m_model_observer->is_lost;
    last_stage_profile_.aim_locked =
        last_stage_profile_.observer_present &&
        !last_stage_profile_.observer_lost;

    const bool locked_after_frame = last_stage_profile_.aim_locked;
    if (locked_after_frame) {
        // A failed active detection must not consume the four prediction
        // frames.  Retry on the next frame until a real observation is
        // accepted; only then advance the six-frame phase.
        if (detection_due && !fresh_observation_accepted) {
            tracking_frame_phase_ = 0;
        } else {
            tracking_frame_phase_ =
                (tracking_frame_phase_ + 1) % redetect_cycle_frames_;
        }
    } else {
        tracking_frame_phase_ = 0;
    }
    // Record the phase used to make this frame's decision, not the phase
    // already advanced for the next frame.
    last_stage_profile_.tracking_frame_phase = frame_phase;

    const auto handle_lost_frame = [&]() {
        tracking_frame_phase_ = 0;
        last_stage_profile_.tracking_frame_phase = 0;
        model_mismatch_streak_ = 0;
        if (BeginLostSearch(ds) && SendLostSearch(ds, dg)) {
            safety_suppressed_ = true;
            last_stage_profile_.safety_suppressed = true;
            last_stage_profile_.lost_search_active = true;
            last_stage_profile_.lost_search_direction = lost_search_direction_;
            last_stage_profile_.lost_search_yaw_deg = tools::R2D(lost_search_yaw_);
            if(show){
                cv::putText(
                    img,
                    cv::format("LOST SEARCH yaw:%+.1f deg dir:%+d",
                               last_stage_profile_.lost_search_yaw_deg,
                               lost_search_direction_),
                    cv::Point(20, 125), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                    cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
            }
            return;
        }
        lost_search_active_ = false;
        safety_suppressed_ = true;
        last_stage_profile_.safety_suppressed = true;
        if(show){
            cv::putText(
                img, "COMMAND SUPPRESSED: NO VALID MODEL",
                cv::Point(20, 125), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
        }
    };
    if(!model){
        // A prediction timeout no longer freezes the command: if recent
        // motion is available, handle_lost_frame emits a bounded reverse
        // search command with found=2 and fire=0.
        handle_lost_frame();
        return false;
    }
    last_stage_profile_.model_available = true;
    if(!aim_ptr->m_model_observer ||
       aim_ptr->m_model_observer->is_lost){
        handle_lost_frame();
        return false;
    }

    if(show && prediction_only){
        cv::putText(
            img,
            cv::format("TRACK PREDICT age:%.0fms / %.0fms",
                       last_prediction_age_s_ * 1000.0,
                       max_prediction_hold_s_ * 1000.0),
            cv::Point(20, 95), cv::FONT_HERSHEY_SIMPLEX, 0.60,
            cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    }

    Gimbal_Angle gimbal_angle{};
    const auto planner_begin = std::chrono::steady_clock::now();
    try{
        gimbal_angle = planner_ptr->TrajectoryPlanning(model);
    }catch(const std::exception &error){
        last_stage_profile_.planner_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - planner_begin).count();
        safety_suppressed_ = true;
        last_stage_profile_.safety_suppressed = true;
        tools::logger()->error(
            "Suppress aim command: planner rejected state: {}",
            error.what());
        if(show){
            cv::putText(
                img, "COMMAND SUPPRESSED: INVALID PLAN",
                cv::Point(20, 125), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
        }
        return false;
    }
    last_stage_profile_.planner_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - planner_begin).count();
    const auto &plan = planner_ptr->GetDebugInfo();
    last_stage_profile_.plan_valid = plan.valid;
    last_stage_profile_.selected_index = plan.selected_index;
    last_stage_profile_.preferred_index = plan.preferred_index;
    last_stage_profile_.legacy_nearest_index = plan.legacy_nearest_index;
    last_stage_profile_.selection_offset_m = plan.selection_offset_m;
    last_stage_profile_.target_yaw_deg = tools::R2D(gimbal_angle.target_yaw);
    last_stage_profile_.manage_yaw_deg = tools::R2D(gimbal_angle.manage_yaw);
    bool has_observation_debug = false;
    double observed_yaw = 0.0;
    double model_observation_error =
        std::numeric_limits<double>::infinity();
    const Armors current_model_armors = model->GetArmors(0.0);
    if(plan.valid && plan.selected_index >= 0 &&
       plan.selected_index < static_cast<int>(current_model_armors.size())){
        const Armor &selected_model = current_model_armors[
            static_cast<size_t>(plan.selected_index)];
        const auto observed = std::min_element(
            armors_.begin(), armors_.end(),
            [&](const Armor &lhs, const Armor &rhs) {
                return (lhs.abs_pose - selected_model.abs_pose)
                           .squaredNorm() <
                       (rhs.abs_pose - selected_model.abs_pose)
                           .squaredNorm();
            });
        if(observed != armors_.end()){
            observed_yaw = std::atan2(
                observed->abs_pose.y(), observed->abs_pose.x());
            model_observation_error =
                (selected_model.abs_pose - observed->abs_pose).norm();
            has_observation_debug = std::isfinite(model_observation_error);
        }
    }
    last_stage_profile_.observed_yaw_deg = tools::R2D(observed_yaw);
    last_stage_profile_.model_observation_error_m =
        std::isfinite(model_observation_error) ? model_observation_error : 0.0;
    const bool model_consistent = prediction_only
        ? plan.valid && plan.selected_index >= 0 &&
          std::isfinite(last_prediction_age_s_) &&
          last_prediction_age_s_ <= max_prediction_hold_s_
        : has_observation_debug &&
          model_observation_error <= max_model_observation_error_m;
    const auto yaw_error_deg = [&](double desired_yaw) {
        return std::abs(tools::R2D(_std_radian(
            desired_yaw + tools::D2R(compensate_yaw) -
            ds.camera_yaw_angle)));
    };
    const bool fire_condition_met = model_consistent && plan.valid &&
        plan.ballistic_solvable &&
        yaw_error_deg(gimbal_angle.target_yaw) < 1.5 &&
        yaw_error_deg(gimbal_angle.manage_yaw) < 1.5 &&
        std::abs(tools::R2D(
            gimbal_angle.target_pitch - ds.camera_pitch_angle) +
            compensate_pitch) < 1.5;
    if(!prediction_only){
        prediction_blocked_ = !model_consistent;
    }
    if(show){
        if(plan.valid){
            cv::putText(
                img,
                cv::format(
                    "PLAN matched:%s plate:%d legacy:%d offset:%.3fm",
                    plan.used_matched_armor ? "YES" : "NO",
                    plan.selected_index, plan.legacy_nearest_index,
                    plan.selection_offset_m),
                cv::Point(20, 125), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
            cv::putText(
                img,
                cv::format(
                    "camera:%.2f target:%.2f manage:%.2f deg",
                    tools::R2D(ds.camera_yaw_angle),
                    tools::R2D(gimbal_angle.target_yaw),
                    tools::R2D(gimbal_angle.manage_yaw)),
                cv::Point(20, 155), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
            cv::putText(
                img,
                enable_fire ? "TX FIRE: ENABLED"
                            : "TX FIRE: DISABLED",
                cv::Point(20, 185), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                enable_fire ? cv::Scalar(0, 0, 255)
                            : cv::Scalar(0, 255, 0),
                2, cv::LINE_AA);
            if(has_observation_debug){
                cv::putText(
                    img,
                    cv::format(
                        "observed:%.2f obs-camera:%+.2f plan-obs:%+.2f modelerr:%.3fm",
                        tools::R2D(observed_yaw),
                        tools::R2D(_std_radian(
                            observed_yaw - ds.camera_yaw_angle)),
                        tools::R2D(_std_radian(
                            gimbal_angle.manage_yaw - observed_yaw)),
                        model_observation_error),
                    cv::Point(20, 215), cv::FONT_HERSHEY_SIMPLEX, 0.60,
                    cv::Scalar(255, 210, 80), 2, cv::LINE_AA);
            }
            if(!model_consistent){
                cv::putText(
                    img,
                    "COMMAND SUPPRESSED: MODEL/OBSERVATION MISMATCH",
                    cv::Point(20, 245), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                    cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
            }
        }
        const bool simulated_fire_field =
            fire_simulation && fire_condition_met;
        cv::putText(
            img,
            cv::format("FIRE SIM:%s field:%d tx_fire:%d",
                       simulated_fire_field ? "READY" : "WAIT",
                       simulated_fire_field ? 1 : 0,
                       (enable_fire && fire_condition_met) ? 1 : 0),
            cv::Point(20, 275), cv::FONT_HERSHEY_SIMPLEX, 0.65,
            simulated_fire_field ? cv::Scalar(0, 165, 255)
                                 : cv::Scalar(0, 255, 0),
            2, cv::LINE_AA);
    }
    if(!model_consistent){
        // A fresh observation that disagrees with the model is not an
        // immediate confirmed target loss.  During an already active search,
        // keep the bounded search alive for a couple of detection frames so
        // one bad armor association cannot turn LostSearch into Lost.
        if(!prediction_only && has_observation_debug){
            ++model_mismatch_streak_;
        }else{
            model_mismatch_streak_ = 0;
        }
        const bool continue_search =
            lost_search_active_ &&
            model_mismatch_streak_ <= model_mismatch_grace_frames_ &&
            SendLostSearch(ds, dg);
        if(continue_search){
            safety_suppressed_ = true;
            last_stage_profile_.safety_suppressed = true;
            last_stage_profile_.lost_search_active = true;
            last_stage_profile_.lost_search_direction =
                lost_search_direction_;
            last_stage_profile_.lost_search_yaw_deg =
                tools::R2D(lost_search_yaw_);
            if(show){
                cv::putText(
                    img,
                    cv::format("MISMATCH grace:%d/%d; continue search",
                               model_mismatch_streak_,
                               model_mismatch_grace_frames_),
                    cv::Point(20, 305), cv::FONT_HERSHEY_SIMPLEX, 0.60,
                    cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
            }
            return false;
        }
        lost_search_active_ = false;
        safety_suppressed_ = true;
        last_stage_profile_.safety_suppressed = true;
        static time_point last_warning{};
        if(last_warning.time_since_epoch().count() == 0 ||
           std::chrono::duration<double>(
               ds.timestamp - last_warning).count() >= 1.0){
            tools::logger()->warn(
                "Suppress aim command: model-observation error {:.3f} m exceeds {:.3f} m",
                model_observation_error,
                max_model_observation_error_m);
            last_warning = ds.timestamp;
        }
        return false;
    }
    model_mismatch_streak_ = 0;
    const bool reacquired_after_search = lost_search_active_;
    lost_search_active_ = false;
    if(reacquired_after_search){
        // Do not treat the bounded recovery sweep itself as target motion.
        // Start a fresh direction history from the first reacquired frame.
        recent_yaw_deltas_.clear();
        has_last_tracking_yaw_ = false;
        last_motion_direction_ = 0;
    }
    UpdateTrackingMotion(gimbal_angle.target_yaw, ds.timestamp);
    last_stage_profile_.tracking_frame_phase = frame_phase;
    Transmit(gimbal_angle,ds,dg);
    return true;
}

void AutoArmor::UpdateTrackingMotion(
    double target_yaw, const time_point &timestamp)
{
    if(!std::isfinite(target_yaw)) return;

    const double wrapped_yaw = WrapYaw(target_yaw);
    if(has_last_tracking_yaw_){
        const double delta = WrapYaw(wrapped_yaw - last_tracking_yaw_);
        const bool timestamp_ok = !ValidTimestamp(last_tracking_timestamp_) ||
            !ValidTimestamp(timestamp) || timestamp >= last_tracking_timestamp_;
        if(timestamp_ok && std::abs(delta) >= tools::D2R(0.05)){
            recent_yaw_deltas_.push_back(delta);
            while(recent_yaw_deltas_.size() > 6) recent_yaw_deltas_.pop_front();
            if(std::abs(delta) >= tools::D2R(0.10)){
                last_motion_direction_ = delta > 0.0 ? 1 : -1;
            }
        }
    }
    last_tracking_yaw_ = wrapped_yaw;
    if(ValidTimestamp(timestamp)) last_tracking_timestamp_ = timestamp;
    has_last_tracking_yaw_ = true;
}

int AutoArmor::DetermineLostSearchDirection() const
{
    double accumulated_delta = 0.0;
    for(const double delta : recent_yaw_deltas_) accumulated_delta += delta;

    int motion_direction = 0;
    if(std::abs(accumulated_delta) >= tools::D2R(0.20)){
        motion_direction = accumulated_delta > 0.0 ? 1 : -1;
    }else{
        motion_direction = last_motion_direction_;
    }

    // A stationary target has no measurable sign.  Use a deterministic left
    // fallback so the search still moves, while all moving-target cases use
    // the reverse of the measured last motion.
    if(motion_direction == 0) motion_direction = 1;
    return -motion_direction;
}

bool AutoArmor::BeginLostSearch(const Data_Save &ds)
{
    if(lost_search_active_) return true;
    if(!has_last_tracking_yaw_) return false;

    lost_search_direction_ = DetermineLostSearchDirection();
    lost_search_origin_yaw_ = last_tracking_yaw_;
    lost_search_yaw_ = lost_search_origin_yaw_;
    lost_search_start_time_ = ValidTimestamp(ds.timestamp)
        ? ds.timestamp : last_tracking_timestamp_;
    lost_search_active_ = true;
    return true;
}

bool AutoArmor::SendLostSearch(const Data_Save &ds, Data_Get &dg)
{
    if(!lost_search_active_ || lost_search_direction_ == 0) return false;

    double elapsed_s = 0.0;
    if(ValidTimestamp(ds.timestamp) && ValidTimestamp(lost_search_start_time_)){
        elapsed_s = std::chrono::duration<double>(
            ds.timestamp - lost_search_start_time_).count();
        if(!std::isfinite(elapsed_s) || elapsed_s < 0.0) elapsed_s = 0.0;
    }
    const double offset_deg = std::min(
        lost_search_span_deg_, lost_search_speed_deg_s_ * elapsed_s);
    lost_search_yaw_ = WrapYaw(
        lost_search_origin_yaw_ +
        lost_search_direction_ * tools::D2R(offset_deg));

    const int32_t yaw = static_cast<int32_t>(std::lround(
        (tools::R2D(lost_search_yaw_) + compensate_yaw) * 1e4));
    // Search only in yaw.  Adding the normal pitch compensation to the
    // measured pitch on every search frame creates a positive feedback loop:
    // each new command asks for another +compensate_pitch above the angle just
    // reached by the gimbal.  Valid model tracking still applies the normal
    // compensation in Transmit().
    const int32_t pitch = static_cast<int32_t>(std::lround(
        tools::R2D(ds.camera_pitch_angle) * 1e4));
    // found=2 is the established non-fire search indication used by the
    // existing protocol.  No electrical-control code or fire flag changes.
    dg.Vision2Control(yaw, pitch, 0, 2, 0);
    return true;
}

void AutoArmor::Transmit(const Gimbal_Angle &gimbal_angle,const Data_Save &ds,Data_Get &dg){
    int32_t yaw = (tools::R2D(gimbal_angle.manage_yaw) + compensate_yaw) * 1e4;
    int32_t pitch = (tools::R2D(gimbal_angle.target_pitch) + compensate_pitch) * 1e4;
    const auto yaw_error_deg = [&](double desired_yaw) {
        return std::abs(tools::R2D(_std_radian(
            desired_yaw + tools::D2R(compensate_yaw) -
            ds.camera_yaw_angle)));
    };
    const bool target_yaw_aligned =
        yaw_error_deg(gimbal_angle.target_yaw) < 1.5;
    const bool command_yaw_aligned =
        yaw_error_deg(gimbal_angle.manage_yaw) < 1.5;
    bool pitch_delta = std::abs(
        tools::R2D(gimbal_angle.target_pitch - ds.camera_pitch_angle) +
        compensate_pitch) < 1.5;
    const auto &plan = planner_ptr->GetDebugInfo();
    bool fire_delta = enable_fire && plan.valid && plan.ballistic_solvable &&
        target_yaw_aligned && command_yaw_aligned && pitch_delta;
    dg.Vision2Control(yaw,pitch,m_aim_id,1,fire_delta);
    
}

// 处理倒影
void SortArmors(Armors& armors) {
    std::sort(armors.begin(), armors.end(),
        [](const Armor& a, const Armor& b) {
            return a.center.y < b.center.y;
        });
}

// 从多个装甲板中按照ID选择进整车观测的装甲板
Armors AutoArmor::ChooseProcess(Armors &armors,const Data_Save &ds){

    Armors armors_;
    SortArmors(armors);
    time_interval = std::chrono::duration<double>(
        ds.timestamp - last_time).count();
    solve_ptr->UpdateStatus(ds);

    if(time_interval>0.5|| !aim_ptr){
        for(auto armor : armors){
            if(!solve_ptr->Solve(armor)) continue;
            if(armor.gim_pose.allFinite() && armor.gim_pose.norm()<12){
                armors_.push_back(armor); 
                aim_ptr = std::make_unique<Aim>(armor);
                last_time = ds.timestamp;
                // The new EKF already represents this observation.  Do not
                // immediately predict it by the whole target-loss interval.
                time_interval = 0.0;
                break;
            }
        }
    }else{
        if(!aim_ptr)return armors_;

        // 使用上一帧后验状态外推到当前时刻。所有当前检测共用这份快照，
        // 避免同一帧内多块装甲板依次覆盖yaw连续性参考。
        Armors reference_armors;
        if(aim_ptr->m_model_observer && !aim_ptr->m_model_observer->is_lost){
            auto reference_model = aim_ptr->createModel(aim_ptr->target_state);
            reference_armors = reference_model->GetArmors(time_interval);
        }

        for(auto armor : armors){
            if(armor.number == aim_ptr->aim_id){
                if(!solve_ptr->Solve(armor, reference_armors)) continue;
                if(armor.gim_pose.allFinite() && armor.gim_pose.norm()<12){
                    armors_.push_back(armor);
                    last_time = ds.timestamp;
                }
            }
            if(armors_.size() >= 2){
                break;
            }
        }
    }
    if(!armors_.empty()) m_aim_id = FoundID(aim_ptr->aim_id);
    return armors_;
}

int AutoArmor::FoundID(string x) {
    if (x == "outpost") {
        return 6;
    } else if (x == "guard") {
        return 7;
    } else if (x == "base") {
        return 8;
    } else if (x == "sentry") {
        return 7;
    } else {
        return std::stoi(x);
    }
}

YAML::Node AutoArmor::readYAML(const std::string& filename){
    try {
        YAML::Node config = YAML::LoadFile(filename);
        compensate_pitch = config["Transmit"]["compensate_pitch"].as<double>();
        compensate_yaw = config["Transmit"]["compensate_yaw"].as<double>();
        const YAML::Node enable_fire_node =
            config["Transmit"]["enable_fire"];
        enable_fire = enable_fire_node
            ? enable_fire_node.as<bool>() : false;
        const YAML::Node fire_simulation_node =
            config["Transmit"]["fire_simulation"];
        fire_simulation = fire_simulation_node
            ? fire_simulation_node.as<bool>() : true;
        const YAML::Node max_model_error_node =
            config["Planer"]["max_model_observation_error_m"];
        max_model_observation_error_m = max_model_error_node
            ? max_model_error_node.as<double>() : 0.15;
        if(!std::isfinite(max_model_observation_error_m) ||
           max_model_observation_error_m <= 0.0){
            throw std::runtime_error(
                "Planer.max_model_observation_error_m must be positive");
        }
        const YAML::Node track_node = config["Track"];
        const YAML::Node cycle_frames_node =
            track_node ? track_node["redetect_cycle_frames"] : YAML::Node{};
        const YAML::Node active_frames_node =
            track_node ? track_node["redetect_active_frames"] : YAML::Node{};
        redetect_cycle_frames_ = cycle_frames_node
            ? cycle_frames_node.as<int>() : 6;
        redetect_active_frames_ = active_frames_node
            ? active_frames_node.as<int>() : 2;
        const YAML::Node prediction_hold_node =
            track_node ? track_node["max_prediction_hold_s"] : YAML::Node{};
        max_prediction_hold_s_ = prediction_hold_node
            ? prediction_hold_node.as<double>() : 0.50;
        const YAML::Node mismatch_grace_node =
            track_node ? track_node["model_mismatch_grace_frames"]
                       : YAML::Node{};
        model_mismatch_grace_frames_ = mismatch_grace_node
            ? mismatch_grace_node.as<int>() : 2;
        const YAML::Node search_span_node =
            track_node ? track_node["lost_search_span_deg"] : YAML::Node{};
        const YAML::Node search_speed_node =
            track_node ? track_node["lost_search_speed_deg_s"] : YAML::Node{};
        lost_search_span_deg_ = search_span_node
            ? search_span_node.as<double>() : 10.0;
        lost_search_speed_deg_s_ = search_speed_node
            ? search_speed_node.as<double>() : 10.0;
        if(redetect_cycle_frames_ < 1 ||
           redetect_active_frames_ < 1 ||
           redetect_active_frames_ > redetect_cycle_frames_){
            throw std::runtime_error(
                "Track redetect frame counts must satisfy 1 <= active <= cycle");
        }
        if(!std::isfinite(max_prediction_hold_s_) ||
           max_prediction_hold_s_ <= 0.0){
            throw std::runtime_error(
                "Track.max_prediction_hold_s must be finite and positive");
        }
        if(model_mismatch_grace_frames_ < 0 ||
           model_mismatch_grace_frames_ > 10){
            throw std::runtime_error(
                "Track.model_mismatch_grace_frames must be between 0 and 10");
        }
        if(!std::isfinite(lost_search_span_deg_) ||
           lost_search_span_deg_ <= 0.0 ||
           !std::isfinite(lost_search_speed_deg_s_) ||
           lost_search_speed_deg_s_ <= 0.0){
            throw std::runtime_error(
                "Track lost-search span and speed must be finite and positive");
        }
        show = config["Camera"]["show"].as<int>();
        const YAML::Node motion_state_node = config["Camera"][
            "show_motion_state"];
        show_motion_state = motion_state_node
            ? motion_state_node.as<int>() != 0
            : false;
    } catch (const YAML::Exception& e) {
        throw std::runtime_error("YAML Error: " + std::string(e.what()) + "AutoArmor");
    }
    return YAML::LoadFile(filename);
}

void AutoArmor::ShowArmors(const Armors &armors,Mat &img){
    for(auto &armor :armors){
        if(armor.points.size() >= 4){
            for(int i=0;i<4;i++){
                cv::line(img, armor.points[i], armor.points[(i+1)%4], cv::Scalar(125, 0, 125), 2);
                cv::putText(img, std::to_string(i), cv::Point(armor.points[i].x + 5, armor.points[i].y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2);
            }
            if(armor.re_points.size() >= 4){
                for(int i=0;i<4;i++){
                    cv::line(img, armor.re_points[i],armor.re_points[(i+1)%4],cv::Scalar(0, 255, 0), 2);
                    cv::putText(img, std::to_string(i), cv::Point(armor.re_points[i].x + 5, armor.re_points[i].y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 2);
                }
            }
            cv::putText(img, cv::format("X:%.2f Y:%.2f Z:%.2f,Yaw:%.1f",
                armor.gim_pose.x(),
                armor.gim_pose.y(),
                armor.gim_pose.z(),
                tools::R2D(armor.yaw-armor.predict_yaw)),
                armor.points[1], cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
        }
    }

}
