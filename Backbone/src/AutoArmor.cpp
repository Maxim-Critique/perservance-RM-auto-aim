#include "AutoArmor.h"
#include <algorithm>
#include <cctype>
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

double WrappedLerp(double from, double to, double fraction)
{
    fraction = std::clamp(fraction, 0.0, 1.0);
    return WrapYaw(from + WrapYaw(to - from) * fraction);
}

bool ComputeHitPointOnPlate(
    double yaw,
    double pitch,
    const Eigen::Vector3d &plate_center,
    double plate_yaw,
    Eigen::Vector3d &hit_point)
{
    if(!std::isfinite(yaw) || !std::isfinite(pitch) ||
       !plate_center.allFinite() || !std::isfinite(plate_yaw)){
        return false;
    }
    const Eigen::Vector3d ray(
        std::cos(pitch) * std::cos(yaw),
        std::cos(pitch) * std::sin(yaw),
        std::sin(pitch));
    const Eigen::Vector3d normal(
        std::cos(plate_yaw), std::sin(plate_yaw), 0.0);
    const double denominator = normal.dot(ray);
    if(!std::isfinite(denominator) || std::abs(denominator) < 1e-6){
        return false;
    }
    const double distance = normal.dot(plate_center) / denominator;
    if(!std::isfinite(distance) || distance <= 0.0){
        return false;
    }
    hit_point = distance * ray;
    return hit_point.allFinite();
}

double DistanceToPlateRectangle(
    const Eigen::Vector3d &point,
    const Eigen::Vector3d &plate_center,
    double plate_yaw,
    double half_width,
    double half_height)
{
    const Eigen::Vector3d horizontal(
        -std::sin(plate_yaw), std::cos(plate_yaw), 0.0);
    const Eigen::Vector3d vertical(0.0, 0.0, 1.0);
    const Eigen::Vector3d delta = point - plate_center;
    const double horizontal_distance = std::max(
        std::abs(delta.dot(horizontal)) - half_width, 0.0);
    const double vertical_distance = std::max(
        std::abs(delta.dot(vertical)) - half_height, 0.0);
    return std::hypot(horizontal_distance, vertical_distance);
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
    fire_suppressed_by_model_ = false;
    last_stage_profile_ = StageProfile{};
    last_stage_profile_.control_profile = control_profile_;
    last_stage_profile_.command_yaw_rate_limit_deg_s =
        command_yaw_rate_limit_deg_s_;
    last_stage_profile_.command_pitch_rate_limit_deg_s =
        command_pitch_rate_limit_deg_s_;
    last_stage_profile_.lost_search_elapsed_s =
        LostSearchElapsedSeconds(ds.timestamp);
    last_stage_profile_.lost_search_reacquire_streak =
        lost_search_reacquire_streak_;
    last_stage_profile_.radial_distance_avg_3s_m =
        last_motion_summary_.radial_distance_avg_m;
    last_stage_profile_.tangent_speed_avg_3s_mps =
        last_motion_summary_.tangent_speed_avg_mps;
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
        ResetTrackingMotion();
        ResetPreviewPoint();
        has_last_command_ = false;
        has_last_valid_target_pitch_ = false;
        EndLostSearch();
        lost_search_exhausted_ = false;
        model_mismatch_streak_ = 0;
        prediction_blocked_ = false;
        last_mode_ = ds.armor_or_buff;
    }

    // Seed the command limiter from the measured gimbal pose after a mode
    // change or process restart. Without this seed, the first valid target
    // could be compared with zero and create a large startup step.
    if(!has_last_command_ && ValidTimestamp(ds.timestamp) &&
       std::isfinite(ds.camera_yaw_angle) &&
       std::isfinite(ds.camera_pitch_angle)){
        last_command_yaw_deg_ = tools::R2D(WrapYaw(ds.camera_yaw_angle));
        last_command_pitch_deg_ = tools::R2D(ds.camera_pitch_angle);
        last_command_timestamp_ = ds.timestamp;
        has_last_command_ = true;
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
        lost_search_reacquire_streak_ = 0;
        ResetPreviewPoint();
        if (BeginLostSearch(ds) && SendLostSearch(ds, dg)) {
            safety_suppressed_ = true;
            last_stage_profile_.safety_suppressed = true;
            last_stage_profile_.lost_search_active = true;
            last_stage_profile_.lost_search_direction = lost_search_direction_;
            last_stage_profile_.lost_search_yaw_deg = tools::R2D(lost_search_yaw_);
            last_stage_profile_.lost_search_elapsed_s =
                LostSearchElapsedSeconds(ds.timestamp);
            last_stage_profile_.lost_search_reacquire_streak =
                lost_search_reacquire_streak_;
            last_stage_profile_.control_profile = control_profile_;
            last_stage_profile_.radial_distance_avg_3s_m =
                lost_search_radial_distance_m_;
            last_stage_profile_.tangent_speed_avg_3s_mps =
                lost_search_tangent_speed_mps_;
            last_stage_profile_.lost_search_omega_deg_s =
                tools::R2D(lost_search_last_omega_rad_s_);
            last_stage_profile_.command_yaw_rate_limit_deg_s =
                command_yaw_rate_limit_deg_s_;
            last_stage_profile_.command_pitch_rate_limit_deg_s =
                command_pitch_rate_limit_deg_s_;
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
        EndLostSearch();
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
        // search command with found=1 and fire=0.  H7 reserves found=2 for
        // auxiliary/omni steering, which applies an extra waist-angle term;
        // the main-camera recovery command must stay on the direct front
        // auto-aim path.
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
    last_stage_profile_.target_pitch_deg =
        tools::R2D(gimbal_angle.target_pitch);
    last_stage_profile_.manage_yaw_deg = tools::R2D(gimbal_angle.manage_yaw);
    bool has_observation_debug = false;
    double observed_yaw = 0.0;
    double model_observation_error =
        std::numeric_limits<double>::infinity();
    Eigen::Vector3d observed_pose = Eigen::Vector3d::Constant(
        std::numeric_limits<double>::quiet_NaN());
    Eigen::Vector3d selected_model_pose = Eigen::Vector3d::Constant(
        std::numeric_limits<double>::quiet_NaN());
    const Armors current_model_armors = model->GetArmors(0.0);
    if(plan.valid && plan.selected_index >= 0 &&
       plan.selected_index < static_cast<int>(current_model_armors.size())){
        const Armor &selected_model = current_model_armors[
            static_cast<size_t>(plan.selected_index)];
        selected_model_pose = selected_model.abs_pose;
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
            observed_pose = observed->abs_pose;
            if(observed->type == ArmorType::LARGE){
                last_plate_half_width_m_ = 0.115;
            }else if(observed->type == ArmorType::SMALL){
                last_plate_half_width_m_ = 0.065;
            }
            model_observation_error =
                (selected_model.abs_pose - observed->abs_pose).norm();
            has_observation_debug = std::isfinite(model_observation_error);
        }
    }
    last_stage_profile_.observed_yaw_deg = tools::R2D(observed_yaw);
    last_stage_profile_.model_observation_error_m =
        std::isfinite(model_observation_error) ? model_observation_error : 0.0;
    const bool prediction_geometry_valid = plan.valid &&
        plan.selected_index >= 0 &&
        std::isfinite(last_prediction_age_s_) &&
        last_prediction_age_s_ <= max_prediction_hold_s_;
    // Keep the command path alive for a finite, real observation even when
    // the EKF/model position differs by the small amount expected during
    // rapid pitch motion.  A much wider command gate still rejects a gross
    // association error; the tighter configured gate remains fire-only.
    const bool model_consistent = prediction_only
        ? prediction_geometry_valid
        : has_observation_debug &&
          model_observation_error <= max_command_model_observation_error_m;
    const bool fire_model_consistent = prediction_only
        ? prediction_geometry_valid
        : has_observation_debug &&
          model_observation_error <= max_model_observation_error_m;
    // When the EKF model is stale but the current PnP observation is still
    // close enough to be accepted for tracking, replace only the vertical
    // geometry with the observed plate.  The planner's ballistic correction
    // is retained, while a stale model can no longer command a pitch tens of
    // degrees away from the plate and make the robot appear yaw-only.
    bool direct_pitch_fallback = false;
    if(!prediction_only && has_observation_debug &&
       model_observation_error > max_model_observation_error_m &&
       model_observation_error <= max_command_model_observation_error_m &&
       observed_pose.allFinite() && selected_model_pose.allFinite()){
        const double observed_range = std::hypot(
            observed_pose.x(), observed_pose.y());
        const double model_range = std::hypot(
            selected_model_pose.x(), selected_model_pose.y());
        if(observed_range > 1e-4 && model_range > 1e-4){
            const double model_geometric_pitch = std::atan2(
                selected_model_pose.z(), model_range);
            const double observed_geometric_pitch = std::atan2(
                observed_pose.z(), observed_range);
            const double ballistic_pitch_offset =
                gimbal_angle.target_pitch - model_geometric_pitch;
            const double direct_target_pitch =
                observed_geometric_pitch + ballistic_pitch_offset;
            if(std::isfinite(direct_target_pitch) &&
               std::abs(direct_target_pitch) < tools::D2R(89.0)){
                gimbal_angle.target_pitch = direct_target_pitch;
                last_stage_profile_.target_pitch_deg =
                    tools::R2D(direct_target_pitch);
                direct_pitch_fallback = true;
            }
        }
    }
    // Keep motion/lost-search statistics tied to the planner's raw target
    // bearing.  The preview policy may intentionally hold the applied aim
    // point for several frames; feeding that held bearing back into the
    // motion history would falsely make a moving target look stationary.
    const double motion_target_yaw = gimbal_angle.target_yaw;
    const bool preview_geometry_valid = ApplyPreviewPointPolicy(
        gimbal_angle, plan, ds);
    // Stage fields describe the command after the preview-point policy, not
    // the pre-hold planner proposal.  This makes the camera profile useful
    // for checking whether a stable aim was intentionally held.
    last_stage_profile_.target_yaw_deg = tools::R2D(gimbal_angle.target_yaw);
    last_stage_profile_.target_pitch_deg =
        tools::R2D(gimbal_angle.target_pitch);
    last_stage_profile_.manage_yaw_deg = tools::R2D(gimbal_angle.manage_yaw);
    fire_suppressed_by_model_ = !fire_model_consistent;
    const auto yaw_error_deg = [&](double desired_yaw) {
        return std::abs(tools::R2D(_std_radian(
            desired_yaw + tools::D2R(compensate_yaw) -
            ds.camera_yaw_angle)));
    };
    const bool fire_condition_met = fire_model_consistent && plan.valid &&
        plan.ballistic_solvable &&
        preview_geometry_valid &&
        last_stage_profile_.aim_tolerance_pass &&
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
                    "COMMAND SUPPRESSED: GROSS MODEL/OBSERVATION MISMATCH",
                    cv::Point(20, 245), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                    cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
            }
            if(direct_pitch_fallback){
                cv::putText(
                    img, "PITCH FROM FRESH PNP OBSERVATION",
                    cv::Point(20, 335), cv::FONT_HERSHEY_SIMPLEX, 0.60,
                    cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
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
        // immediate confirmed target loss. During an already active search,
        // the host-owned lease keeps commanding the bounded recovery path so
        // a bad armor association cannot turn LostSearch into an electrical
        // control hold.
        if(!prediction_only && has_observation_debug){
            ++model_mismatch_streak_;
        }else{
            model_mismatch_streak_ = 0;
        }
        lost_search_reacquire_streak_ = 0;
        // Once the vision-owned search lease has started, a bad association
        // must not hand control back to the electrical-control hold state.
        // Continue the bounded search until its time lease expires; the grace
        // counter remains telemetry for diagnosing the detector/model.
        const bool continue_search =
            lost_search_active_ && SendLostSearch(ds, dg);
        if(continue_search){
            safety_suppressed_ = true;
            last_stage_profile_.safety_suppressed = true;
            last_stage_profile_.lost_search_active = true;
            last_stage_profile_.lost_search_direction =
                lost_search_direction_;
            last_stage_profile_.lost_search_yaw_deg =
                tools::R2D(lost_search_yaw_);
            last_stage_profile_.lost_search_elapsed_s =
                LostSearchElapsedSeconds(ds.timestamp);
            last_stage_profile_.lost_search_reacquire_streak =
                lost_search_reacquire_streak_;
            last_stage_profile_.control_profile = control_profile_;
            last_stage_profile_.radial_distance_avg_3s_m =
                lost_search_radial_distance_m_;
            last_stage_profile_.tangent_speed_avg_3s_mps =
                lost_search_tangent_speed_mps_;
            last_stage_profile_.lost_search_omega_deg_s =
                tools::R2D(lost_search_last_omega_rad_s_);
            last_stage_profile_.command_yaw_rate_limit_deg_s =
                command_yaw_rate_limit_deg_s_;
            last_stage_profile_.command_pitch_rate_limit_deg_s =
                command_pitch_rate_limit_deg_s_;
            if(show){
                cv::putText(
                    img,
                    cv::format("MISMATCH:%d/%d; vision lease",
                               model_mismatch_streak_,
                               model_mismatch_grace_frames_),
                    cv::Point(20, 305), cv::FONT_HERSHEY_SIMPLEX, 0.60,
                    cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
            }
            return false;
        }
        ResetPreviewPoint();
        EndLostSearch();
        safety_suppressed_ = true;
        last_stage_profile_.safety_suppressed = true;
        static time_point last_warning{};
        if(last_warning.time_since_epoch().count() == 0 ||
           std::chrono::duration<double>(
               ds.timestamp - last_warning).count() >= 1.0){
            tools::logger()->warn(
                "Suppress aim command: model-observation error {:.3f} m exceeds command gate {:.3f} m",
                model_observation_error,
                max_command_model_observation_error_m);
            last_warning = ds.timestamp;
        }
        return false;
    }
    model_mismatch_streak_ = 0;
    const bool reacquired_after_search = lost_search_active_;
    if(reacquired_after_search){
        ++lost_search_reacquire_streak_;
        // Require several consecutive model-consistent frames before leaving
        // the search state. A single accidental association must not end the
        // vision-owned recovery command.
        if(lost_search_reacquire_streak_ <
           lost_search_reacquire_confirm_frames_){
            if(SendLostSearch(ds, dg)){
                safety_suppressed_ = true;
                last_stage_profile_.safety_suppressed = true;
                last_stage_profile_.lost_search_active = true;
                last_stage_profile_.lost_search_direction =
                    lost_search_direction_;
                last_stage_profile_.lost_search_yaw_deg =
                    tools::R2D(lost_search_yaw_);
                last_stage_profile_.lost_search_elapsed_s =
                    LostSearchElapsedSeconds(ds.timestamp);
                last_stage_profile_.lost_search_reacquire_streak =
                    lost_search_reacquire_streak_;
                last_stage_profile_.control_profile = control_profile_;
                last_stage_profile_.radial_distance_avg_3s_m =
                    lost_search_radial_distance_m_;
                last_stage_profile_.tangent_speed_avg_3s_mps =
                    lost_search_tangent_speed_mps_;
                last_stage_profile_.lost_search_omega_deg_s =
                    tools::R2D(lost_search_last_omega_rad_s_);
                last_stage_profile_.command_yaw_rate_limit_deg_s =
                    command_yaw_rate_limit_deg_s_;
                last_stage_profile_.command_pitch_rate_limit_deg_s =
                    command_pitch_rate_limit_deg_s_;
                return false;
            }
        }
    }
    EndLostSearch();
    if(reacquired_after_search){
        // Do not treat the bounded recovery sweep itself as target motion.
        // Start a fresh direction history from the first reacquired frame.
        ResetTrackingMotion();
        // Rebase the host-side slew state on filtered feedback before the
        // first normal tracking command. This prevents a stale search angle
        // from being replayed during reacquisition.
        ResetCommandSlewToFeedback(ds);
    }
    lost_search_exhausted_ = false;
    UpdateTrackingMotion(
        model, plan.selected_index, motion_target_yaw, ds.timestamp);
    last_stage_profile_.radial_distance_m =
        last_motion_summary_.radial_distance_m;
    last_stage_profile_.radial_distance_avg_3s_m =
        last_motion_summary_.radial_distance_avg_m;
    last_stage_profile_.tangent_speed_mps =
        last_motion_summary_.tangent_speed_mps;
    last_stage_profile_.tangent_speed_avg_3s_mps =
        last_motion_summary_.tangent_speed_avg_mps;
    last_stage_profile_.control_profile = control_profile_;
    last_stage_profile_.command_yaw_rate_limit_deg_s =
        command_yaw_rate_limit_deg_s_;
    last_stage_profile_.command_pitch_rate_limit_deg_s =
        command_pitch_rate_limit_deg_s_;
    last_stage_profile_.tracking_frame_phase = frame_phase;
    const double target_pitch_command_deg =
        tools::R2D(gimbal_angle.target_pitch) + compensate_pitch;
    if(std::isfinite(target_pitch_command_deg)){
        last_valid_target_pitch_deg_ = target_pitch_command_deg;
        has_last_valid_target_pitch_ = true;
    }
    Transmit(gimbal_angle,ds,dg);
    return true;
}

void AutoArmor::UpdateTrackingMotion(
    const std::shared_ptr<KinematicModel> &model,
    int selected_index,
    double target_yaw,
    const time_point &timestamp)
{
    if(!model || !std::isfinite(target_yaw)) return;

    const Armors armors = model->GetArmors(0.0);
    if(armors.empty()) return;
    int index = selected_index;
    if(index < 0 || index >= static_cast<int>(armors.size())){
        index = model->preferred_armor_index;
    }
    if(index < 0 || index >= static_cast<int>(armors.size())) index = 0;

    const Armor &target = armors[static_cast<size_t>(index)];
    const double range = std::hypot(target.abs_pose.x(), target.abs_pose.y());
    if(!std::isfinite(range) || range < 1e-6) return;

    // The target point velocity combines chassis/centre translation with the
    // modelled rotation around the target centre.  The signed cross product
    // is the line-of-sight tangential speed; its sign is exactly the sign of
    // the bearing rate that must be reversed after lock loss.
    const double rel_x = target.abs_pose.x() - model->center.x;
    const double rel_y = target.abs_pose.y() - model->center.y;
    const double vx = model->velocity.x - model->palstance * rel_y;
    const double vy = model->velocity.y + model->palstance * rel_x;
    const double tangent_speed =
        (target.abs_pose.x() * vy - target.abs_pose.y() * vx) / range;
    if(!std::isfinite(tangent_speed)) return;

    if(ValidTimestamp(timestamp)){
        motion_history_.push_back({timestamp, range, tangent_speed});
        const auto cutoff = timestamp - std::chrono::duration_cast<
            time_point::duration>(std::chrono::duration<double>(
                motion_window_s_));
        while(!motion_history_.empty() &&
              ValidTimestamp(motion_history_.front().timestamp) &&
              motion_history_.front().timestamp < cutoff){
            motion_history_.pop_front();
        }
    }

    last_motion_summary_ = SummarizeTrackingMotion(timestamp);
    if(std::abs(tangent_speed) >= 0.02){
        last_motion_direction_ = tangent_speed > 0.0 ? 1 : -1;
    }

    const double wrapped_yaw = WrapYaw(target_yaw);
    last_tracking_yaw_ = wrapped_yaw;
    if(ValidTimestamp(timestamp)) last_tracking_timestamp_ = timestamp;
    has_last_tracking_yaw_ = true;
}

AutoArmor::MotionSummary AutoArmor::SummarizeTrackingMotion(
    const time_point &timestamp) const
{
    MotionSummary summary{};
    if(motion_history_.empty()) return summary;

    double range_sum = 0.0;
    double tangent_sum = 0.0;
    for(const MotionSample &sample : motion_history_){
        if(!std::isfinite(sample.radial_distance_m) ||
           !std::isfinite(sample.tangent_speed_mps)) continue;
        if(ValidTimestamp(timestamp) && ValidTimestamp(sample.timestamp)){
            const double age = std::chrono::duration<double>(
                timestamp - sample.timestamp).count();
            if(age < -0.05 || age > motion_window_s_ + 0.05) continue;
        }
        range_sum += sample.radial_distance_m;
        tangent_sum += sample.tangent_speed_mps;
        // motion_history_ is chronological, so the last accepted sample is
        // the current value while the *_avg fields are the 3-second means.
        summary.radial_distance_m = sample.radial_distance_m;
        summary.tangent_speed_mps = sample.tangent_speed_mps;
        ++summary.sample_count;
    }
    if(summary.sample_count == 0) return summary;
    summary.radial_distance_avg_m = range_sum /
        static_cast<double>(summary.sample_count);
    summary.tangent_speed_avg_mps = tangent_sum /
        static_cast<double>(summary.sample_count);
    summary.valid = summary.sample_count >=
        static_cast<std::size_t>(std::max(1, motion_min_samples_));
    return summary;
}

void AutoArmor::ResetTrackingMotion()
{
    motion_history_.clear();
    last_motion_summary_ = MotionSummary{};
    has_last_tracking_yaw_ = false;
    last_tracking_yaw_ = 0.0;
    last_tracking_timestamp_ = time_point{};
    last_motion_direction_ = 0;
}

void AutoArmor::EndLostSearch()
{
    lost_search_active_ = false;
    lost_search_direction_ = 0;
    lost_search_last_omega_rad_s_ = 0.0;
    lost_search_motion_valid_ = false;
    lost_search_start_time_ = time_point{};
    lost_search_last_update_time_ = time_point{};
    lost_search_sweep_count_ = 0;
    lost_search_reacquire_streak_ = 0;
    lost_search_pitch_valid_ = false;
}

double AutoArmor::LostSearchElapsedSeconds(const time_point &timestamp) const
{
    if(!lost_search_active_ || !ValidTimestamp(lost_search_start_time_)){
        return 0.0;
    }
    const time_point end = ValidTimestamp(timestamp)
        ? timestamp : lost_search_start_time_;
    const double elapsed = std::chrono::duration<double>(
        end - lost_search_start_time_).count();
    return std::isfinite(elapsed) ? std::max(0.0, elapsed) : 0.0;
}

void AutoArmor::ResetCommandSlewToFeedback(const Data_Save &ds)
{
    if(!std::isfinite(ds.camera_yaw_angle) ||
       !std::isfinite(ds.camera_pitch_angle) ||
       !ValidTimestamp(ds.timestamp)){
        return;
    }
    last_command_yaw_deg_ = tools::R2D(WrapYaw(ds.camera_yaw_angle));
    last_command_pitch_deg_ = tools::R2D(ds.camera_pitch_angle);
    last_command_timestamp_ = ds.timestamp;
    has_last_command_ = true;
}

int AutoArmor::DetermineLostSearchDirection() const
{
    int motion_direction = 0;
    if(lost_search_motion_valid_ &&
       std::abs(lost_search_tangent_speed_mps_) >= 0.02){
        motion_direction = lost_search_tangent_speed_mps_ > 0.0 ? 1 : -1;
    }else{
        motion_direction = last_motion_direction_;
    }

    // A stationary target has no measurable sign. Use a deterministic left
    // fallback so the bounded search still moves.
    if(motion_direction == 0) motion_direction = 1;
    return -motion_direction;
}

bool AutoArmor::BeginLostSearch(const Data_Save &ds)
{
    if(lost_search_active_) return true;
    if(lost_search_exhausted_) return false;
    if(!has_last_tracking_yaw_) return false;

    last_motion_summary_ = SummarizeTrackingMotion(ds.timestamp);
    lost_search_motion_valid_ = last_motion_summary_.valid;
    lost_search_radial_distance_m_ = last_motion_summary_.radial_distance_avg_m;
    lost_search_tangent_speed_mps_ = last_motion_summary_.tangent_speed_avg_mps;
    lost_search_direction_ = DetermineLostSearchDirection();
    lost_search_origin_yaw_ = last_tracking_yaw_;
    lost_search_yaw_ = lost_search_origin_yaw_;
    lost_search_start_time_ = ValidTimestamp(ds.timestamp)
        ? ds.timestamp : last_tracking_timestamp_;
    lost_search_last_update_time_ = lost_search_start_time_;
    lost_search_last_omega_rad_s_ = 0.0;
    lost_search_sweep_count_ = 0;
    lost_search_reacquire_streak_ = 0;
    if(has_last_valid_target_pitch_ &&
       std::isfinite(last_valid_target_pitch_deg_)){
        lost_search_pitch_deg_ = last_valid_target_pitch_deg_;
        lost_search_pitch_valid_ = true;
    }else if(std::isfinite(ds.camera_pitch_angle)){
        lost_search_pitch_deg_ = tools::R2D(ds.camera_pitch_angle);
        lost_search_pitch_valid_ = true;
    }else{
        lost_search_pitch_deg_ = 0.0;
        lost_search_pitch_valid_ = false;
    }
    // Start the vision-owned recovery command from the measured pose rather
    // than from an older packet left by a previous tracking episode.
    ResetCommandSlewToFeedback(ds);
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
    const double lease_duration_s = std::max(
        lost_search_timeout_s_, lost_search_min_duration_s_);
    if(elapsed_s >= lease_duration_s){
        lost_search_exhausted_ = true;
        return false;
    }

    double dt_s = 0.0;
    if(ValidTimestamp(ds.timestamp) &&
       ValidTimestamp(lost_search_last_update_time_)){
        dt_s = std::chrono::duration<double>(
            ds.timestamp - lost_search_last_update_time_).count();
        if(!std::isfinite(dt_s) || dt_s < 0.0) dt_s = 0.0;
    }
    dt_s = std::clamp(dt_s, 0.0, 0.10);

    const bool adaptive = lost_search_motion_valid_ &&
        std::abs(lost_search_tangent_speed_mps_) >= 0.02 &&
        elapsed_s <= lost_search_adaptive_duration_s_ &&
        lost_search_radial_distance_m_ > 1e-6;
    double omega = 0.0;
    if(adaptive){
        const double range = std::max(
            lost_search_min_range_m_, lost_search_radial_distance_m_);
        const double distance_gain = std::clamp(
            range / (range + lost_search_range_gain_m_),
            lost_search_min_gain_, 1.0);
        // Reverse at half the measured tangential speed, with a distance
        // gain: close targets get a deliberately slower angular command so
        // the A-gear pitch/yaw loop does not amplify its own feedback error.
        const double reverse_omega =
            -lost_search_reverse_fraction_ * distance_gain *
            lost_search_tangent_speed_mps_ / range;
        // Keep the measured reverse-speed magnitude, but let the bounded
        // trajectory flip its direction at each search edge.
        omega = std::copysign(
            std::abs(reverse_omega),
            lost_search_direction_ >= 0 ? 1.0 : -1.0);
        const double max_rate = tools::D2R(lost_search_max_rate_deg_s_);
        omega = std::clamp(omega, -max_rate, max_rate);
    }else{
        omega = tools::D2R(
            static_cast<double>(lost_search_direction_) *
            lost_search_speed_deg_s_);
    }

    const double max_accel = tools::D2R(lost_search_max_accel_deg_s2_);
    if(dt_s > 0.0 && max_accel > 0.0){
        omega = std::clamp(
            omega,
            lost_search_last_omega_rad_s_ - max_accel * dt_s,
            lost_search_last_omega_rad_s_ + max_accel * dt_s);
    }
    if(std::abs(omega) > 1e-9){
        lost_search_direction_ = omega > 0.0 ? 1 : -1;
    }
    lost_search_last_omega_rad_s_ = omega;
    lost_search_yaw_ = WrapYaw(lost_search_yaw_ + omega * dt_s);
    lost_search_last_update_time_ = ds.timestamp;

    const double signed_offset_deg = tools::R2D(WrapYaw(
        lost_search_yaw_ - lost_search_origin_yaw_));
    if(std::abs(signed_offset_deg) >= lost_search_span_deg_){
        // Bounce at the search boundary instead of snapping back to the
        // origin. The search remains vision-owned for the full lease and the
        // angular command stays continuous at both ends of the span.
        const double boundary_deg = signed_offset_deg >= 0.0
            ? lost_search_span_deg_ : -lost_search_span_deg_;
        lost_search_yaw_ = WrapYaw(
            lost_search_origin_yaw_ + tools::D2R(boundary_deg));
        lost_search_direction_ = signed_offset_deg >= 0.0 ? -1 : 1;
        lost_search_last_omega_rad_s_ = 0.0;
        lost_search_last_update_time_ = ds.timestamp;
        ++lost_search_sweep_count_;
    }

    double command_yaw_deg = tools::R2D(lost_search_yaw_) + compensate_yaw;
    // Search only in yaw. Holding the last valid target pitch prevents raw
    // feedback noise or a stale electrical mode from creating vertical drift
    // while the target is outside the image.
    double command_pitch_deg = lost_search_pitch_valid_
        ? lost_search_pitch_deg_ : tools::R2D(ds.camera_pitch_angle);
    ApplyCommandSlew(
        command_yaw_deg, command_pitch_deg, ds.timestamp,
        command_yaw_deg, command_pitch_deg);
    const int32_t yaw = static_cast<int32_t>(std::lround(
        command_yaw_deg * 1e4));
    // Hold the measured pitch, but still pass it through the same slew
    // limiter. Overwriting the limited value here used to create 20--60°
    // pitch jumps exactly when MainTrack changed to LostSearch.
    const int32_t pitch = static_cast<int32_t>(std::lround(
        command_pitch_deg * 1e4));
    // found=1 keeps H7 on the direct Front_Auto_Aim path.  fire=0 makes this
    // a search-only command; it must not enter the auxiliary/omni branch
    // reserved for a second steering source (found=2).
    dg.Vision2Control(yaw, pitch, 0, 1, 0);
    return true;
}

void AutoArmor::ResetPreviewPoint()
{
    preview_point_valid_ = false;
    preview_point_held_ = false;
    aim_tolerance_pass_ = false;
    preview_update_reason_ = 0;
    raw_preview_point_.setZero();
    applied_preview_point_.setZero();
    last_raw_preview_point_.setZero();
    last_raw_preview_timestamp_ = time_point{};
    preview_step_m_ = 0.0;
    preview_speed_mps_ = 0.0;
    aim_tolerance_distance_m_ = 0.0;
    applied_preview_target_yaw_ = 0.0;
    applied_preview_target_pitch_ = 0.0;
    applied_preview_manage_yaw_ = 0.0;
    // Do not carry a large-plate tolerance into the next lock after a mode
    // switch or loss; a fresh observation will widen it again when needed.
    last_plate_half_width_m_ = default_plate_half_width_m_;
}

bool AutoArmor::ApplyPreviewPointPolicy(
    Gimbal_Angle &gimbal_angle,
    const ArmorPlanDebugInfo &plan,
    const Data_Save &ds)
{
    preview_point_held_ = false;
    aim_tolerance_pass_ = false;
    preview_update_reason_ = 0;
    preview_step_m_ = 0.0;
    preview_speed_mps_ = 0.0;
    aim_tolerance_distance_m_ = 0.0;

    const Eigen::Vector3d plate_center(
        plan.selected_x, plan.selected_y, plan.selected_z);
    const double plate_yaw = std::isfinite(plan.selected_predict_yaw)
        ? plan.selected_predict_yaw : plan.selected_yaw;
    Eigen::Vector3d raw_hit_point = Eigen::Vector3d::Zero();
    if(!plan.valid || !plate_center.allFinite() ||
       !std::isfinite(plate_yaw) ||
       !ComputeHitPointOnPlate(
           gimbal_angle.target_yaw, gimbal_angle.target_pitch,
           plate_center, plate_yaw, raw_hit_point)){
        // A non-intersecting/invalid geometry frame must not keep a stale
        // preview command alive.  The next valid frame starts a fresh point
        // and is therefore subject to the normal 8 cm initialization policy.
        ResetPreviewPoint();
        return false;
    }

    raw_preview_point_ = raw_hit_point;
    if(ValidTimestamp(ds.timestamp) &&
       ValidTimestamp(last_raw_preview_timestamp_)){
        const double dt_s = std::chrono::duration<double>(
            ds.timestamp - last_raw_preview_timestamp_).count();
        if(std::isfinite(dt_s) && dt_s > 1e-6){
            preview_speed_mps_ =
                (raw_preview_point_ - last_raw_preview_point_).norm() / dt_s;
        }
    }
    last_raw_preview_point_ = raw_preview_point_;
    last_raw_preview_timestamp_ = ds.timestamp;

    const double half_width = std::max(
        1e-4, std::isfinite(last_plate_half_width_m_)
            ? last_plate_half_width_m_ : default_plate_half_width_m_);
    const double half_height = std::max(1e-4, plate_half_height_m_);
    const auto distance_to_rectangle = [&](const Eigen::Vector3d &point) {
        return DistanceToPlateRectangle(
            point, plate_center, plate_yaw, half_width, half_height);
    };
    const auto disk_inside_tolerance = [&](double distance) {
        return std::isfinite(distance) &&
            distance + aim_hit_circle_radius_m_ <=
                aim_armor_tolerance_radius_m_ + 1e-9;
    };

    // If the previously applied point is still inside the tolerance region,
    // keep its command.  This is the hysteresis that prevents centimeter-scale
    // prediction noise from changing the preview point every frame.
    if(preview_point_valid_){
        Eigen::Vector3d held_hit_point = Eigen::Vector3d::Zero();
        const bool held_geometry_valid = ComputeHitPointOnPlate(
            applied_preview_target_yaw_, applied_preview_target_pitch_,
            plate_center, plate_yaw, held_hit_point);
        const double held_distance = held_geometry_valid
            ? distance_to_rectangle(held_hit_point)
            : std::numeric_limits<double>::infinity();
        if(held_geometry_valid && disk_inside_tolerance(held_distance)){
            gimbal_angle.target_yaw = applied_preview_target_yaw_;
            gimbal_angle.target_pitch = applied_preview_target_pitch_;
            gimbal_angle.manage_yaw = applied_preview_manage_yaw_;
            // The same command ray can intersect a moving plate at a new
            // point.  Keep the stored point synchronized with that physical
            // intersection so the next replacement step is measured from the
            // actual applied point, not from a stale previous-frame point.
            applied_preview_point_ = held_hit_point;
            preview_point_held_ = true;
            aim_tolerance_pass_ = true;
            preview_update_reason_ = 2; // held inside tolerance
            aim_tolerance_distance_m_ = held_distance;
            last_stage_profile_.raw_preview_x_m = raw_preview_point_.x();
            last_stage_profile_.raw_preview_y_m = raw_preview_point_.y();
            last_stage_profile_.raw_preview_z_m = raw_preview_point_.z();
            last_stage_profile_.applied_preview_x_m =
                applied_preview_point_.x();
            last_stage_profile_.applied_preview_y_m =
                applied_preview_point_.y();
            last_stage_profile_.applied_preview_z_m =
                applied_preview_point_.z();
            last_stage_profile_.preview_step_m = 0.0;
            last_stage_profile_.preview_speed_mps = preview_speed_mps_;
            last_stage_profile_.aim_tolerance_distance_m =
                aim_tolerance_distance_m_;
            last_stage_profile_.aim_tolerance_pass = true;
            last_stage_profile_.preview_point_held = true;
            last_stage_profile_.preview_update_reason = preview_update_reason_;
            return true;
        }
    }

    const Eigen::Vector3d previous_point = applied_preview_point_;
    const double raw_step = preview_point_valid_
        ? (raw_preview_point_ - previous_point).norm() : 0.0;
    double fraction = 1.0;
    if(!preview_point_valid_){
        preview_update_reason_ = 1; // initialize after a valid geometry result
    }else if(!std::isfinite(raw_step) || raw_step <= 1e-9){
        preview_update_reason_ = 3; // unchanged point
    }else if(raw_step > max_preview_point_step_m_){
        fraction = max_preview_point_step_m_ / raw_step;
        preview_update_reason_ = 4; // spatial step capped at 8 cm
    }else{
        preview_update_reason_ = 3; // normal update within the step limit
    }

    const Eigen::Vector3d candidate_point = preview_point_valid_
        ? previous_point + (raw_preview_point_ - previous_point) * fraction
        : raw_preview_point_;
    preview_step_m_ = preview_point_valid_
        ? (candidate_point - previous_point).norm() : 0.0;
    const double candidate_distance = distance_to_rectangle(candidate_point);

    if(preview_point_valid_){
        gimbal_angle.target_yaw = WrappedLerp(
            applied_preview_target_yaw_, gimbal_angle.target_yaw, fraction);
        gimbal_angle.target_pitch = applied_preview_target_pitch_ +
            (gimbal_angle.target_pitch - applied_preview_target_pitch_) * fraction;
        gimbal_angle.manage_yaw = WrappedLerp(
            applied_preview_manage_yaw_, gimbal_angle.manage_yaw, fraction);
    }
    applied_preview_point_ = candidate_point;
    applied_preview_target_yaw_ = gimbal_angle.target_yaw;
    applied_preview_target_pitch_ = gimbal_angle.target_pitch;
    applied_preview_manage_yaw_ = gimbal_angle.manage_yaw;
    preview_point_valid_ = true;
    aim_tolerance_distance_m_ = candidate_distance;
    aim_tolerance_pass_ = disk_inside_tolerance(candidate_distance);

    last_stage_profile_.raw_preview_x_m = raw_preview_point_.x();
    last_stage_profile_.raw_preview_y_m = raw_preview_point_.y();
    last_stage_profile_.raw_preview_z_m = raw_preview_point_.z();
    last_stage_profile_.applied_preview_x_m = applied_preview_point_.x();
    last_stage_profile_.applied_preview_y_m = applied_preview_point_.y();
    last_stage_profile_.applied_preview_z_m = applied_preview_point_.z();
    last_stage_profile_.preview_step_m = preview_step_m_;
    last_stage_profile_.preview_speed_mps = preview_speed_mps_;
    last_stage_profile_.aim_tolerance_distance_m = aim_tolerance_distance_m_;
    last_stage_profile_.aim_tolerance_pass = aim_tolerance_pass_;
    last_stage_profile_.preview_point_held = false;
    last_stage_profile_.preview_update_reason = preview_update_reason_;
    return true;
}

void AutoArmor::ApplyCommandSlew(
    double desired_yaw_deg,
    double desired_pitch_deg,
    const time_point &timestamp,
    double &yaw_deg,
    double &pitch_deg)
{
    if(!std::isfinite(desired_yaw_deg) || !std::isfinite(desired_pitch_deg)){
        yaw_deg = has_last_command_ ? last_command_yaw_deg_ : 0.0;
        pitch_deg = has_last_command_ ? last_command_pitch_deg_ : 0.0;
        return;
    }
    if(!has_last_command_ || !ValidTimestamp(timestamp) ||
       !ValidTimestamp(last_command_timestamp_)){
        yaw_deg = WrapYaw(tools::D2R(desired_yaw_deg));
        yaw_deg = tools::R2D(yaw_deg);
        pitch_deg = desired_pitch_deg;
        last_command_yaw_deg_ = yaw_deg;
        last_command_pitch_deg_ = pitch_deg;
        last_command_timestamp_ = timestamp;
        has_last_command_ = true;
        return;
    }

    double dt_s = std::chrono::duration<double>(
        timestamp - last_command_timestamp_).count();
    if(!std::isfinite(dt_s) || dt_s <= 0.0){
        // Out-of-order timestamps must not turn into a command jump.
        yaw_deg = last_command_yaw_deg_;
        pitch_deg = last_command_pitch_deg_;
        last_command_timestamp_ = timestamp;
        return;
    }
    // A long camera/serial gap is not permission to send the whole target
    // angle in one packet. Capping dt keeps every recovery step bounded;
    // following frames continue slewing toward the target.
    dt_s = std::min(dt_s, command_slew_max_interval_s_);
    const double yaw_delta = WrapYaw(
        tools::D2R(desired_yaw_deg - last_command_yaw_deg_));
    const double max_yaw_delta = tools::D2R(
        command_yaw_rate_limit_deg_s_) * dt_s;
    const double max_pitch_delta = command_pitch_rate_limit_deg_s_ * dt_s;
    const double limited_yaw_delta = dt_s > 0.0
        ? std::clamp(yaw_delta, -max_yaw_delta, max_yaw_delta) : 0.0;
    const double limited_pitch_delta = dt_s > 0.0
        ? std::clamp(desired_pitch_deg - last_command_pitch_deg_,
                     -max_pitch_delta, max_pitch_delta) : 0.0;
    yaw_deg = tools::R2D(WrapYaw(
        tools::D2R(last_command_yaw_deg_) + limited_yaw_delta));
    pitch_deg = last_command_pitch_deg_ + limited_pitch_delta;
    last_command_yaw_deg_ = yaw_deg;
    last_command_pitch_deg_ = pitch_deg;
    last_command_timestamp_ = timestamp;
}

void AutoArmor::Transmit(const Gimbal_Angle &gimbal_angle,const Data_Save &ds,Data_Get &dg){
    double command_yaw_deg = tools::R2D(gimbal_angle.manage_yaw) + compensate_yaw;
    double command_pitch_deg = tools::R2D(gimbal_angle.target_pitch) + compensate_pitch;
    ApplyCommandSlew(
        command_yaw_deg, command_pitch_deg, ds.timestamp,
        command_yaw_deg, command_pitch_deg);
    const int32_t yaw = static_cast<int32_t>(std::lround(command_yaw_deg * 1e4));
    const int32_t pitch = static_cast<int32_t>(std::lround(command_pitch_deg * 1e4));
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
    bool fire_delta = enable_fire && !fire_suppressed_by_model_ &&
        plan.valid && plan.ballistic_solvable &&
        aim_tolerance_pass_ &&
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
        const YAML::Node max_command_model_error_node =
            config["Planer"]["max_command_model_observation_error_m"];
        max_command_model_observation_error_m = max_command_model_error_node
            ? max_command_model_error_node.as<double>() : 0.75;
        if(!std::isfinite(max_model_observation_error_m) ||
           max_model_observation_error_m <= 0.0){
            throw std::runtime_error(
                "Planer.max_model_observation_error_m must be positive");
        }
        if(!std::isfinite(max_command_model_observation_error_m) ||
           max_command_model_observation_error_m < max_model_observation_error_m){
            throw std::runtime_error(
                "Planer.max_command_model_observation_error_m must be finite and no smaller than the fire gate");
        }
        const YAML::Node aim_node = config["Aim"];
        const YAML::Node hit_radius_node = aim_node
            ? aim_node["hit_circle_radius_m"] : YAML::Node{};
        const YAML::Node tolerance_radius_node = aim_node
            ? aim_node["armor_tolerance_radius_m"] : YAML::Node{};
        const YAML::Node max_preview_step_node = aim_node
            ? aim_node["max_preview_point_step_m"] : YAML::Node{};
        const YAML::Node default_half_width_node = aim_node
            ? aim_node["default_plate_half_width_m"] : YAML::Node{};
        const YAML::Node half_height_node = aim_node
            ? aim_node["plate_half_height_m"] : YAML::Node{};
        aim_hit_circle_radius_m_ = hit_radius_node
            ? hit_radius_node.as<double>() : 0.03;
        aim_armor_tolerance_radius_m_ = tolerance_radius_node
            ? tolerance_radius_node.as<double>() : 0.06;
        max_preview_point_step_m_ = max_preview_step_node
            ? max_preview_step_node.as<double>() : 0.08;
        default_plate_half_width_m_ = default_half_width_node
            ? default_half_width_node.as<double>() : 0.065;
        plate_half_height_m_ = half_height_node
            ? half_height_node.as<double>() : 0.025;
        last_plate_half_width_m_ = default_plate_half_width_m_;
        if(!std::isfinite(aim_hit_circle_radius_m_) ||
           aim_hit_circle_radius_m_ <= 0.0 ||
           !std::isfinite(aim_armor_tolerance_radius_m_) ||
           aim_armor_tolerance_radius_m_ < aim_hit_circle_radius_m_ ||
           !std::isfinite(max_preview_point_step_m_) ||
           max_preview_point_step_m_ <= 0.0 ||
           !std::isfinite(default_plate_half_width_m_) ||
           default_plate_half_width_m_ <= 0.0 ||
           !std::isfinite(plate_half_height_m_) ||
           plate_half_height_m_ <= 0.0){
            throw std::runtime_error(
                "Aim geometry radii, plate dimensions and preview step must be finite and positive");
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
        const YAML::Node motion_window_node =
            track_node ? track_node["motion_window_s"] : YAML::Node{};
        const YAML::Node motion_min_samples_node =
            track_node ? track_node["motion_min_samples"] : YAML::Node{};
        const YAML::Node reverse_fraction_node =
            track_node ? track_node["lost_search_reverse_fraction"] : YAML::Node{};
        const YAML::Node min_range_node =
            track_node ? track_node["lost_search_min_range_m"] : YAML::Node{};
        const YAML::Node range_gain_node =
            track_node ? track_node["lost_search_range_gain_m"] : YAML::Node{};
        const YAML::Node min_gain_node =
            track_node ? track_node["lost_search_min_gain"] : YAML::Node{};
        const YAML::Node max_rate_node =
            track_node ? track_node["lost_search_max_rate_deg_s"] : YAML::Node{};
        const YAML::Node max_accel_node =
            track_node ? track_node["lost_search_max_accel_deg_s2"] : YAML::Node{};
        const YAML::Node adaptive_duration_node =
            track_node ? track_node["lost_search_adaptive_duration_s"] : YAML::Node{};
        const YAML::Node min_duration_node =
            track_node ? track_node["lost_search_min_duration_s"] : YAML::Node{};
        const YAML::Node reacquire_confirm_node =
            track_node ? track_node["lost_search_reacquire_confirm_frames"]
                       : YAML::Node{};
        const YAML::Node timeout_node =
            track_node ? track_node["lost_search_timeout_s"] : YAML::Node{};
        lost_search_span_deg_ = search_span_node
            ? search_span_node.as<double>() : 10.0;
        lost_search_speed_deg_s_ = search_speed_node
            ? search_speed_node.as<double>() : 10.0;
        motion_window_s_ = motion_window_node
            ? motion_window_node.as<double>() : 3.0;
        motion_min_samples_ = motion_min_samples_node
            ? motion_min_samples_node.as<int>() : 5;
        lost_search_reverse_fraction_ = reverse_fraction_node
            ? reverse_fraction_node.as<double>() : 0.5;
        lost_search_min_range_m_ = min_range_node
            ? min_range_node.as<double>() : 0.5;
        lost_search_range_gain_m_ = range_gain_node
            ? range_gain_node.as<double>() : 1.5;
        lost_search_min_gain_ = min_gain_node
            ? min_gain_node.as<double>() : 0.30;
        lost_search_max_rate_deg_s_ = max_rate_node
            ? max_rate_node.as<double>() : 90.0;
        lost_search_max_accel_deg_s2_ = max_accel_node
            ? max_accel_node.as<double>() : 360.0;
        lost_search_adaptive_duration_s_ = adaptive_duration_node
            ? adaptive_duration_node.as<double>() : 5.0;
        lost_search_min_duration_s_ = min_duration_node
            ? min_duration_node.as<double>() : 5.0;
        lost_search_reacquire_confirm_frames_ = reacquire_confirm_node
            ? reacquire_confirm_node.as<int>() : 3;
        lost_search_timeout_s_ = timeout_node
            ? timeout_node.as<double>() : 5.0;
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
        if(!std::isfinite(motion_window_s_) || motion_window_s_ <= 0.0 ||
           motion_min_samples_ < 1 || motion_min_samples_ > 1000 ||
           !std::isfinite(lost_search_reverse_fraction_) ||
           lost_search_reverse_fraction_ < 0.0 ||
           lost_search_reverse_fraction_ > 1.0 ||
           !std::isfinite(lost_search_min_range_m_) ||
           lost_search_min_range_m_ <= 0.0 ||
           !std::isfinite(lost_search_range_gain_m_) ||
           lost_search_range_gain_m_ < 0.0 ||
           !std::isfinite(lost_search_min_gain_) ||
           lost_search_min_gain_ < 0.0 || lost_search_min_gain_ > 1.0 ||
           !std::isfinite(lost_search_max_rate_deg_s_) ||
           lost_search_max_rate_deg_s_ <= 0.0 ||
           !std::isfinite(lost_search_max_accel_deg_s2_) ||
           lost_search_max_accel_deg_s2_ <= 0.0 ||
           !std::isfinite(lost_search_adaptive_duration_s_) ||
           lost_search_adaptive_duration_s_ < 0.0 ||
           !std::isfinite(lost_search_min_duration_s_) ||
           lost_search_min_duration_s_ <= 0.0 ||
           lost_search_reacquire_confirm_frames_ < 1 ||
           lost_search_reacquire_confirm_frames_ > 30 ||
           !std::isfinite(lost_search_timeout_s_) ||
           lost_search_timeout_s_ <= 0.0 ||
           lost_search_timeout_s_ < lost_search_min_duration_s_){
            throw std::runtime_error(
                "Track motion/lost-search parameters are invalid");
        }
        const YAML::Node control_node = config["Control"];
        // Stable is the selected host policy. Keep the fallback aligned with
        // it if an older text.yaml has no Control node; H7 switches are not
        // available in the feedback frame.
        std::string profile = control_node && control_node["profile"]
            ? control_node["profile"].as<std::string>() : "stable";
        std::transform(profile.begin(), profile.end(), profile.begin(),
                       [](unsigned char c) { return static_cast<char>(
                           std::tolower(c)); });
        // Keep the old textual aliases only so older config files still load;
        // they are host slew policies, not H7 physical switch modes.
        if(profile == "a" || profile == "gear_a" || profile == "jia"){
            control_profile_ = 1;
        }else if(profile == "b" || profile == "gear_b" || profile == "yi"){
            control_profile_ = 2;
        }else if(profile == "auto" || profile == "neutral"){
            control_profile_ = 0;
        }else if(profile == "stable" || profile == "safe" ||
                 profile == "safe_stable" || profile == "wen"){
            // This is deliberately a host-only fallback.  The current USB
            // protocol has no remote-switch field, so this profile must not
            // infer or depend on a possibly stale H7 gear state.
            control_profile_ = 3;
        }else{
            throw std::runtime_error(
                "Control.profile must be stable or auto (legacy 1/2 aliases are also accepted)");
        }
        const YAML::Node yaw_rate_node = control_node
            ? control_node["command_yaw_rate_deg_s"] : YAML::Node{};
        const YAML::Node pitch_rate_node = control_node
            ? control_node["command_pitch_rate_deg_s"] : YAML::Node{};
        // Legacy names retained for backward-compatible host configs only;
        // they do not correspond to H7's left/right remote switches.
        const YAML::Node gear_a_pitch_node = control_node
            ? control_node["gear_a_pitch_rate_deg_s"] : YAML::Node{};
        const YAML::Node gear_b_pitch_node = control_node
            ? control_node["gear_b_pitch_rate_deg_s"] : YAML::Node{};
        const YAML::Node stable_yaw_node = control_node
            ? control_node["stable_yaw_rate_deg_s"] : YAML::Node{};
        const YAML::Node stable_pitch_node = control_node
            ? control_node["stable_pitch_rate_deg_s"] : YAML::Node{};
        const YAML::Node slew_interval_node = control_node
            ? control_node["command_slew_max_interval_s"] : YAML::Node{};
        command_yaw_rate_limit_deg_s_ = yaw_rate_node
            ? yaw_rate_node.as<double>() : 240.0;
        command_pitch_rate_limit_deg_s_ = pitch_rate_node
            ? pitch_rate_node.as<double>() : 180.0;
        if(control_profile_ == 1 && gear_a_pitch_node){
            command_pitch_rate_limit_deg_s_ = gear_a_pitch_node.as<double>();
        }else if(control_profile_ == 2 && gear_b_pitch_node){
            command_pitch_rate_limit_deg_s_ = gear_b_pitch_node.as<double>();
        }else if(control_profile_ == 3){
            command_yaw_rate_limit_deg_s_ = stable_yaw_node
                ? stable_yaw_node.as<double>() : 150.0;
            command_pitch_rate_limit_deg_s_ = stable_pitch_node
                ? stable_pitch_node.as<double>() : 90.0;
        }
        command_slew_max_interval_s_ = slew_interval_node
            ? slew_interval_node.as<double>() : 0.05;
        if(!std::isfinite(command_yaw_rate_limit_deg_s_) ||
           command_yaw_rate_limit_deg_s_ <= 0.0 ||
           !std::isfinite(command_pitch_rate_limit_deg_s_) ||
           command_pitch_rate_limit_deg_s_ <= 0.0 ||
           !std::isfinite(command_slew_max_interval_s_) ||
           command_slew_max_interval_s_ <= 0.0 ||
           command_slew_max_interval_s_ > 0.05){
            throw std::runtime_error(
                "Control command rate limits/interval are invalid");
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
