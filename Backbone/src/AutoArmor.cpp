#include "AutoArmor.h"
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>

AutoArmor::AutoArmor(){
    readYAML(YamlPath);
    find_ptr = std::make_unique<ArmorDetector>(
        "../model/mlp.onnx", "../model/label.txt", 0.7, 180,
        std::vector<std::string>{"negative","outpost","base"});
    planner_ptr = std::make_unique<Planner>();
    solve_ptr = std::make_unique<Slover>();
    last_time = std::chrono::steady_clock::now()-std::chrono::seconds(4);
    last_detection_attempt_time_ = last_time;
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
        if(ds.armor_or_buff == 3) find_ptr = std::make_unique<ArmorDetector>(
            "../model/outpost.onnx", "../model/label.txt", 0.7, 100,
            std::vector<std::string>{"negative","base"});
        else find_ptr = std::make_unique<ArmorDetector>(
            "../model/mlp.onnx", "../model/label.txt", 0.7, 180,
            std::vector<std::string>{"negative","outpost","base"});
        // A mode switch changes the detector/model semantics.  Never carry an
        // armor EKF into the new mode, and force a fresh full detection.
        aim_ptr.reset();
        has_detection_attempt_ = false;
        prediction_blocked_ = false;
        last_mode_ = ds.armor_or_buff;
    }

    const bool locked = aim_ptr && aim_ptr->m_model_observer &&
        !aim_ptr->m_model_observer->is_lost;
    const double since_detection_attempt = has_detection_attempt_
        ? std::chrono::duration<double>(
            ds.timestamp - last_detection_attempt_time_).count()
        : std::numeric_limits<double>::infinity();
    const bool detection_due = !locked || !has_detection_attempt_ ||
        mode_changed || since_detection_attempt >= redetect_period_s_;

    Armors armors_;
    std::shared_ptr<KinematicModel> model;
    bool prediction_only = false;
    if(detection_due){
        last_detection_ran_ = true;
        last_detection_attempt_time_ = ds.timestamp;
        has_detection_attempt_ = true;

        const auto detector_begin = std::chrono::steady_clock::now();
        auto armors = find_ptr->Detect(img, ds.color);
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
                model = aim_ptr->Estimate(armors_, time_interval, show != 0.0);
                last_stage_profile_.ekf_ms =
                    std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - ekf_begin).count();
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

    if(!model)return false;
    if(!aim_ptr->m_model_observer ||
       aim_ptr->m_model_observer->is_lost){
        safety_suppressed_ = true;
        if(show){
            cv::putText(
                img, "COMMAND SUPPRESSED: TRACKER LOST",
                cv::Point(20, 125), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
        }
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
    const bool model_consistent = prediction_only
        ? plan.valid && plan.selected_index >= 0 &&
          std::isfinite(last_prediction_age_s_) &&
          last_prediction_age_s_ <= max_prediction_hold_s_
        : has_observation_debug &&
          model_observation_error <= max_model_observation_error_m;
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
                enable_fire ? "FIRE REQUEST: ENABLED"
                            : "FIRE REQUEST: DISABLED",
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
    }
    if(!model_consistent){
        safety_suppressed_ = true;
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
    Transmit(gimbal_angle,ds,dg);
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
        const YAML::Node redetect_period_node =
            track_node ? track_node["redetect_period_s"] : YAML::Node{};
        redetect_period_s_ = redetect_period_node
            ? redetect_period_node.as<double>() : 0.20;
        const YAML::Node prediction_hold_node =
            track_node ? track_node["max_prediction_hold_s"] : YAML::Node{};
        max_prediction_hold_s_ = prediction_hold_node
            ? prediction_hold_node.as<double>() : 0.50;
        if(!std::isfinite(redetect_period_s_) ||
           redetect_period_s_ < 0.05){
            throw std::runtime_error(
                "Track.redetect_period_s must be finite and >= 0.05");
        }
        if(!std::isfinite(max_prediction_hold_s_) ||
           max_prediction_hold_s_ < redetect_period_s_){
            throw std::runtime_error(
                "Track.max_prediction_hold_s must be finite and >= redetect_period_s");
        }
        show = config["Camera"]["show"].as<int>();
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
