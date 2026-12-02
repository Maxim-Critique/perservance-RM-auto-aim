#include "ArmorSolver.h"
#include "math_tools.hpp"
#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>
#include "Base.h"
#include <algorithm>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>

namespace
{
constexpr bool ENABLE_YAW_CONTINUITY = true;
// This is a per-image-point mean pixel error.  The threshold itself is loaded
// from YAML so it can be measured on the real camera without recompiling.
constexpr double JUMP_BRANCH_MIN_SEPARATION_DEG = 5.0;

struct YawCandidate
{
    double relative_yaw;
    double absolute_yaw;
    double reprojection_error;
};
}


vector<Point3f> GetWorldPoints(double width,double height){
    return vector<Point3f> {
        Point3f(-width, -height, 0),
        Point3f(-width,  height, 0),
        Point3f( width,  height, 0),
        Point3f( width, -height, 0)
    };
}

Slover::Slover()
{

    auto yaml = YAML::LoadFile(YamlPath);
    auto R_camera2gimbal_data = yaml["Transform"]["R_camera2gimbal"].as<std::vector<double>>();
    auto t_camera2gimbal_data = yaml["Transform"]["t_camera2gimbal"].as<std::vector<double>>();
    R_camera2gimbal_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_camera2gimbal_data.data());
    t_camera2gimbal_ = Eigen::Matrix<double, 3, 1>(t_camera2gimbal_data.data());
    auto camera_matrix_data = yaml["Camera"]["camera_matrix"].as<std::vector<double>>();
    auto distort_coeffs_data = yaml["Camera"]["distort_coeffs"].as<std::vector<double>>();
    Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix(camera_matrix_data.data());
    Eigen::Matrix<double, 1, 5> distort_coeffs(distort_coeffs_data.data());
    cv::eigen2cv(camera_matrix, camera_matrix_);
    cv::eigen2cv(distort_coeffs, distort_coeffs_);
    const YAML::Node pnp_config = yaml["PnP"];
    const YAML::Node pnp_band = pnp_config
        ? pnp_config["yaw_error_band_px"] : YAML::Node();
    yaw_error_band_px_ = pnp_band ? pnp_band.as<double>() : 0.3;
    if(!std::isfinite(yaw_error_band_px_) || yaw_error_band_px_ <= 0.0){
        throw std::runtime_error(
            "PnP.yaw_error_band_px must be finite and positive");
    }
    world_points_big = GetWorldPoints(0.115,0.025);
    world_points_small = GetWorldPoints(0.065,0.025);
    p_t_camera2gimbal_ = R_camera2gimbal_.transpose() * t_camera2gimbal_;
}

void Slover::SetYawErrorBand(double pixels){
    if(!std::isfinite(pixels) || pixels <= 0.0){
        throw std::invalid_argument(
            "PnP yaw error band must be finite and positive");
    }
    yaw_error_band_px_ = pixels;
}

void Slover::UpdateStatus(Data_Save ds){
    double cosx = cos(ds.camera_roll_angle), sinx = sin(ds.camera_roll_angle);
    double cosy = cos(-ds.camera_pitch_angle), siny = sin(-ds.camera_pitch_angle);
    double cosz = cos(ds.camera_yaw_angle), sinz = sin(ds.camera_yaw_angle);
    R_gimbal2world_ << cosy*cosz,  cosz*sinx*siny - cosx*sinz,  cosx*cosz*siny + sinx*sinz,
                       cosy*sinz,  cosx*cosz + sinx*siny*sinz, -cosz*sinx + cosx*siny*sinz,
                        -siny,                cosy*sinx,                cosx*cosy;

    cosx = cos(ds.camera_pitch_angle);sinx = sin(ds.camera_pitch_angle);
    cosy = cos(0); siny = sin(0);
    cosz = cos(ds.camera_roll_angle); sinz = sin(ds.camera_roll_angle);                       
    p_R_armor2world_ << cosz*cosy - sinz*sinx*siny,   -sinz*cosx, cosz*siny + sinz*sinx*cosy,
                        sinz*cosy + cosz*sinx*siny,    cosz*cosx, sinz*siny - cosz*sinx*cosy,
                                     -cosx*siny,          sinx,            cosx*cosy;

    sys_yaw = ds.camera_yaw_angle;
}
    

bool Slover::Solve(
    Armor &armor, const Armors &reference_armors,
    PnPDebugInfo *debug_info){
    if(debug_info){
        *debug_info = PnPDebugInfo{};
    }

    if(armor.type == ArmorType::LARGE){
        world_points = world_points_big;
    }else{
        world_points = world_points_small;
    }
    is_outpost_ = armor.number == "outpost";
    if(armor.points.size() != world_points.size()){
        return false;
    }
    bool solved = false;
    try{
        solved = cv::solvePnP(
            world_points, armor.points, camera_matrix_, distort_coeffs_,
            rvec, tvec, false, cv::SOLVEPNP_IPPE);
    }catch(const cv::Exception &){
        return false;
    }
    if(!solved || rvec.empty() || tvec.empty()){
        return false;
    }
    Eigen::Vector3d xyz_in_camera;
    cv::cv2eigen(tvec, xyz_in_camera);
    if(!xyz_in_camera.allFinite()){
        return false;
    }
    armor.gim_pose = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
    armor.abs_pose = R_gimbal2world_ * armor.gim_pose;
    armor.abs_ypd = tools::xyz2ypd(armor.abs_pose);

    p_t_armor2world_ = p_R_armor2world_ * xyz_in_camera + p_t_camera2gimbal_;
    std::vector<YawCandidate> yaw_candidates;
    yaw_candidates.reserve(140);

    double min_error = std::numeric_limits<double>::max();
    double best_yaw = 0;
    for(int i=-70;i<70;i+=1){
        double yaw = tools::D2R(i);
        auto image_points = Reprojection(yaw);
        double error = 0.0;
        for (int j = 0; j < 4; j++) {
            error += sqrt(pow(armor.points[j].x - image_points[j].x, 2) + pow(armor.points[j].y - image_points[j].y, 2));
        }
        error /= 4.0;
        if(error<min_error){
            min_error = error;
            best_yaw = yaw;
        }
        yaw_candidates.push_back({yaw, sys_yaw + yaw + PI, error});
    }

    const double raw_best_yaw = best_yaw;
    const double raw_absolute_yaw = sys_yaw + raw_best_yaw + PI;
    double selected_error = min_error;
    int candidates_in_band = 0;
    for(const auto &candidate : yaw_candidates){
        if(candidate.reprojection_error <= min_error + yaw_error_band_px_){
            ++candidates_in_band;
        }
    }

    // 位置链与yaw搜索相互独立。用上一帧模型中位置最接近的装甲板yaw
    // 作为连续性参考，仅在重投影误差接近最优值的候选之间消除跳变。
    const Armor *reference_armor = nullptr;
    double reference_position_distance = 0.0;
    if(ENABLE_YAW_CONTINUITY && !reference_armors.empty()){
        reference_armor = &reference_armors.front();
        double min_position_error =
            (armor.abs_pose - reference_armor->abs_pose).squaredNorm();
        for(const auto &candidate_reference : reference_armors){
            double position_error =
                (armor.abs_pose - candidate_reference.abs_pose).squaredNorm();
            if(position_error < min_position_error){
                min_position_error = position_error;
                reference_armor = &candidate_reference;
            }
        }
        reference_position_distance = std::sqrt(min_position_error);

        double min_yaw_distance = std::numeric_limits<double>::max();
        selected_error = std::numeric_limits<double>::max();
        for(const auto &candidate : yaw_candidates){
            if(candidate.reprojection_error > min_error + yaw_error_band_px_){
                continue;
            }

            double yaw_distance = std::abs(
                _std_radian(candidate.absolute_yaw - reference_armor->predict_yaw));
            if(yaw_distance < min_yaw_distance ||
               (std::abs(yaw_distance - min_yaw_distance) < 1e-9 &&
                candidate.reprojection_error < selected_error)){
                min_yaw_distance = yaw_distance;
                selected_error = candidate.reprojection_error;
                best_yaw = candidate.relative_yaw;
            }
        }
    }

    armor.yaw = sys_yaw + best_yaw + PI;
    armor.predict_yaw = sys_yaw +  PI;
    armor.re_points = Reprojection(best_yaw);

    if(debug_info){
        debug_info->valid = true;
        debug_info->has_reference = reference_armor != nullptr;
        debug_info->candidates_in_band = candidates_in_band;
        debug_info->armor_number = armor.number;
        debug_info->error_band = yaw_error_band_px_;
        debug_info->minimum_error = min_error;
        debug_info->selected_error = selected_error;
        debug_info->raw_relative_yaw = raw_best_yaw;
        debug_info->raw_absolute_yaw = raw_absolute_yaw;
        debug_info->selected_relative_yaw = best_yaw;
        debug_info->selected_absolute_yaw = armor.yaw;
        cv::cv2eigen(rvec, debug_info->rotation_vector);
        debug_info->camera_pose = xyz_in_camera;
        debug_info->gimbal_pose = armor.gim_pose;
        debug_info->world_pose = armor.abs_pose;
        debug_info->raw_reprojection_points = Reprojection(raw_best_yaw);

        if(reference_armor){
            debug_info->reference_yaw = reference_armor->predict_yaw;
            debug_info->reference_position_distance = reference_position_distance;
        }

        debug_info->candidate_relative_yaws.reserve(yaw_candidates.size());
        debug_info->candidate_errors.reserve(yaw_candidates.size());
        for(const auto &candidate : yaw_candidates){
            debug_info->candidate_relative_yaws.push_back(candidate.relative_yaw);
            debug_info->candidate_errors.push_back(candidate.reprojection_error);
        }

        int alternative_index = -1;
        double alternative_error = std::numeric_limits<double>::max();
        for(size_t i = 0; i < yaw_candidates.size(); ++i){
            const bool left_ok = i == 0 ||
                yaw_candidates[i].reprojection_error <=
                    yaw_candidates[i - 1].reprojection_error;
            const bool right_ok = i + 1 == yaw_candidates.size() ||
                yaw_candidates[i].reprojection_error <=
                    yaw_candidates[i + 1].reprojection_error;
            const double separation = std::abs(_std_radian(
                yaw_candidates[i].absolute_yaw - raw_absolute_yaw));
            if(left_ok && right_ok &&
               separation >= tools::D2R(JUMP_BRANCH_MIN_SEPARATION_DEG) &&
               yaw_candidates[i].reprojection_error < alternative_error){
                alternative_index = static_cast<int>(i);
                alternative_error = yaw_candidates[i].reprojection_error;
            }
        }

        if(alternative_index >= 0){
            const auto &alternative = yaw_candidates[alternative_index];
            debug_info->has_alternative = true;
            debug_info->alternative_relative_yaw = alternative.relative_yaw;
            debug_info->alternative_error = alternative.reprojection_error;
            debug_info->alternative_error_delta =
                alternative.reprojection_error - min_error;
            debug_info->alternative_yaw_separation = std::abs(_std_radian(
                alternative.absolute_yaw - raw_absolute_yaw));
            debug_info->ambiguous =
                alternative.reprojection_error <= min_error + yaw_error_band_px_;

            if(debug_info->ambiguous){
                const double error_closeness = std::clamp(
                    1.0 - debug_info->alternative_error_delta /
                              yaw_error_band_px_,
                    0.0, 1.0);
                const double separation_factor = std::clamp(
                    debug_info->alternative_yaw_separation /
                        tools::D2R(30.0),
                    0.0, 1.0);
                debug_info->jump_risk = error_closeness * separation_factor;
            }
        }

        debug_info->continuity_changed_branch =
            reference_armor != nullptr &&
            std::abs(_std_radian(armor.yaw - raw_absolute_yaw)) >=
                tools::D2R(JUMP_BRANCH_MIN_SEPARATION_DEG);
        if(debug_info->continuity_changed_branch){
            debug_info->jump_risk = 1.0;
        }
    }
    return true;
}

vector<Point2f> Slover::Reprojection(const double &yaw){
    auto sin_yaw = std::sin(yaw);
    auto cos_yaw = std::cos(yaw);
    auto sin_pitch = is_outpost_ ? std::sin(11*PI/12) : std::sin(13*PI/12);
    auto cos_pitch = is_outpost_ ? std::cos(11*PI/12) : std::cos(13*PI/12);
    Eigen::Matrix3d _p_R_armor2world_;
    _p_R_armor2world_ << cos_yaw,   sin_yaw * sin_pitch,   -sin_yaw * cos_pitch,
                               0,             cos_pitch,              sin_pitch,
                         sin_yaw,  -cos_yaw * sin_pitch,    cos_yaw * cos_pitch;
    Eigen::Matrix3d _R_armor2camera = p_R_armor2world_.transpose() * _p_R_armor2world_;
    cv::Vec3d _rvec;
    cv::Mat R_armor2camera_cv;
    cv::eigen2cv(_R_armor2camera, R_armor2camera_cv);
    cv::Rodrigues(R_armor2camera_cv, _rvec);
    std::vector<cv::Point2f> image_points;
    cv::projectPoints(world_points, _rvec, tvec, camera_matrix_,  distort_coeffs_, image_points);
    return image_points;
}
