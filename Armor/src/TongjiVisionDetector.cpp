#include "TongjiVisionDetector.h"

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/yolos/yolo11.hpp"

#include <opencv2/imgproc.hpp>

#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <utility>

namespace
{
std::string ResolveModelPath(const YAML::Node &config, const std::filesystem::path &base)
{
    if (!config || !config.IsScalar()) {
        throw std::invalid_argument("Tongji vision config is missing yolo11_model_path");
    }
    std::filesystem::path path(config.as<std::string>());
    if (path.is_relative()) path = base / path;
    path = std::filesystem::weakly_canonical(path);
    if (!std::filesystem::is_regular_file(path)) {
        throw std::runtime_error("Tongji YOLO11 model does not exist: " + path.string());
    }
    return path.string();
}
}

TongjiVisionDetector::TongjiVisionDetector(const std::string &config_path)
{
    const std::filesystem::path config_file =
        std::filesystem::weakly_canonical(std::filesystem::path(config_path));
    config_ = YAML::LoadFile(config_file.string());

    const auto yolo_name = config_["yolo_name"].as<std::string>("yolo11");
    if (yolo_name != "yolo11") {
        throw std::invalid_argument(
            "TongjiVisionDetector only supports yolo11, got: " + yolo_name);
    }
    config_["yolo11_model_path"] = ResolveModelPath(
        config_["yolo11_model_path"], config_file.parent_path());
    input_rgb_ = config_["input_rgb"].as<bool>(false);

    // debug=false prevents the vendor detector from opening its own GUI.
    yolo11_ = std::make_unique<auto_aim::YOLO11>(config_, false);
}

TongjiVisionDetector::~TongjiVisionDetector() = default;

std::string TongjiVisionDetector::ArmorNameToLegacy(int name)
{
    switch (static_cast<auto_aim::ArmorName>(name)) {
    case auto_aim::one: return "1";
    case auto_aim::two: return "2";
    case auto_aim::three: return "3";
    case auto_aim::four: return "4";
    case auto_aim::five: return "5";
    case auto_aim::sentry: return "sentry";
    case auto_aim::outpost: return "outpost";
    case auto_aim::base: return "base";
    case auto_aim::not_armor: break;
    }
    return {};
}

bool TongjiVisionDetector::IsFiniteQuad(const std::vector<cv::Point2f> &points)
{
    if (points.size() != 4) return false;
    for (const auto &point : points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y)) return false;
    }
    return std::abs(cv::contourArea(points)) > 1.0 && cv::isContourConvex(points);
}

Armors TongjiVisionDetector::Detect(
    const cv::Mat &image, int enemy_color, int armor_mode, int frame_count)
{
    last_profile_ = Profile{};
    if (image.empty()) return {};

    cv::Mat bgr_image;
    if (input_rgb_) cv::cvtColor(image, bgr_image, cv::COLOR_RGB2BGR);
    else bgr_image = image;

    const auto detections = yolo11_->detect(bgr_image, frame_count);
    const auto &vendor_profile = yolo11_->last_profile();
    last_profile_.preprocess_ms = vendor_profile.preprocess_ms;
    last_profile_.inference_ms = vendor_profile.inference_ms;
    last_profile_.postprocess_ms = vendor_profile.postprocess_ms;
    last_profile_.total_ms = vendor_profile.total_ms;
    last_profile_.raw_candidate_count = detections.size();

    Armors result;
    result.reserve(detections.size());
    for (const auto &detection : detections) {
        // Tongji's class table is color-aware.  Do not let the other team's
        // color enter the current PnP/EKF pipeline.
        const int detected_color = detection.color == auto_aim::blue ? ENEMY_BLUE :
            detection.color == auto_aim::red ? ENEMY_RED : -1;
        if (detected_color != enemy_color) continue;

        const std::string name = ArmorNameToLegacy(static_cast<int>(detection.name));
        if (name.empty()) continue;

        // Match the existing A-side mode policy: normal armor mode excludes
        // outpost/base; outpost mode accepts only an outpost plate.
        if (armor_mode == 3) {
            if (name != "outpost") continue;
        } else if (name == "outpost" || name == "base") {
            continue;
        }

        if (detection.confidence <= 0.0 || !IsFiniteQuad(detection.points)) continue;

        // Tongji order is TL, TR, BR, BL.  The existing PnP order is
        // BL, TL, TR, BR, so preserve that contract at the adapter boundary.
        std::vector<cv::Point2f> points{
            detection.points[3], detection.points[0],
            detection.points[1], detection.points[2]};
        // Tongji's 38-class table encodes hero/"1" as small for network
        // training, while the current PnP model uses the physical large
        // hero plate dimensions.  Preserve the historical adapter rule.
        ArmorType mapped_type = detection.type == auto_aim::big
            ? ArmorType::LARGE : ArmorType::SMALL;
        if (name == "1") mapped_type = ArmorType::LARGE;
        Armor armor(points, mapped_type);
        armor.number = name;
        armor.confidence = static_cast<float>(detection.confidence);
        result.emplace_back(std::move(armor));
    }
    last_profile_.accepted_count = result.size();
    return result;
}

