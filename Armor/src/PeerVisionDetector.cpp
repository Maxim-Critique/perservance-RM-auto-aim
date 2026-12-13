#include "PeerVisionDetector.h"

#include <opencv2/imgproc.hpp>

#include <chrono>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <utility>

namespace
{
std::string ResolveConfigPath(const std::filesystem::path &base,
                              const std::string &value,
                              const std::string &fallback)
{
    std::filesystem::path path = value.empty() ? fallback : value;
    if (path.is_relative()) path = base / path;
    path = std::filesystem::weakly_canonical(path);
    if (!std::filesystem::is_regular_file(path)) {
        throw std::runtime_error("Peer vision asset does not exist: " + path.string());
    }
    return path.string();
}
}

PeerVisionDetector::PeerVisionDetector(const std::string &config_path)
{
    const auto config = autoaim::Config::load(config_path);
    const auto base = std::filesystem::path(config_path).parent_path();
    auto detector_config = config.detector;
    detector_config.model_path = ResolveConfigPath(
        base, detector_config.model_path, "../model/peer_mlp.onnx");
    detector_config.label_path = ResolveConfigPath(
        base, detector_config.label_path, "../model/peer_label.txt");
    detector_ = std::make_unique<autoaim::Detector>(detector_config);
}

PeerVisionDetector::~PeerVisionDetector() = default;

bool PeerVisionDetector::IsFiniteQuad(
    const std::array<cv::Point2f, 4> &points)
{
    std::vector<cv::Point2f> polygon(points.begin(), points.end());
    for (const auto &point : polygon) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y)) return false;
    }
    return std::abs(cv::contourArea(polygon)) > 1.0 &&
           cv::isContourConvex(polygon);
}

bool PeerVisionDetector::IsAcceptedLabel(const std::string &label,
                                          int armor_mode)
{
    // Keep the same mode policy used by the Tongji adapter and the existing
    // armor path: normal mode excludes non-armor plates; mode 3 is outpost.
    if (armor_mode == 3) return label == "outpost";
    return label != "negative" && label != "outpost" && label != "base";
}

Armors PeerVisionDetector::Detect(cv::Mat &image, int enemy_color,
                                  int armor_mode)
{
    using clock = std::chrono::steady_clock;
    const auto begin = clock::now();
    last_profile_ = Profile{};
    if (!detector_ || image.empty()) return {};

    detector_->setEnemyColor(
        enemy_color == ENEMY_RED ? autoaim::Color::RED : autoaim::Color::BLUE);
    autoaim::DetectorDebug debug;
    cv::Mat bgr_image;
    if (input_rgb_) cv::cvtColor(image, bgr_image, cv::COLOR_RGB2BGR);
    else bgr_image = image;
    const auto detections = detector_->detect(bgr_image, &debug);

    Armors result;
    result.reserve(detections.size());
    for (const auto &detection : detections) {
        const int detected_color = detection.color == autoaim::Color::RED
            ? ENEMY_RED : ENEMY_BLUE;
        if (detected_color != enemy_color ||
            !IsAcceptedLabel(detection.number, armor_mode) ||
            !std::isfinite(detection.confidence) ||
            detection.confidence <= 0.0F ||
            !IsFiniteQuad(detection.corners)) {
            continue;
        }

        std::vector<cv::Point2f> points{
            detection.corners[0], detection.corners[1],
            detection.corners[2], detection.corners[3]};
        const ArmorType type = detection.number == "1"
            ? ArmorType::LARGE
            : (detection.type == autoaim::ArmorType::LARGE
                ? ArmorType::LARGE : ArmorType::SMALL);
        Armor armor(points, type);
        armor.number = detection.number;
        armor.confidence = detection.confidence;
        armor.number_img = detection.number_img;
        result.emplace_back(std::move(armor));
    }

    last_profile_.total_ms = std::chrono::duration<double, std::milli>(
        clock::now() - begin).count();
    last_profile_.light_count = debug.lights.size();
    last_profile_.pair_count = static_cast<std::size_t>(
        std::max(0, debug.pairs_before_classify));
    last_profile_.accepted_count = result.size();
    last_profile_.classify_calls = debug.classify_calls;
    return result;
}

