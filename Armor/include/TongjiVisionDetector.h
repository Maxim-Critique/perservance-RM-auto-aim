#pragma once

#include "ArmorTypes.h"

#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

#include <memory>
#include <cstddef>
#include <string>
#include <vector>

namespace auto_aim
{
class YOLO11;
}

// Vision-only adapter for the Tongji YOLO11/keypoint detector.
//
// This class deliberately stops at image-space armor observations.  It does
// not import Tongji's tracker, target model, PnP solver, planner, or control
// code; the existing project owns all of those stages.
class TongjiVisionDetector
{
public:
    struct Profile
    {
        double preprocess_ms = 0.0;
        double inference_ms = 0.0;
        double postprocess_ms = 0.0;
        double total_ms = 0.0;
        std::size_t raw_candidate_count = 0;
        std::size_t accepted_count = 0;
    };

    explicit TongjiVisionDetector(const std::string &config_path);
    ~TongjiVisionDetector();

    Armors Detect(
        const cv::Mat &image,
        int enemy_color,
        int armor_mode,
        int frame_count = -1);

    void SetInputRgb(bool input_rgb) { input_rgb_ = input_rgb; }

    const Profile &GetLastProfile() const { return last_profile_; }

private:
    static std::string ArmorNameToLegacy(int name);
    static bool IsFiniteQuad(const std::vector<cv::Point2f> &points);

    YAML::Node config_;
    std::unique_ptr<auto_aim::YOLO11> yolo11_;
    bool input_rgb_ = false;
    Profile last_profile_;
};

