#pragma once

#include "ArmorTypes.h"

#include <cstddef>
#include <memory>
#include <string>

#include "autoaim/detector.hpp"

// Adapter for the imported Kisketch/rm_vision_aim detector.
//
// The imported detector stops at image-space armor observations.  This adapter
// deliberately converts those observations into the project's existing Armor
// type so PnP, EKF, planning, and the serial protocol remain unchanged.
class PeerVisionDetector
{
public:
    struct Profile
    {
        double total_ms = 0.0;
        std::size_t light_count = 0;
        std::size_t pair_count = 0;
        std::size_t accepted_count = 0;
        int classify_calls = 0;
    };

    explicit PeerVisionDetector(const std::string &config_path);
    ~PeerVisionDetector();

    Armors Detect(cv::Mat &image, int enemy_color, int armor_mode = 0);
    void SetInputRgb(bool input_rgb) { input_rgb_ = input_rgb; }
    void ResetState() { if (detector_) detector_->resetTemplate(); }
    const Profile &GetLastProfile() const { return last_profile_; }

private:
    static bool IsFiniteQuad(const std::array<cv::Point2f, 4> &points);
    static bool IsAcceptedLabel(const std::string &label, int armor_mode);

    std::unique_ptr<autoaim::Detector> detector_;
    bool input_rgb_ = false;
    Profile last_profile_;
};

