#ifndef ARMOR_DETECTOR_H
#define ARMOR_DETECTOR_H

#include "ArmorTypes.h"
#include <opencv2/dnn.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <mutex>
#include <cstddef>
#include <memory>

#if defined(AUTO_AIM_TONGJI_VISION_ENABLED)
class TongjiVisionDetector;
#endif
class PeerVisionDetector;

class ArmorDetector {
public:
    struct Profile {
        double find_light_ms = 0.0;
        double find_armor_ms = 0.0;
        double extract_numbers_ms = 0.0;
        double classify_ms = 0.0;
        double visualize_ms = 0.0;
        double total_ms = 0.0;
        std::size_t light_count = 0;
        std::size_t armor_count = 0;
    };

    ArmorDetector(
        const std::string &model_path, const std::string &label_path,
        const double classify_threshold, const int binary_threshold = 180,
        const std::vector<std::string> &ignore_classes = {});

    explicit ArmorDetector(const std::string &tongji_config_path, bool tongji_backend);
    explicit ArmorDetector(const std::string &peer_config_path,
                            const std::string &backend_name);
    ~ArmorDetector();

    // 一体化主接口：灯条检测 → 装甲板匹配 → 数字分类 → 可视化
    Armors Detect(Mat &img, int enemy_color, int armor_mode = 0);
    void SetInputRgb(bool input_rgb);
    void ResetState();
    Profile GetLastProfile() const { return last_profile_; }

private:
    // 找灯条
    LightBlobs FindLight(Mat &src, int enemy_color);
    // 找装甲板
    Armors FindArmor(Mat &src, LightBlobs &light_blobs);
    // 提取数字ROI
    void ExtractNumbers(const Mat &src, Armors &armors);
    // 分类
    void Classify(Armors &armors);
    // 可视化结果
    void VisualizeResult(Mat &src, const Armors &armors);

    // 检测参数
    int enemy_color_;
    int threshold_;

    // 分类参数
    cv::dnn::Net net_;
    std::vector<std::string> class_names_;
    std::vector<std::string> ignore_classes_;
    double classify_threshold_;
    std::mutex mutex_;
    Profile last_profile_;
#if defined(AUTO_AIM_TONGJI_VISION_ENABLED)
    std::unique_ptr<TongjiVisionDetector> tongji_detector_;
#endif
    std::unique_ptr<PeerVisionDetector> peer_detector_;
};

#endif
