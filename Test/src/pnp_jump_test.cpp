#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "ArmorDetector.h"
#include "ArmorPlanner.h"
#include "ArmorSolver.h"
#include "ArmorTarget.h"
#include "Base.h"
#include "exiter.hpp"
#include "hikrobot.hpp"
#include "math_tools.hpp"

namespace
{
constexpr int WINDOW_WIDTH = 1000;
constexpr int WINDOW_HEIGHT = 800;
constexpr double TRACK_TIMEOUT_S = 0.5;

struct Options
{
    int enemy_color = ENEMY_BLUE;
    std::string vid_pid = "2bdf:0001";
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double exposure_us = -1.0;
    double pnp_band_px = -1.0;
    bool legacy_nearest = false;
};

struct SolvedArmor
{
    Armor armor;
    PnPDebugInfo debug;
};

struct PlannerSnapshot
{
    bool valid = false;
    double observed_los_yaw = 0.0;
    double model_observation_error_m = 0.0;
    Gimbal_Angle command{};
    ArmorPlanDebugInfo selection;
};

double WrappedDegrees(double angle)
{
    return tools::R2D(_std_radian(angle));
}

void PrintUsage(const char *program)
{
    std::cout
        << "Usage: " << program << " [options]\n"
        << "  --color blue|red       Enemy armor color (default: blue)\n"
        << "  --vid-pid xxxx:xxxx    HikRobot USB VID:PID (default: 2bdf:0001)\n"
        << "  --yaw DEG              Fixed gimbal yaw for this bench test\n"
        << "  --pitch DEG            Fixed gimbal pitch for this bench test\n"
        << "  --roll DEG             Fixed gimbal roll for this bench test\n"
        << "  --exposure US          Override Camera.exposure_armor\n"
        << "  --pnp-band PX          Override PnP yaw continuity band\n"
        << "  --legacy-nearest       Use the old nearest-model-plate planner\n"
        << "  -h, --help             Show this help\n";
}

Options ParseOptions(int argc, char **argv)
{
    Options options;
    for(int i = 1; i < argc; ++i){
        const std::string arg = argv[i];
        auto require_value = [&](const std::string &name) -> std::string {
            if(i + 1 >= argc){
                throw std::runtime_error("Missing value for " + name);
            }
            return argv[++i];
        };

        if(arg == "-h" || arg == "--help"){
            PrintUsage(argv[0]);
            std::exit(0);
        }else if(arg == "--color"){
            const std::string value = require_value(arg);
            if(value == "blue") options.enemy_color = ENEMY_BLUE;
            else if(value == "red") options.enemy_color = ENEMY_RED;
            else throw std::runtime_error("--color must be blue or red");
        }else if(arg == "--vid-pid"){
            options.vid_pid = require_value(arg);
        }else if(arg == "--yaw"){
            options.yaw_deg = std::stod(require_value(arg));
        }else if(arg == "--pitch"){
            options.pitch_deg = std::stod(require_value(arg));
        }else if(arg == "--roll"){
            options.roll_deg = std::stod(require_value(arg));
        }else if(arg == "--exposure"){
            options.exposure_us = std::stod(require_value(arg));
        }else if(arg == "--pnp-band"){
            options.pnp_band_px = std::stod(require_value(arg));
            if(!std::isfinite(options.pnp_band_px) ||
               options.pnp_band_px <= 0.0){
                throw std::runtime_error("--pnp-band must be positive");
            }
        }else if(arg == "--legacy-nearest"){
            options.legacy_nearest = true;
        }else{
            throw std::runtime_error("Unknown option: " + arg);
        }
    }
    return options;
}

void DrawQuad(
    cv::Mat &image, const std::vector<cv::Point2f> &points,
    const cv::Scalar &color, int thickness)
{
    if(points.size() < 4) return;
    for(size_t i = 0; i < 4; ++i){
        cv::line(image, points[i], points[(i + 1) % 4], color, thickness,
                 cv::LINE_AA);
        cv::circle(image, points[i], 3, color, cv::FILLED, cv::LINE_AA);
    }
}

void DrawRiskOverlay(cv::Mat &image, const SolvedArmor &solved)
{
    DrawQuad(image, solved.armor.points, cv::Scalar(0, 0, 255), 2);
    DrawQuad(
        image, solved.debug.raw_reprojection_points,
        cv::Scalar(255, 255, 0), 2);
    DrawQuad(image, solved.armor.re_points, cv::Scalar(0, 255, 0), 2);

    if(solved.armor.points.size() < 4) return;
    const cv::Point text_origin(
        static_cast<int>(solved.armor.points[1].x),
        std::max(20, static_cast<int>(solved.armor.points[1].y) - 12));
    const std::string state = solved.debug.continuity_changed_branch
        ? "SUPPRESSED"
        : (solved.debug.ambiguous ? "AMBIGUOUS" : "LOW RISK");
    const bool high_risk = solved.debug.continuity_changed_branch ||
        solved.debug.ambiguous;
    cv::putText(
        image,
        cv::format("ID:%s %s %.0f%%", solved.armor.number.c_str(),
                   state.c_str(), solved.debug.jump_risk * 100.0),
        text_origin, cv::FONT_HERSHEY_SIMPLEX, 0.65,
        high_risk ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 255, 0),
        2, cv::LINE_AA);
}

void BlitFit(const cv::Mat &source, cv::Mat &canvas, const cv::Rect &area)
{
    cv::rectangle(canvas, area, cv::Scalar(15, 15, 15), cv::FILLED);
    if(source.empty()) return;

    const double scale = std::min(
        static_cast<double>(area.width) / source.cols,
        static_cast<double>(area.height) / source.rows);
    const cv::Size size(
        std::max(1, static_cast<int>(source.cols * scale)),
        std::max(1, static_cast<int>(source.rows * scale)));
    cv::Mat resized;
    cv::resize(source, resized, size, 0.0, 0.0, cv::INTER_AREA);
    const cv::Rect destination(
        area.x + (area.width - size.width) / 2,
        area.y + (area.height - size.height) / 2,
        size.width, size.height);
    resized.copyTo(canvas(destination));
}

void PutLine(
    cv::Mat &canvas, const std::string &text, int x, int &y,
    const cv::Scalar &color = cv::Scalar(225, 225, 225),
    double scale = 0.47)
{
    cv::putText(canvas, text, cv::Point(x, y), cv::FONT_HERSHEY_SIMPLEX,
                scale, color, 1, cv::LINE_AA);
    y += 20;
}

void DrawErrorPlot(
    cv::Mat &canvas, const cv::Rect &area, const PnPDebugInfo *debug)
{
    cv::rectangle(canvas, area, cv::Scalar(32, 32, 32), cv::FILLED);
    cv::rectangle(canvas, area, cv::Scalar(90, 90, 90), 1);
    cv::putText(canvas, "Yaw mean reprojection-error curve", cv::Point(area.x + 10, area.y + 20),
                cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(230, 230, 230),
                1, cv::LINE_AA);

    if(!debug || !debug->valid || debug->candidate_relative_yaws.empty()){
        cv::putText(canvas, "No valid armor PnP", cv::Point(area.x + 80, area.y + area.height / 2),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(150, 150, 150),
                    1, cv::LINE_AA);
        return;
    }

    const cv::Rect graph(
        area.x + 45, area.y + 35, area.width - 60, area.height - 78);
    cv::rectangle(canvas, graph, cv::Scalar(65, 65, 65), 1);

    const double x_min = debug->candidate_relative_yaws.front();
    const double x_max = debug->candidate_relative_yaws.back();
    const double y_min = debug->minimum_error;
    const double y_max = y_min + std::max(1.6, debug->error_band * 4.0);
    auto map_point = [&](double yaw, double error) {
        const double x_ratio = (yaw - x_min) / std::max(1e-9, x_max - x_min);
        const double clipped_error = std::clamp(error, y_min, y_max);
        const double y_ratio = (clipped_error - y_min) / (y_max - y_min);
        return cv::Point(
            graph.x + static_cast<int>(x_ratio * graph.width),
            graph.y + graph.height - static_cast<int>(y_ratio * graph.height));
    };

    const int band_y = map_point(x_min, y_min + debug->error_band).y;
    cv::line(canvas, cv::Point(graph.x, band_y),
             cv::Point(graph.x + graph.width, band_y),
             cv::Scalar(0, 165, 255), 1, cv::LINE_AA);

    std::vector<cv::Point> curve;
    curve.reserve(debug->candidate_relative_yaws.size());
    for(size_t i = 0; i < debug->candidate_relative_yaws.size(); ++i){
        curve.push_back(map_point(
            debug->candidate_relative_yaws[i], debug->candidate_errors[i]));
    }
    if(curve.size() >= 2){
        const std::vector<std::vector<cv::Point>> curves{curve};
        cv::polylines(canvas, curves, false, cv::Scalar(220, 220, 220),
                      1, cv::LINE_AA);
    }

    auto draw_marker = [&](double yaw, double error, const cv::Scalar &color) {
        const cv::Point point = map_point(yaw, error);
        cv::circle(canvas, point, 5, color, cv::FILLED, cv::LINE_AA);
    };
    draw_marker(
        debug->raw_relative_yaw, debug->minimum_error,
        cv::Scalar(0, 0, 255));
    draw_marker(
        debug->selected_relative_yaw, debug->selected_error,
        cv::Scalar(0, 255, 0));
    if(debug->has_alternative){
        draw_marker(
            debug->alternative_relative_yaw, debug->alternative_error,
            cv::Scalar(0, 165, 255));
    }

    if(debug->has_reference){
        const double yaw_origin =
            debug->raw_absolute_yaw - debug->raw_relative_yaw;
        const double reference_relative =
            _std_radian(debug->reference_yaw - yaw_origin);
        if(reference_relative >= x_min && reference_relative <= x_max){
            const int x = map_point(reference_relative, y_min).x;
            cv::line(canvas, cv::Point(x, graph.y),
                     cv::Point(x, graph.y + graph.height),
                     cv::Scalar(255, 100, 40), 1, cv::LINE_AA);
        }
    }

    cv::putText(canvas, "-70", cv::Point(graph.x - 8, graph.y + graph.height + 18),
                cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(180, 180, 180), 1);
    cv::putText(canvas, "yaw deg", cv::Point(graph.x + graph.width / 2 - 25, graph.y + graph.height + 18),
                cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(180, 180, 180), 1);
    cv::putText(canvas, "+69", cv::Point(graph.x + graph.width - 22, graph.y + graph.height + 18),
                cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(180, 180, 180), 1);
    cv::putText(canvas, cv::format("min %.3f", y_min),
                cv::Point(graph.x + 3, graph.y + graph.height - 5),
                cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(180, 180, 180), 1);
    cv::putText(canvas, "red raw  green selected  orange alternative",
                cv::Point(area.x + 15, area.y + area.height - 12),
                cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(180, 180, 180), 1);
}

cv::Mat BuildDashboard(
    const cv::Mat &raw, const cv::Mat &recognized,
    const SolvedArmor *risk, const PlannerSnapshot *plan,
    int detection_count, int enemy_color,
    uint64_t frame_index, double fps)
{
    cv::Mat canvas(
        cv::Size(WINDOW_WIDTH, WINDOW_HEIGHT), CV_8UC3,
        cv::Scalar(22, 22, 22));
    cv::putText(canvas, "RAW CAMERA", cv::Point(12, 19),
                cv::FONT_HERSHEY_SIMPLEX, 0.52, cv::Scalar(220, 220, 220), 1,
                cv::LINE_AA);
    cv::putText(canvas, "DETECTION + PNP", cv::Point(512, 19),
                cv::FONT_HERSHEY_SIMPLEX, 0.52, cv::Scalar(220, 220, 220), 1,
                cv::LINE_AA);
    BlitFit(raw, canvas, cv::Rect(0, 25, 500, 375));
    BlitFit(recognized, canvas, cv::Rect(500, 25, 500, 375));
    cv::line(canvas, cv::Point(0, 400), cv::Point(1000, 400),
             cv::Scalar(90, 90, 90), 1);

    int y = 425;
    PutLine(
        canvas,
        cv::format("Frame:%llu  FPS:%.1f  detected:%d  enemy:%s",
                   static_cast<unsigned long long>(frame_index), fps,
                   detection_count,
                   enemy_color == ENEMY_BLUE ? "BLUE" : "RED"),
        15, y, cv::Scalar(255, 255, 255), 0.50);

    if(!risk){
        PutLine(canvas, "No classified armor. Point both light bars at the camera.",
                15, y, cv::Scalar(0, 180, 255), 0.50);
        PutLine(canvas, "Controls: Q/ESC quit | C color | R reset tracker",
                15, y, cv::Scalar(170, 170, 170));
        DrawErrorPlot(canvas, cv::Rect(540, 420, 440, 355), nullptr);
        return canvas;
    }

    const auto &armor = risk->armor;
    const auto &debug = risk->debug;
    const std::string risk_state = debug.continuity_changed_branch
        ? "SUPPRESSED BRANCH CHANGE"
        : (debug.ambiguous ? "AMBIGUOUS" : "LOW");
    const bool high_risk =
        debug.continuity_changed_branch || debug.ambiguous;
    PutLine(
        canvas,
        cv::format("Most likely jump: %s  risk:%.0f%%",
                   risk_state.c_str(), debug.jump_risk * 100.0),
        15, y,
        high_risk ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 220, 0),
        0.52);
    PutLine(
        canvas,
        cv::format("ID:%s  confidence:%.3f  type:%s",
                   armor.number.c_str(), armor.confidence,
                   armor.type == ArmorType::LARGE ? "large" : "small"),
        15, y);
    PutLine(
        canvas,
        cv::format("raw yaw:%7.2f deg  min error:%8.4f px(mean)",
                   WrappedDegrees(debug.raw_absolute_yaw),
                   debug.minimum_error),
        15, y, cv::Scalar(80, 120, 255));
    PutLine(
        canvas,
        cv::format("selected:%7.2f deg  selected error:%8.4f px(mean)",
                   WrappedDegrees(debug.selected_absolute_yaw),
                   debug.selected_error),
        15, y, cv::Scalar(80, 255, 80));
    if(debug.has_reference){
        PutLine(
            canvas,
            cv::format("reference:%7.2f deg  position match:%.3f m",
                       WrappedDegrees(debug.reference_yaw),
                       debug.reference_position_distance),
            15, y, cv::Scalar(255, 160, 80));
    }else{
        PutLine(canvas, "reference: N/A (first frame, timeout, or EKF lost)",
                15, y, cv::Scalar(150, 150, 150));
    }
    if(debug.has_alternative){
        PutLine(
            canvas,
            cv::format("alternative rel:%6.1f deg  dErr:%.4f  separation:%.1f deg",
                       tools::R2D(debug.alternative_relative_yaw),
                       debug.alternative_error_delta,
                       tools::R2D(debug.alternative_yaw_separation)),
            15, y, cv::Scalar(0, 190, 255), 0.44);
    }else{
        PutLine(canvas, "alternative local minimum: none", 15, y,
                cv::Scalar(150, 150, 150));
    }
    PutLine(
        canvas,
        cv::format("candidate band: mean error <= min + %.2f px, count:%d",
                   debug.error_band, debug.candidates_in_band),
        15, y);
    if(plan && plan->valid){
        const auto &selection = plan->selection;
        PutLine(
            canvas,
            cv::format("LOS yaw:%7.2f  target:%7.2f  manage:%7.2f deg",
                       WrappedDegrees(plan->observed_los_yaw),
                       WrappedDegrees(plan->command.target_yaw),
                       WrappedDegrees(plan->command.manage_yaw)),
            15, y, cv::Scalar(255, 210, 80), 0.43);
        PutLine(
            canvas,
            cv::format("plan-LOS:%+6.2f deg  plate:%d matched:%s legacy:%d",
                       WrappedDegrees(
                           plan->command.manage_yaw -
                           plan->observed_los_yaw),
                       selection.selected_index,
                       selection.used_matched_armor ? "YES" : "NO",
                       selection.legacy_nearest_index),
            15, y, cv::Scalar(255, 210, 80), 0.43);
        PutLine(
            canvas,
            cv::format("ballistic:%s",
                       selection.ballistic_solvable ? "SOLVABLE"
                                                    : "FALLBACK (NO FIRE)"),
            15, y,
            selection.ballistic_solvable ? cv::Scalar(80, 220, 80)
                                         : cv::Scalar(0, 165, 255),
            0.43);
        PutLine(
            canvas,
            cv::format("model-observation:%.3f m  legacy offset:%.3f m",
                       plan->model_observation_error_m,
                       selection.selection_offset_m),
            15, y, cv::Scalar(255, 210, 80), 0.43);
    }else{
        PutLine(
            canvas,
            cv::format("PnP rvec   : %7.3f %7.3f %7.3f rad",
                       debug.rotation_vector.x(), debug.rotation_vector.y(),
                       debug.rotation_vector.z()),
            15, y);
        PutLine(canvas, "Planner: waiting for a tracked model", 15, y,
                cv::Scalar(150, 150, 150), 0.43);
        PutLine(canvas, "Planner command is not sent in this bench test", 15, y,
                cv::Scalar(150, 150, 150), 0.43);
    }
    PutLine(
        canvas,
        cv::format("PnP tvec   : %7.3f %7.3f %7.3f m",
                   debug.camera_pose.x(), debug.camera_pose.y(),
                   debug.camera_pose.z()),
        15, y);
    PutLine(
        canvas,
        cv::format("gimbal xyz : %7.3f %7.3f %7.3f m",
                   debug.gimbal_pose.x(), debug.gimbal_pose.y(),
                   debug.gimbal_pose.z()),
        15, y);
    PutLine(
        canvas,
        cv::format("world xyz  : %7.3f %7.3f %7.3f m",
                   debug.world_pose.x(), debug.world_pose.y(),
                   debug.world_pose.z()),
        15, y);
    PutLine(canvas, "overlay: red observed | cyan raw PnP | green selected",
            15, y, cv::Scalar(180, 180, 180), 0.41);
    PutLine(canvas, "Controls: Q/ESC quit | C color | R reset tracker",
            15, y, cv::Scalar(180, 180, 180), 0.41);

    DrawErrorPlot(canvas, cv::Rect(540, 420, 440, 355), &debug);
    return canvas;
}

int SelectMostLikelyJump(const std::vector<SolvedArmor> &solved)
{
    if(solved.empty()) return -1;
    int best = 0;
    for(size_t i = 1; i < solved.size(); ++i){
        const auto &candidate = solved[i].debug;
        const auto &current = solved[best].debug;
        const bool candidate_is_better =
            (candidate.continuity_changed_branch !=
                 current.continuity_changed_branch)
                ? candidate.continuity_changed_branch
                : ((candidate.ambiguous != current.ambiguous)
                    ? candidate.ambiguous
                    : (candidate.jump_risk > current.jump_risk + 1e-9 ||
                       (std::abs(candidate.jump_risk - current.jump_risk) <
                            1e-9 &&
                        candidate.minimum_error < current.minimum_error)));
        if(candidate_is_better){
            best = static_cast<int>(i);
        }
    }
    return best;
}
}  // namespace

int main(int argc, char **argv)
{
    try{
        Options options = ParseOptions(argc, argv);
        const YAML::Node yaml = YAML::LoadFile(YamlPath);
        const double exposure = options.exposure_us > 0.0
            ? options.exposure_us
            : yaml["Camera"]["exposure_armor"].as<double>();
        const std::filesystem::path project_root =
            std::filesystem::path(YamlPath).parent_path();

        io::HikRobot camera(exposure, 0.0, options.vid_pid);
        ArmorDetector detector(
            (project_root / "model/mlp.onnx").string(),
            (project_root / "model/label.txt").string(),
            0.7, 180,
            std::vector<std::string>{"negative", "outpost", "base"});
        Slover solver;
        Planner planner;
        if(options.pnp_band_px > 0.0){
            solver.SetYawErrorBand(options.pnp_band_px);
        }
        if(options.legacy_nearest){
            planner.SetPreferTrackedArmor(false);
        }
        tools::Exiter exiter;

        std::unique_ptr<Aim> tracker;
        time_point last_target_time;
        bool has_last_target_time = false;
        time_point last_frame_time;
        bool has_last_frame_time = false;
        time_point last_console_report;
        bool has_console_report = false;
        double fps = 0.0;
        uint64_t frame_index = 0;

        cv::namedWindow("PnP Jump Test", cv::WINDOW_NORMAL);
        cv::resizeWindow("PnP Jump Test", WINDOW_WIDTH, WINDOW_HEIGHT);

        while(!exiter.exit()){
            cv::Mat frame;
            time_point timestamp;
            camera.Query(frame, timestamp);
            if(frame.empty()) continue;
            ++frame_index;

            if(has_last_frame_time){
                const double frame_dt =
                    std::chrono::duration<double>(timestamp - last_frame_time).count();
                if(frame_dt > 1e-6){
                    const double instant_fps = 1.0 / frame_dt;
                    fps = fps <= 0.0 ? instant_fps
                                     : fps * 0.90 + instant_fps * 0.10;
                }
            }
            last_frame_time = timestamp;
            has_last_frame_time = true;

            cv::Mat raw = frame.clone();
            cv::Mat recognized = frame.clone();
            Armors detections = detector.Detect(recognized, options.enemy_color);

            Data_Save status{};
            status.timestamp = timestamp;
            status.camera_yaw_angle = tools::D2R(options.yaw_deg);
            status.camera_pitch_angle = tools::D2R(options.pitch_deg);
            status.camera_roll_angle = tools::D2R(options.roll_deg);
            status.raw_camera_yaw_angle = status.camera_yaw_angle;
            status.raw_camera_pitch_angle = status.camera_pitch_angle;
            status.armor_or_buff = 0;
            status.color = options.enemy_color;
            solver.UpdateStatus(status);

            double target_dt = 0.0;
            if(tracker && has_last_target_time){
                target_dt = std::chrono::duration<double>(
                    timestamp - last_target_time).count();
                if(target_dt > TRACK_TIMEOUT_S){
                    tracker.reset();
                    has_last_target_time = false;
                    target_dt = 0.0;
                }
            }

            Armors reference_armors;
            if(tracker && tracker->m_model_observer &&
               !tracker->m_model_observer->is_lost){
                auto reference_model = tracker->createModel(tracker->target_state);
                reference_armors = reference_model->GetArmors(
                    std::max(0.0, target_dt));
            }

            std::vector<SolvedArmor> solved;
            solved.reserve(detections.size());
            for(auto armor : detections){
                PnPDebugInfo debug;
                if(solver.Solve(armor, reference_armors, &debug) &&
                   debug.valid){
                    solved.push_back({armor, std::move(debug)});
                }
            }

            const int risk_index = SelectMostLikelyJump(solved);
            SolvedArmor *risk =
                risk_index >= 0 ? &solved[static_cast<size_t>(risk_index)]
                                : nullptr;
            if(risk){
                DrawRiskOverlay(recognized, *risk);
            }

            PlannerSnapshot plan_snapshot;
            Armors observations_for_plan;
            if(!solved.empty()){
                if(!tracker){
                    const int init_index = risk_index >= 0 ? risk_index : 0;
                    tracker = std::make_unique<Aim>(
                        solved[static_cast<size_t>(init_index)].armor);
                    observations_for_plan.push_back(
                        solved[static_cast<size_t>(init_index)].armor);
                    last_target_time = timestamp;
                    has_last_target_time = true;
                }else{
                    Armors tracked_armors;
                    for(const auto &entry : solved){
                        if(entry.armor.number == tracker->aim_id &&
                           entry.armor.gim_pose.norm() < 12.0){
                            tracked_armors.push_back(entry.armor);
                            if(tracked_armors.size() >= 2) break;
                        }
                    }
                    if(!tracked_armors.empty()){
                        double update_dt = std::max(0.0, target_dt);
                        tracker->Resolve(tracked_armors, update_dt);
                        observations_for_plan = tracked_armors;
                        last_target_time = timestamp;
                        has_last_target_time = true;
                    }
                }
            }

            if(tracker && !observations_for_plan.empty() &&
               tracker->m_model_observer &&
               !tracker->m_model_observer->is_lost){
                auto model = tracker->createModel(tracker->target_state);
                plan_snapshot.command = planner.TrajectoryPlanning(model);
                plan_snapshot.selection = planner.GetDebugInfo();
                const Armors current_model_armors = model->GetArmors(0.0);
                const int selected = plan_snapshot.selection.selected_index;
                if(selected >= 0 &&
                   selected < static_cast<int>(current_model_armors.size())){
                    const Armor &selected_model = current_model_armors[
                        static_cast<size_t>(selected)];
                    const auto observed = std::min_element(
                        observations_for_plan.begin(),
                        observations_for_plan.end(),
                        [&](const Armor &lhs, const Armor &rhs) {
                            return (lhs.abs_pose - selected_model.abs_pose)
                                       .squaredNorm() <
                                   (rhs.abs_pose - selected_model.abs_pose)
                                       .squaredNorm();
                        });
                    plan_snapshot.observed_los_yaw = std::atan2(
                        observed->abs_pose.y(), observed->abs_pose.x());
                    plan_snapshot.model_observation_error_m =
                        (selected_model.abs_pose - observed->abs_pose).norm();
                    plan_snapshot.valid = true;
                }
            }

            const bool important_pnp_event = risk &&
                (risk->debug.ambiguous ||
                 risk->debug.continuity_changed_branch);
            if(plan_snapshot.valid || important_pnp_event){
                const bool report_now = !has_console_report ||
                    std::chrono::duration<double>(
                        timestamp - last_console_report).count() >= 0.5;
                if(report_now){
                    if(plan_snapshot.valid){
                        const auto &selection = plan_snapshot.selection;
                        std::cout << std::fixed << std::setprecision(3)
                                  << "[PLAN] frame=" << frame_index
                                  << " los_deg="
                                  << WrappedDegrees(
                                         plan_snapshot.observed_los_yaw)
                                  << " command_deg="
                                  << WrappedDegrees(
                                         plan_snapshot.command.manage_yaw)
                                  << " delta_deg="
                                  << WrappedDegrees(
                                         plan_snapshot.command.manage_yaw -
                                         plan_snapshot.observed_los_yaw)
                                  << " selected="
                                  << selection.selected_index
                                  << " matched="
                                  << selection.used_matched_armor
                                  << " legacy="
                                  << selection.legacy_nearest_index
                                  << " model_obs_m="
                                  << plan_snapshot.model_observation_error_m
                                  << " legacy_offset_m="
                                  << selection.selection_offset_m
                                  << std::endl;
                    }
                    if(important_pnp_event){
                        std::cout << std::fixed << std::setprecision(3)
                                  << (risk->debug.continuity_changed_branch
                                          ? "[SUPPRESSED] "
                                          : "[JUMP_RISK] ")
                                  << "frame=" << frame_index
                                  << " id=" << risk->armor.number
                                  << " risk=" << risk->debug.jump_risk
                                  << " raw_yaw="
                                  << WrappedDegrees(
                                         risk->debug.raw_absolute_yaw)
                                  << " selected_yaw="
                                  << WrappedDegrees(
                                         risk->debug.selected_absolute_yaw)
                                  << " alt_dErr="
                                  << risk->debug.alternative_error_delta
                                  << " separation_deg="
                                  << tools::R2D(
                                         risk->debug.alternative_yaw_separation)
                                  << std::endl;
                    }
                    last_console_report = timestamp;
                    has_console_report = true;
                }
            }

            cv::Mat dashboard = BuildDashboard(
                raw, recognized, risk,
                plan_snapshot.valid ? &plan_snapshot : nullptr,
                static_cast<int>(detections.size()), options.enemy_color,
                frame_index, fps);
            cv::imshow("PnP Jump Test", dashboard);
            const int key = cv::waitKey(1) & 0xff;
            if(key == 27 || key == 'q' || key == 'Q') break;
            if(key == 'c' || key == 'C'){
                options.enemy_color = options.enemy_color == ENEMY_BLUE
                    ? ENEMY_RED : ENEMY_BLUE;
                tracker.reset();
                has_last_target_time = false;
            }
            if(key == 'r' || key == 'R'){
                tracker.reset();
                has_last_target_time = false;
            }
        }

        cv::destroyAllWindows();
        return 0;
    }catch(const std::exception &error){
        std::cerr << "PnP jump test failed: " << error.what() << std::endl;
        return 1;
    }
}
