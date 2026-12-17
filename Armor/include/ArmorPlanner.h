#ifndef ARMOR_PLANNER_H
#define ARMOR_PLANNER_H

#include <Eigen/Dense>
#include <iostream>
#include <memory>
#include <vector>
#include "ArmorPredictor.h"
#include "trajectory.hpp"
#include "Base.h"

struct ArmorPlanDebugInfo
{
    bool valid = false;
    bool used_matched_armor = false;
    bool ballistic_solvable = false;
    int preferred_index = -1;
    int selected_index = -1;
    int legacy_nearest_index = -1;
    double selected_x = 0.0;
    double selected_y = 0.0;
    double selected_z = 0.0;
    double selected_yaw = 0.0;
    // Radial/plate orientation of the selected synthetic armor at hit time.
    // This is distinct from selected_yaw, which is only the center azimuth.
    double selected_predict_yaw = 0.0;
    double hit_time_s = 0.0;
    double legacy_nearest_yaw = 0.0;
    double selection_offset_m = 0.0;
};

class Planner
{
public:
    Planner();
    Gimbal_Angle TrajectoryPlanning(std::shared_ptr<KinematicModel> model);
    const ArmorPlanDebugInfo &GetDebugInfo() const { return debug_info; }
    void SetPreferTrackedArmor(bool enabled) { prefer_tracked_armor = enabled; }
private:

    void GetTurn();
    // 获取轨迹
    void GetPath();
    // 获取多项式
    void GetFPolynomial();
    // 封装选择多项式和计算云台角度的逻辑
    Gimbal_Angle ComputeGimbalAngle();
    // 工具函数获取Yaw
    double GetGimbalYaw(double time);
    // 获取符合条件的多项式
    Eigen::VectorXd GetPolynomial(int extremum);
    // 工具函数获取具体多项式
    Eigen::VectorXd ComputeQuinticPoly(const Path_Point& start, const Path_Point& end);
    // 工具函数多项式代入时间
    Path_Point EvalPolyAtT(const Eigen::VectorXd& poly, double t);
    // 工具函数多项式是否满足加速度要求
    bool CheckAccelConstraint(const Eigen::VectorXd& poly, double t0, double t1);
    // 工具函数获取飞行时间和pitch
    tools::Trajectory GetTrajectory(double time);
    Armor SelectArmor(
        double time, int *selected_index = nullptr,
        int *nearest_index = nullptr, bool *used_preferred = nullptr);
    // 工具函数获取极值点
    void FindExtremumPoints();
    double hit_time;                          // 集中时间（飞行+预测）
    double predict_time;                      // 预测时间（手调）
    double max_yaw_acc;                       // 最大角加速度
    int left_extremum;                        // 左边极值点
    int right_extremum;                       // 右边极值点
    std::shared_ptr<KinematicModel> m_status; // 系统预测
    std::vector<Path_Point> path;             // 轨迹序列
    bool prefer_tracked_armor = true;
    ArmorPlanDebugInfo debug_info;

};
#endif
