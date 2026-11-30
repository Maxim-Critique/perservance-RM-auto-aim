#include "AutoArmor.h"

AutoArmor::AutoArmor(){
    readYAML(YamlPath);
    find_ptr = std::make_unique<ArmorDetector>(
        "../model/mlp.onnx", "../model/label.txt", 0.7, 180,
        std::vector<std::string>{"negative","outpost","base"});
    planner_ptr = std::make_unique<Planner>();
    solve_ptr = std::make_unique<Slover>();
    last_time = std::chrono::steady_clock::now()-std::chrono::seconds(4);
    time_interval = 4.0; 
}
bool AutoArmor::AutoAim(Mat &img,const Data_Save &ds,Data_Get &dg){
    dg.Vision2Control();
    if(ds.armor_or_buff != last_mode_){
        if(ds.armor_or_buff == 3) find_ptr = std::make_unique<ArmorDetector>(
            "../model/outpost.onnx", "../model/label.txt", 0.7, 100,
            std::vector<std::string>{"negative","base"});
        else find_ptr = std::make_unique<ArmorDetector>(
            "../model/mlp.onnx", "../model/label.txt", 0.7, 180,
            std::vector<std::string>{"negative","outpost","base"});
        last_mode_ = ds.armor_or_buff;
    }

    
    auto armors = find_ptr->Detect(img, ds.color);
    if(armors.empty())return false;
    auto armors_ = ChooseProcess(armors,ds);
    if(armors_.empty())return false;
    if(show)ShowArmors(armors_,img);
    auto model = aim_ptr->Estimate(armors_, time_interval);
    auto gimbal_angle = planner_ptr->TrajectoryPlanning(model);
    Transmit(gimbal_angle,ds,dg);
    return true;
}

void AutoArmor::Transmit(const Gimbal_Angle &gimbal_angle,const Data_Save &ds,Data_Get &dg){
    int32_t yaw = (tools::R2D(gimbal_angle.manage_yaw) + compensate_yaw) * 1e4;
    int32_t pitch = (tools::R2D(gimbal_angle.target_pitch) + compensate_pitch) * 1e4;
    int32_t yaw_val = tools::R2D(gimbal_angle.yaw_vel)*1e4;
    bool yaw_delta = abs(tools::R2D(gimbal_angle.target_yaw) + compensate_yaw - tools::R2D(ds.camera_yaw_angle)) < 1.5;
    bool pitch_delta = abs(tools::R2D(gimbal_angle.target_pitch) + compensate_pitch - tools::R2D(ds.camera_pitch_angle)) < 1.5;
    bool fire_delta = (yaw_delta && pitch_delta);
    dg.Vision2Control(yaw,pitch,m_aim_id,1,fire_delta);
    
}

// 处理倒影
void SortArmors(Armors& armors) {
    std::sort(armors.begin(), armors.end(),
        [](const Armor& a, const Armor& b) {
            return a.points[0].y < b.points[0].y;
        });
}

// 从多个装甲板中按照ID选择进整车观测的装甲板
Armors AutoArmor::ChooseProcess(Armors &armors,const Data_Save &ds){

    Armors armors_;
    SortArmors(armors);
    time_interval = (ds.timestamp-last_time).count() / 1e9;
    solve_ptr->UpdateStatus(ds);

    if(time_interval>0.5|| !aim_ptr){
        for(auto armor : armors){
            solve_ptr->Solve(armor);
            if(armor.gim_pose.norm()<12){
                armors_.push_back(armor); 
                aim_ptr = std::make_unique<Aim>(armor);
                last_time = ds.timestamp;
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
                solve_ptr->Solve(armor, reference_armors);
                if(armor.gim_pose.norm()<12){
                    armors_.push_back(armor);
                    last_time = ds.timestamp;
                }
            }
            if(armors_.size()>2){
                break;
            }
        }
    }
    // if(!armors_.empty())m_aim_id = FoundID(aim_ptr->aim_id);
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
        show = config["Camera"]["show"].as<int>();
    } catch (const YAML::Exception& e) {
        throw std::runtime_error("YAML Error: " + std::string(e.what()) + "AutoArmor");
    }
    return YAML::LoadFile(filename);
}

void AutoArmor::ShowArmors(const Armors &armors,Mat &img){
    for(auto &armor :armors){
        if(!armor.points.empty()){
            for(int i=0;i<4;i++){
                cv::line(img, armor.points[i], armor.points[(i+1)%4], cv::Scalar(125, 0, 125), 2);
                cv::putText(img, std::to_string(i), cv::Point(armor.points[i].x + 5, armor.points[i].y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2);
            }
            if(!armor.re_points.empty()){
                for(int i=0;i<4;i++){
                    cv::line(img, armor.re_points[i],armor.re_points[(i+1)%4],cv::Scalar(0, 255, 0), 2);
                    cv::putText(img, std::to_string(i), cv::Point(armor.re_points[i].x + 5, armor.re_points[i].y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 2);
                }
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
