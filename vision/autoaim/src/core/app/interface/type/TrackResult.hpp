#pragma once
#include <string>
#include <vector>

#include "type/ECSData.hpp"
#include "transform_tools/transform_tools.h"
#include "time/time.hpp"

struct Aim
{
    Eigen::Vector<double, 9> armor_state;        // 卡尔曼状态量
    int armor_class;                             // 装甲板的类别
    double another_R;                            // 另一个半径
    double delta_y;                              // 另一个y与这个当前这个装甲板y的补偿
    double another_dz = 0.0;                     // 另一个z与这个当前这个装甲板z的补偿（对应 rm_vision dz2）
};

// rune 解算结果（状态 [x,y,z,yaw] 对齐 rune_solver EKF 4 维状态）
struct RuneResult
{
    Eigen::Matrix<double, 4, 1> state = Eigen::Matrix<double, 4, 1>::Zero();
    bool is_big = false;                         // 是否为大符
    bool is_tracking = false;                    // rune 拟合/跟踪中标志位
};

struct TrackResult
{
    timetool::Timestamp timestamp;
    transform_tools::TFTree tf_tree;
    AimMode mode;
    std::vector<Aim> aims;//一般自瞄
    int armors_num = 0;                          // 装甲板数量
    std::string target_id;                       // 目标装甲板 ID（字符串，对齐 rm_vision id 语义）
    bool tracking = false;                       // 是否处于跟踪状态
    RuneResult rune;                             // rune 解算结果
};
