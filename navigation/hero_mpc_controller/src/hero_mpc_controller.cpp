// Copyright 2025 Jinbo Liu
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * @file hero_mpc_controller.cpp
 * @brief 基于 MINCO 轨迹和 acados MPC 的 Nav2 Controller 插件实现
 *
 * 本文件实现了 HeroMpcController 类的所有成员函数。
 *
 * 核心控制流程:
 * ==========================================================================
 * 1. configure(): 初始化参数、MPC 求解器、订阅器
 * 2. mincoTrajectoryCallback(): 接收并解析 MINCO 多项式轨迹
 * 3. computeVelocityCommands(): 每个控制周期执行
 *    a. 获取当前机器人状态（位置、速度）
 *    b. 检查轨迹有效性
 *    c. 计算轨迹相对时间
 *    d. 在 MINCO 轨迹上采样 N+1 个参考点
 *    e. 设置 MPC 初始状态和参考轨迹
 *    f. 调用 MPC 求解
 *    g. 提取速度指令并转换坐标系
 *    h. 发布速度指令
 *
 * 关键坐标系转换:
 * ==========================================================================
 * - Nav2 输入的 velocity 是机器人坐标系 (base_link)
 * - MPC 使用世界坐标系状态
 * - 输出 cmd_vel 是机器人坐标系
 *
 * 作者: Jinbo Liu
 * 日期: 2025.12.27
 */

#include "hero_mpc_controller/hero_mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

using nav2_util::declare_parameter_if_not_declared;

namespace hero_mpc_controller {

// =============================================================================
// Nav2 Controller 接口实现
// =============================================================================

void HeroMpcController::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
    auto node = parent.lock();
    node_ = parent;
    if (!node) {
        throw nav2_core::PlannerException("无法锁定节点!");
    }

    costmap_ros_ = costmap_ros;
    tf_ = tf;
    plugin_name_ = name;
    logger_ = node->get_logger();
    clock_ = node->get_clock();

    // -------------------------------------------------------------------------
    // 声明和获取参数
    // -------------------------------------------------------------------------
    RCLCPP_INFO(logger_, "[%s] 正在配置 MPC 控制器...", plugin_name_.c_str());

    // 轨迹超时参数
    declare_parameter_if_not_declared(node,
                                      plugin_name_ + ".trajectory_timeout",
                                      rclcpp::ParameterValue(1.0));
    node->get_parameter(plugin_name_ + ".trajectory_timeout", traj_timeout_);

    // MINCO smoother runs as a sibling node (smoother_server), while this
    // controller is hosted by controller_server. Keep the topic configurable
    // and resolve a relative value against the common node namespace.
    std::string minco_trajectory_topic;
    declare_parameter_if_not_declared(
        node, plugin_name_ + ".minco_trajectory_topic",
        rclcpp::ParameterValue("smoother_server/minco_polynomial_trajectory"));
    node->get_parameter(plugin_name_ + ".minco_trajectory_topic",
                        minco_trajectory_topic);
    if (minco_trajectory_topic.empty()) {
        throw nav2_core::PlannerException(
            "MPC minco_trajectory_topic must not be empty");
    }
    if (minco_trajectory_topic.front() != '/') {
        const std::string node_namespace = node->get_namespace();
        minco_trajectory_topic =
            (node_namespace == "/" ? "/" : node_namespace + "/") +
            minco_trajectory_topic;
    }

    // 速度约束参数
    declare_parameter_if_not_declared(node, plugin_name_ + ".max_velocity",
                                      rclcpp::ParameterValue(2.0));
    declare_parameter_if_not_declared(node, plugin_name_ + ".max_omega",
                                      rclcpp::ParameterValue(1.5));
    declare_parameter_if_not_declared(node, plugin_name_ + ".max_acceleration",
                                      rclcpp::ParameterValue(4.0));
    declare_parameter_if_not_declared(node, plugin_name_ + ".max_alpha",
                                      rclcpp::ParameterValue(1.0));

    node->get_parameter(plugin_name_ + ".max_velocity", max_vel_);
    node->get_parameter(plugin_name_ + ".max_omega", max_omega_);
    node->get_parameter(plugin_name_ + ".max_acceleration", max_acc_);
    node->get_parameter(plugin_name_ + ".max_alpha", max_alpha_);

    // 航向跟踪参数
    declare_parameter_if_not_declared(node,
                                      plugin_name_ + ".enable_yaw_tracking",
                                      rclcpp::ParameterValue(false));
    declare_parameter_if_not_declared(node, plugin_name_ + ".reference_yaw",
                                      rclcpp::ParameterValue(0.0));

    node->get_parameter(plugin_name_ + ".enable_yaw_tracking",
                        enable_yaw_tracking_);
    node->get_parameter(plugin_name_ + ".reference_yaw", reference_yaw_);

    // MPC 前瞻级数：取第 N 级预测状态的速度作为指令 ≈ 0.05*(N-1)s 前瞻
    // （MPC 步长 dt = 0.05 s；默认 3 与历史硬编码第 3 级的行为一致）
    declare_parameter_if_not_declared(node, plugin_name_ + ".lookahead_stage",
                                      rclcpp::ParameterValue(3));
    node->get_parameter(plugin_name_ + ".lookahead_stage", lookahead_stage_);
    if (lookahead_stage_ < 0 ||
        lookahead_stage_ > MpcWrapper::get_horizon_steps()) {
        RCLCPP_WARN(logger_,
                    "[%s] lookahead_stage=%d 超出 [0, %d]，已钳制到边界",
                    plugin_name_.c_str(), lookahead_stage_,
                    MpcWrapper::get_horizon_steps());
        lookahead_stage_ =
            std::clamp(lookahead_stage_, 0, MpcWrapper::get_horizon_steps());
    }

    // 延迟补偿与指令整形（见 command_shaping.hpp）
    declare_parameter_if_not_declared(node, plugin_name_ + ".delay_time",
                                      rclcpp::ParameterValue(0.02));
    node->get_parameter(plugin_name_ + ".delay_time", delay_time_);
    if (!std::isfinite(delay_time_) || delay_time_ < 0.0) {
        RCLCPP_WARN(logger_, "[%s] delay_time=%.3f 非法，已置 0",
                    plugin_name_.c_str(), delay_time_);
        delay_time_ = 0.0;
    }
    declare_parameter_if_not_declared(
        node, plugin_name_ + ".command_from_control_input",
        rclcpp::ParameterValue(true));
    node->get_parameter(plugin_name_ + ".command_from_control_input",
                        command_from_control_input_);
    // 名义控制周期取 controller_server 的 controller_frequency（没有则 50 Hz）
    if (node->has_parameter("controller_frequency")) {
        const double hz = node->get_parameter("controller_frequency").as_double();
        if (std::isfinite(hz) && hz > 0.0) {
            nominal_control_period_ = clampControlPeriod(1.0 / hz);
        }
    }

    // 实测速度与上一周期指令偏差超过该值才放弃"以上一指令为初始速度"
    // （见 initial_velocity.hpp）。调小会让底盘跟不上指令时更早回到实测。
    declare_parameter_if_not_declared(
        node, plugin_name_ + ".initial_velocity_divergence_threshold",
        rclcpp::ParameterValue(kMeasuredDivergenceThreshold));
    node->get_parameter(plugin_name_ + ".initial_velocity_divergence_threshold",
                        initial_velocity_divergence_threshold_);
    // 用到实测速度时的死区 [m/s]：低于它按静止处理。
    declare_parameter_if_not_declared(
        node, plugin_name_ + ".initial_velocity_deadband",
        rclcpp::ParameterValue(kMeasuredVelocityDeadband));
    node->get_parameter(plugin_name_ + ".initial_velocity_deadband",
                        initial_velocity_deadband_);

    // TF 容差
    double transform_tolerance = 0.1;
    declare_parameter_if_not_declared(node,
                                      plugin_name_ + ".transform_tolerance",
                                      rclcpp::ParameterValue(0.1));
    node->get_parameter(plugin_name_ + ".transform_tolerance",
                        transform_tolerance);
    transform_tolerance_ = tf2::durationFromSec(transform_tolerance);

    // 权重参数 Q (6 维状态)
    declare_parameter_if_not_declared(
        node, plugin_name_ + ".weight_q",
        rclcpp::ParameterValue(
            std::vector<double>{400.0, 100.0, 0.0, 10.0, 10.0, 0.0}));
    node->get_parameter(plugin_name_ + ".weight_q", weight_q_);

    // 权重参数 R (3 维控制)
    declare_parameter_if_not_declared(
        node, plugin_name_ + ".weight_r",
        rclcpp::ParameterValue(std::vector<double>{1.0, 1.0, 0.5}));
    node->get_parameter(plugin_name_ + ".weight_r", weight_r_);

    // Carrot Pose 发布器（用于发布预测点在 base_link 坐标系下的位置）
    declare_parameter_if_not_declared(
        node, plugin_name_ + ".carrot_point_index", rclcpp::ParameterValue(5));
    node->get_parameter(plugin_name_ + ".carrot_point_index",
                        carrot_point_index_);

    // -------------------------------------------------------------------------
    // 初始化 MPC 求解器
    // -------------------------------------------------------------------------
    mpc_wrapper_ = std::make_unique<MpcWrapper>();
    if (!mpc_wrapper_->init()) {
        throw nav2_core::PlannerException("MPC 求解器初始化失败!");
    }

    // 设置权重矩阵
    if (weight_q_.size() == kStateSize && weight_r_.size() == kInputSize) {
        StateWeightMatrix Q = StateWeightMatrix::Zero();
        InputWeightMatrix R = InputWeightMatrix::Zero();

        for (int i = 0; i < kStateSize; ++i) {
            Q(i, i) = weight_q_[i];
        }
        for (int i = 0; i < kInputSize; ++i) {
            R(i, i) = weight_r_[i];
        }

        mpc_wrapper_->set_weights(Q, R);
        RCLCPP_INFO(logger_, "[%s] 权重矩阵设置成功", plugin_name_.c_str());
    } else {
        RCLCPP_WARN(logger_, "[%s] 权重参数维度不匹配，使用默认值",
                    plugin_name_.c_str());
    }

    // 设置约束
    mpc_wrapper_->set_control_bounds(max_acc_, max_alpha_);
    mpc_wrapper_->set_velocity_bounds(max_vel_, max_omega_);

    // -------------------------------------------------------------------------
    // 创建订阅器和发布器
    // -------------------------------------------------------------------------

    // MINCO 轨迹订阅器
    // 话题名称默认解析为 /smoother_server/minco_polynomial_trajectory；
    // 带 namespace 时由参数解析为同一 namespace 下的 sibling topic。
    minco_traj_sub_ =
        node->create_subscription<interfaces::msg::MincoTrajectory>(
            minco_trajectory_topic, rclcpp::QoS(10),
            std::bind(&HeroMpcController::mincoTrajectoryCallback, this,
                      std::placeholders::_1));

    // 可视化发布器
    predicted_path_pub_ =
        node->create_publisher<visualization_msgs::msg::MarkerArray>(
            plugin_name_ + "/predicted_path", 10);
    reference_path_pub_ =
        node->create_publisher<visualization_msgs::msg::MarkerArray>(
            plugin_name_ + "/reference_path", 10);
    carrot_pose_pub_ = node->create_publisher<interfaces::msg::NavOutput>(
        "/carrot_pose", rclcpp::SensorDataQoS());

    RCLCPP_INFO(logger_, "[%s] 配置完成: max_vel=%.2f, max_omega=%.2f, dt=%.4f",
                plugin_name_.c_str(), max_vel_, max_omega_,
                MpcWrapper::get_timestep());
}

void HeroMpcController::cleanup() {
    RCLCPP_INFO(logger_, "[%s] 正在清理...", plugin_name_.c_str());
    minco_traj_sub_.reset();
    predicted_path_pub_.reset();
    reference_path_pub_.reset();
    carrot_pose_pub_.reset();
    mpc_wrapper_.reset();
}

void HeroMpcController::activate() {
    RCLCPP_INFO(logger_, "[%s] 激活", plugin_name_.c_str());
    has_last_command_ = false;
    predicted_path_pub_->on_activate();
    reference_path_pub_->on_activate();
    carrot_pose_pub_->on_activate();
}

void HeroMpcController::deactivate() {
    RCLCPP_INFO(logger_, "[%s] 停用", plugin_name_.c_str());
    has_last_command_ = false;
    predicted_path_pub_->on_deactivate();
    reference_path_pub_->on_deactivate();
    carrot_pose_pub_->on_deactivate();
}

geometry_msgs::msg::TwistStamped HeroMpcController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist& velocity,
    nav2_core::GoalChecker* /*goal_checker*/) {
    // 初始化输出速度指令
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header = pose.header;
    cmd_vel.header.stamp = clock_->now();
    cmd_vel.twist.linear.x = 0.0;
    cmd_vel.twist.linear.y = 0.0;
    cmd_vel.twist.angular.z = 0.0;

    // 步骤 1: 获取轨迹快照并检查有效性
    // 一次加锁拷贝 shared_ptr，后续整个周期（含预测时域采样与可视化）
    // 都使用同一份快照，轨迹中途被替换也不会混用两条参考。
    std::shared_ptr<const MincoTrajectoryData> traj;
    {
        std::lock_guard<std::mutex> lock(traj_mutex_);
        traj = traj_;
    }

    if (!traj) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                             "[%s] 轨迹无效，输出零速度", plugin_name_.c_str());
        return cmd_vel;
    }

    // 检查轨迹是否超时
    const double traj_age = (clock_->now() - traj->start_time).seconds();
    if (traj_age > traj->total_duration + traj_timeout_) {
        RCLCPP_WARN_THROTTLE(
            logger_, *clock_, 1000,
            "[%s] 轨迹已超时 (age=%.2fs, duration=%.2fs)，输出零速度",
            plugin_name_.c_str(), traj_age, traj->total_duration);
        return cmd_vel;
    }

    // 步骤 2: 获取当前机器人状态
    // [修订] 统一转换到 map 坐标系
    geometry_msgs::msg::PoseStamped robot_pose_map;

    // 如果输入的 pose 不是 map 系，则进行转换
    // 为了满足“不做任何等待延迟”，我们查询最新的 TF (TimePointZero)
    if (pose.header.frame_id != "map") {
        try {
            // lookupTransform(target_frame, source_frame, time)
            auto transform = tf_->lookupTransform("map", pose.header.frame_id,
                                                  tf2::TimePointZero);
            tf2::doTransform(pose, robot_pose_map, transform);
        } catch (const tf2::TransformException& ex) {
            // Fail closed: the MPC state and reference trajectory are both in
            // map, so using an untransformed pose here could generate a
            // command in the wrong coordinate frame. Keep the trajectory
            // alive and retry on the next control cycle.
            RCLCPP_ERROR_THROTTLE(
                logger_, *clock_, 1000,
                "[%s] 无法将机器人姿态转换到 map 坐标系 (TF Error: %s)",
                plugin_name_.c_str(), ex.what());
            return cmd_vel;
        }
    } else {
        robot_pose_map = pose;
    }

    // 从 robot_pose_map 获取位置和航向
    double x = robot_pose_map.pose.position.x;
    double y = robot_pose_map.pose.position.y;
    double yaw = tf2::getYaw(robot_pose_map.pose.orientation);

    // 步骤 3: 设置 MPC 初始状态
    // 位置/航向用实测值（位置误差仍闭环修正）；速度默认沿用上一周期自己
    // 发出的指令，而不是 LIO 实测速度：实测速度在静止时也有 ~0.05 m/s
    // 标准差的噪声，作为初始状态会被 MPC 原样输出（约 0.05 s 前瞻），形成
    // 速度噪声 → 指令 → 舵轮抖动 → 噪声的正反馈。
    // 无历史指令、指令过期（控制中断过）时回到实测，避免继承已经失效的速度；
    // 用到实测时先过死区和合理性检查（噪声、尖峰按静止处理）。底盘跟得慢
    // （起步、限幅）时不回退，让指令继续积累推动底盘。
    // initial_velocity_divergence_threshold > 0 可重新打开"大幅偏离回退"，
    // 默认关闭。规则见 initial_velocity.hpp。
    double vx_world = std::cos(yaw) * velocity.linear.x -
                      std::sin(yaw) * velocity.linear.y;
    double vy_world = std::sin(yaw) * velocity.linear.x +
                      std::cos(yaw) * velocity.linear.y;
    double omega = velocity.angular.z;
    if (!std::isfinite(vx_world) || !std::isfinite(vy_world) ||
        !std::isfinite(omega)) {
        RCLCPP_WARN_THROTTLE(
            logger_, *clock_, 1000,
            "[%s] 当前里程计速度包含非有限值，MPC 初始速度置零",
            plugin_name_.c_str());
        vx_world = 0.0;
        vy_world = 0.0;
        omega = 0.0;
    }
    const rclcpp::Time now_time = clock_->now();
    // 不按"轨迹是否更换"回退：MINCO 约每 0.22 s 重规划一次，若每次换轨迹都
    // 改用实测速度，噪声会每秒重新进入控制环约 4 次并延续到之后的周期。
    // 目标之间控制器空闲，指令自然过期（kCommandHistoryTimeout）后回到实测。
    const InitialVelocity initial = selectInitialVelocity(
        PlanarVelocity{vx_world, vy_world, omega}, has_last_command_,
        last_command_world_,
        has_last_command_ ? (now_time - last_command_time_).seconds() : 0.0,
        initial_velocity_divergence_threshold_, initial_velocity_deadband_,
        kMeasuredSpeedPlausibilityFactor * max_vel_);
    if (initial.source == InitialVelocitySource::measured_diverged) {
        RCLCPP_INFO_THROTTLE(
            logger_, *clock_, 1000,
            "[%s] 实测速度 (%.2f, %.2f) 与上一指令 (%.2f, %.2f) 偏差过大，"
            "MPC 初始速度改用实测",
            plugin_name_.c_str(), vx_world, vy_world, last_command_world_.vx,
            last_command_world_.vy);
    }
    // 实际控制周期：与上一次成功输出的间隔（限幅到 [0.01, 0.05] s），没有
    // 历史时用名义周期。指令整形用它把加速度换算成速度增量。
    const double control_period = clampControlPeriod(
        has_last_command_ ? (now_time - last_command_time_).seconds()
                          : nominal_control_period_,
        nominal_control_period_);
    // 本周期若求解失败/提前返回，不保留旧指令作为下一周期初始速度。
    has_last_command_ = false;
    // 延迟补偿：底盘比指令滞后 delay_time，把位置按初始速度（=上一周期指令）
    // 外推；delay_time = 0 时 x, y 不变。
    double x_init = x;
    double y_init = y;
    extrapolatePosition(x_init, y_init, initial.velocity, delay_time_);
    mpc_wrapper_->set_state(x_init, y_init, yaw, initial.velocity.vx,
                            initial.velocity.vy, initial.velocity.omega);

    // 步骤 4: 计算轨迹相对时间并采样参考轨迹
    // 参考采样时间同样后移 delay_time（delay_time = 0 时与旧行为逐位一致）
    const double t_current =
        (clock_->now() - traj->start_time).seconds() + delay_time_;

    // 采样参考轨迹并设置到 MPC
    const int N = MpcWrapper::get_horizon_steps();
    const double dt = MpcWrapper::get_timestep();

    double psi_prev = yaw;  // 航向参考展开的起点（仅 enable_yaw_tracking 用）
    for (int k = 0; k <= N; ++k) {
        double t_k = t_current + k * dt;
        TrajectoryState ref_state = sampleTrajectory(*traj, t_k);

        // 计算参考航向角
        // 如果启用航向跟踪，根据速度方向计算；否则使用固定值
        double psi_ref;
        if (enable_yaw_tracking_) {
            // 使用速度方向作为参考航向
            double vel_norm = std::hypot(ref_state.vx, ref_state.vy);
            if (vel_norm > 0.1) {
                psi_ref = std::atan2(ref_state.vy, ref_state.vx);
            } else {
                psi_ref = yaw;  // 速度太小时保持当前航向
            }
            // 相对当前 yaw 做 ±π 展开，序列连续，避免跨 ±π 时转一整圈
            psi_ref = unwrapNear(psi_prev, psi_ref);
            psi_prev = psi_ref;
        } else {
            psi_ref = reference_yaw_;
        }

        // 计算参考角速度（航向变化率）
        double omega_ref = 0.0;

        // 计算参考角加速度
        double alpha_ref = 0.0;

        if (k < N) {
            // 路径代价参考 (9 维): [p_x, p_y, ψ, v_x, v_y, ω, a_x, a_y, α]
            RefVector yref;
            yref << ref_state.x, ref_state.y, psi_ref, ref_state.vx,
                ref_state.vy, omega_ref, ref_state.ax, ref_state.ay, alpha_ref;

            mpc_wrapper_->set_reference(k, yref);
        } else {
            // 终端代价参考 (6 维): [p_x, p_y, ψ, v_x, v_y, ω]
            EndRefVector yref_e;
            yref_e << ref_state.x, ref_state.y, psi_ref, ref_state.vx,
                ref_state.vy, omega_ref;

            mpc_wrapper_->set_terminal_reference(yref_e);
        }
    }

    // 步骤 5: 求解 MPC
    int status = mpc_wrapper_->solve();

    if (status != 0) {
        RCLCPP_WARN(logger_, "[%s] MPC 求解失败 (status=%d)，输出零速度",
                    plugin_name_.c_str(), status);
        return cmd_vel;
    }

    // 步骤 6: 获取最优速度并转换坐标系
    // 获取第 lookahead_stage_ 级 MPC 预测状态（≈ 0.05*(N-1)s 前瞻）
    // 从中提取速度分量 [v_x, v_y, ω] 作为速度指令
    // 这比直接积分控制量更稳健
    double vx_cmd_world;
    double vy_cmd_world;
    double omega_cmd;
    if (command_from_control_input_) {
        // 指令整形：指令 = 初始速度 + 第 0 步加速度 * 实际控制周期，每周期
        // 变化不超过 a_max * control_period（旧做法取 0.05 s 步长的预测状态，
        // 相当于 2.5 倍加速度上限）。
        const InputVector u0 = mpc_wrapper_->get_control(0);
        const PlanarVelocity cmd = commandFromControlInput(
            initial.velocity, u0(kAccX), u0(kAccY), u0(kAlpha),
            control_period);
        vx_cmd_world = cmd.vx;
        vy_cmd_world = cmd.vy;
        omega_cmd = cmd.omega;
    } else {
        StateVector x_next = mpc_wrapper_->get_next_state(lookahead_stage_);
        vx_cmd_world = x_next(kVelX);
        vy_cmd_world = x_next(kVelY);
        omega_cmd = x_next(kOmega);
    }

    // 关键坐标系转换: 将世界坐标系速度转换为机器人坐标系速度
    // Nav2 的 cmd_vel 需要机器人坐标系下的速度
    double vx_cmd_body, vy_cmd_body;
    worldToBody(vx_cmd_world, vy_cmd_world, yaw, vx_cmd_body, vy_cmd_body);

    // 限幅
    double vel_norm = std::hypot(vx_cmd_body, vy_cmd_body);
    if (vel_norm > max_vel_) {
        double scale = max_vel_ / vel_norm;
        vx_cmd_body *= scale;
        vy_cmd_body *= scale;
    }

    omega_cmd = std::clamp(omega_cmd, -max_omega_, max_omega_);

    // nav2 速度限制（speed_limit_ = 0 不限；语义见 clampTwistBySpeedLimit）
    std::tie(vx_cmd_body, vy_cmd_body, omega_cmd) = clampTwistBySpeedLimit(
        vx_cmd_body, vy_cmd_body, omega_cmd, max_vel_, max_omega_,
        speed_limit_);

    // 设置输出
    cmd_vel.twist.linear.x = vx_cmd_body;
    cmd_vel.twist.linear.y = vy_cmd_body;
    cmd_vel.twist.angular.z = omega_cmd;

    // 记录实际发出的（限幅后的）指令，换算回世界系，作为下一周期的
    // MPC 初始速度（见步骤 3）。只有成功求解到这里才记录。
    last_command_world_ = PlanarVelocity{
        std::cos(yaw) * vx_cmd_body - std::sin(yaw) * vy_cmd_body,
        std::sin(yaw) * vx_cmd_body + std::cos(yaw) * vy_cmd_body, omega_cmd};
    last_command_time_ = now_time;
    has_last_command_ = true;

    // 步骤 7: 发布可视化信息
    publishPredictedPath(mpc_wrapper_->get_predicted_states());
    publishReferencePath(*traj, t_current);

    return cmd_vel;
}

void HeroMpcController::setPlan(const nav_msgs::msg::Path& path) {
    // 注意: 本控制器不使用离散路径，而是通过话题订阅 MINCO 多项式轨迹
    RCLCPP_DEBUG(logger_,
                 "[%s] 收到全局路径 (%zu 个点)，但本控制器使用 MINCO 轨迹",
                 plugin_name_.c_str(), path.poses.size());
}

void HeroMpcController::setSpeedLimit(const double& speed_limit,
                                      const bool& percentage) {
    // Convert Nav2's two input forms into one internal representation:
    // speed_limit_ is always an absolute linear-speed cap in m/s.
    if (!std::isfinite(speed_limit) || speed_limit <= 0.0) {
        speed_limit_ = 0.0;
        RCLCPP_INFO(logger_, "[%s] 解除速度限制", plugin_name_.c_str());
        return;
    }

    if (percentage) {
        const double factor = std::clamp(speed_limit / 100.0, 0.0, 1.0);
        speed_limit_ = max_vel_ * factor;
        RCLCPP_INFO(logger_,
                    "[%s] 设置速度限制: %.0f%%（最大线速 %.2f → %.2f m/s）",
                    plugin_name_.c_str(), speed_limit, max_vel_,
                    speed_limit_);
    } else {
        speed_limit_ = speed_limit;
        RCLCPP_INFO(logger_, "[%s] 设置速度限制: %.2f m/s（绝对上限）",
                    plugin_name_.c_str(), speed_limit);
    }
}

// MINCO 轨迹处理函数
void HeroMpcController::mincoTrajectoryCallback(
    const interfaces::msg::MincoTrajectory::SharedPtr msg) {
    // -------------------------------------------------------------------------
    // 入口防御：空/非法轨迹直接拒绝（告警限频），保留上一条有效轨迹不变。
    // 先在锁外完整解析并校验，成功后再一次性替换 traj_。
    // 三个条件各自独立检查，便于日志定位具体病因。
    // -------------------------------------------------------------------------

    // 解析轨迹段数
    size_t num_segments = msg->durations.size();

    // 条件 1: 轨迹无段（空轨迹）
    if (num_segments == 0) {
        RCLCPP_WARN_THROTTLE(
            logger_, *clock_, 1000,
            "[%s] 拒绝空 MINCO 轨迹: num_segments == 0，保留上一条有效轨迹",
            plugin_name_.c_str());
        return;
    }

    // 条件 2: 系数数组为空
    if (msg->coefficients.empty()) {
        RCLCPP_WARN_THROTTLE(
            logger_, *clock_, 1000,
            "[%s] 拒绝空 MINCO 轨迹: coefficients 为空 (%zu 段)，保留上一条有效轨迹",
            plugin_name_.c_str(), num_segments);
        return;
    }

    // 条件 3: 起始时间非法（<= 0，零时刻或负时刻无法计算相对时间 t）
    if (msg->start_time.sec < 0 ||
        (msg->start_time.sec == 0 && msg->start_time.nanosec == 0)) {
        RCLCPP_WARN_THROTTLE(
            logger_, *clock_, 1000,
            "[%s] 拒绝非法 MINCO 轨迹: start_time <= 0 (sec=%d, nanosec=%u)，"
            "保留上一条有效轨迹",
            plugin_name_.c_str(), msg->start_time.sec, msg->start_time.nanosec);
        return;
    }

    // 验证数据完整性
    // 每段有 2 维 x 6 系数 = 12 个数据 (S=3 五次多项式)
    size_t expected_coeffs = num_segments * 2 * 6;
    if (msg->coefficients.size() != expected_coeffs) {
        RCLCPP_ERROR_THROTTLE(
            logger_, *clock_, 1000,
            "[%s] 轨迹系数数量不匹配: 期望 %zu，实际 %zu，保留上一条有效轨迹",
            plugin_name_.c_str(), expected_coeffs, msg->coefficients.size());
        return;
    }

    // 解析多项式系数
    // 系数顺序: [段0_x_c5, 段0_x_c4, 段0_x_c3, 段0_x_c2, 段0_x_c1, 段0_x_c0,
    //           段0_y_c5, 段0_y_c4, 段0_y_c3, 段0_y_c2, 段0_y_c1, 段0_y_c0,
    //           段1_x_c5, ...]
    auto new_traj = std::make_shared<MincoTrajectoryData>();
    new_traj->segments.reserve(num_segments);
    new_traj->total_duration = 0.0;
    for (size_t i = 0; i < num_segments; ++i) {
        MincoSegment seg;
        seg.duration = msg->durations[i];

        // X 维度系数 [c5, c4, c3, c2, c1, c0]
        size_t base_idx = i * 12;
        seg.x_coeffs[0] = msg->coefficients[base_idx + 0];  // c5
        seg.x_coeffs[1] = msg->coefficients[base_idx + 1];  // c4
        seg.x_coeffs[2] = msg->coefficients[base_idx + 2];  // c3
        seg.x_coeffs[3] = msg->coefficients[base_idx + 3];  // c2
        seg.x_coeffs[4] = msg->coefficients[base_idx + 4];  // c1
        seg.x_coeffs[5] = msg->coefficients[base_idx + 5];  // c0

        // Y 维度系数 [c5, c4, c3, c2, c1, c0]
        seg.y_coeffs[0] = msg->coefficients[base_idx + 6];   // c5
        seg.y_coeffs[1] = msg->coefficients[base_idx + 7];   // c4
        seg.y_coeffs[2] = msg->coefficients[base_idx + 8];   // c3
        seg.y_coeffs[3] = msg->coefficients[base_idx + 9];   // c2
        seg.y_coeffs[4] = msg->coefficients[base_idx + 10];  // c1
        seg.y_coeffs[5] = msg->coefficients[base_idx + 11];  // c0

        new_traj->segments.push_back(seg);
        new_traj->total_duration += seg.duration;
    }

    // 更新轨迹元数据
    new_traj->start_time = rclcpp::Time(msg->start_time);

    // 整体替换；控制线程持有的旧快照不受影响
    std::lock_guard<std::mutex> lock(traj_mutex_);
    traj_ = std::move(new_traj);
}

TrajectoryState HeroMpcController::sampleTrajectory(
    const MincoTrajectoryData& traj, double t) {
    TrajectoryState state{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    const auto& segments = traj.segments;
    if (segments.empty()) {
        return state;
    }

    // 查找所在段
    size_t seg_idx;
    double local_t_;
    if (!findSegment(segments, t, seg_idx, local_t_)) {
        // t 超出轨迹范围，返回终点状态
        const auto& last_seg = segments.back();
        double t_end = last_seg.duration;

        state.x = evaluatePolynomial(last_seg.x_coeffs, t_end);
        state.y = evaluatePolynomial(last_seg.y_coeffs, t_end);
        state.vx = evaluatePolynomialDerivative(last_seg.x_coeffs, t_end);
        state.vy = evaluatePolynomialDerivative(last_seg.y_coeffs, t_end);
        state.ax = evaluatePolynomialSecondDerivative(last_seg.x_coeffs, t_end);
        state.ay = evaluatePolynomialSecondDerivative(last_seg.y_coeffs, t_end);

        return state;
    }

    // 在当前段采样
    const auto& seg = segments[seg_idx];

    state.x = evaluatePolynomial(seg.x_coeffs, local_t_);
    state.y = evaluatePolynomial(seg.y_coeffs, local_t_);
    state.vx = evaluatePolynomialDerivative(seg.x_coeffs, local_t_);
    state.vy = evaluatePolynomialDerivative(seg.y_coeffs, local_t_);
    state.ax = evaluatePolynomialSecondDerivative(seg.x_coeffs, local_t_);
    state.ay = evaluatePolynomialSecondDerivative(seg.y_coeffs, local_t_);
    return state;
}

double HeroMpcController::evaluatePolynomial(
    const std::array<double, 6>& coeffs, double t) {
    // p(t) = c5*t^5 + c4*t^4 + c3*t^3 + c2*t^2 + c1*t + c0
    // 使用 Horner 方法提高数值稳定性和效率
    // p(t) = ((((c5*t + c4)*t + c3)*t + c2)*t + c1)*t + c0
    return ((((coeffs[0] * t + coeffs[1]) * t + coeffs[2]) * t + coeffs[3]) *
                t +
            coeffs[4]) *
               t +
           coeffs[5];
}

double HeroMpcController::evaluatePolynomialDerivative(
    const std::array<double, 6>& coeffs, double t) {
    // p'(t) = 5*c5*t^4 + 4*c4*t^3 + 3*c3*t^2 + 2*c2*t + c1
    // 使用 Horner: (((5*c5*t + 4*c4)*t + 3*c3)*t + 2*c2)*t + c1
    return (((5.0 * coeffs[0] * t + 4.0 * coeffs[1]) * t + 3.0 * coeffs[2]) *
                t +
            2.0 * coeffs[3]) *
               t +
           coeffs[4];
}

double HeroMpcController::evaluatePolynomialSecondDerivative(
    const std::array<double, 6>& coeffs, double t) {
    // p''(t) = 20*c5*t^3 + 12*c4*t^2 + 6*c3*t + 2*c2
    // 使用 Horner: ((20*c5*t + 12*c4)*t + 6*c3)*t + 2*c2
    return ((20.0 * coeffs[0] * t + 12.0 * coeffs[1]) * t + 6.0 * coeffs[2]) *
               t +
           2.0 * coeffs[3];
}

bool HeroMpcController::findSegment(const std::vector<MincoSegment>& segments,
                                    double t, size_t& segment_index,
                                    double& local_t) {
    if (t < 0.0) {
        segment_index = 0;
        local_t = 0.0;
        return true;
    }

    double accumulated_time = 0.0;
    for (size_t i = 0; i < segments.size(); ++i) {
        if (t <= accumulated_time + segments[i].duration) {
            segment_index = i;
            local_t = t - accumulated_time;
            return true;
        }
        accumulated_time += segments[i].duration;
    }

    // t 超出轨迹范围
    return false;
}

// =============================================================================
// 坐标系转换函数
// =============================================================================

void HeroMpcController::worldToBody(double vx_world, double vy_world,
                                    double yaw, double& vx_body,
                                    double& vy_body) {
    // 逆旋转矩阵 R^T(yaw) = R(-yaw):
    // [  cos(yaw)  sin(yaw) ]
    // [ -sin(yaw)  cos(yaw) ]
    //
    // v_body = R^T * v_world
    double c = std::cos(yaw);
    double s = std::sin(yaw);

    vx_body = vx_world * c + vy_world * s;
    vy_body = -vx_world * s + vy_world * c;
}

// =============================================================================
// 可视化函数
// =============================================================================

void HeroMpcController::publishPredictedPath(
    const std::vector<StateVector>& predicted_states) {
    rclcpp::Time current_time = clock_->now();

    // -------------------------------------------------------------------------
    // 发布 Carrot Pose（指定预测点在 base_link 坐标系下的位置）
    // -------------------------------------------------------------------------
    if (carrot_point_index_ >= 0 &&
        static_cast<size_t>(carrot_point_index_) < predicted_states.size()) {
        const auto& carrot_state = predicted_states[carrot_point_index_];

        // 获取 map -> base_link 变换（使用 TimePointZero，不等待）
        try {
            auto transform =
                tf_->lookupTransform("base_link", "map", tf2::TimePointZero);

            // 构造 map 坐标系下的点
            geometry_msgs::msg::PoseStamped carrot_in_map;
            carrot_in_map.header.frame_id = "map";
            carrot_in_map.header.stamp = current_time;
            carrot_in_map.pose.position.x = carrot_state(kPosX);
            carrot_in_map.pose.position.y = carrot_state(kPosY);
            carrot_in_map.pose.position.z = 0.0;
            carrot_in_map.pose.orientation.w = 1.0;

            // 转换到 base_link 坐标系
            geometry_msgs::msg::PoseStamped carrot_in_base;
            tf2::doTransform(carrot_in_map, carrot_in_base, transform);
            carrot_in_base.header.frame_id = "base_link";
            carrot_in_base.header.stamp = current_time;

            interfaces::msg::NavOutput nav_output_msg;
            nav_output_msg.header = carrot_in_base.header;
            nav_output_msg.mode = 0; // 0: normal navigation
            nav_output_msg.point = carrot_in_base;
            carrot_pose_pub_->publish(nav_output_msg);
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                                 "[%s] 无法获取 map->base_link 变换: %s",
                                 plugin_name_.c_str(), ex.what());
        }
    }

    // -------------------------------------------------------------------------
    // 发布预测轨迹可视化 Marker
    // -------------------------------------------------------------------------
    if (predicted_path_pub_->get_subscription_count() == 0) {
        return;
    }

    visualization_msgs::msg::MarkerArray marker_array;

    // 遍历预测状态生成球体 Marker
    for (size_t i = 0; i < predicted_states.size(); ++i) {
        const auto& state = predicted_states[i];

        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";  // 或 use costmap frame
        marker.header.stamp = current_time;
        marker.ns = "predicted_trajectory";
        marker.id = static_cast<int>(i);
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // 设置位置
        marker.pose.position.x = state(kPosX);
        marker.pose.position.y = state(kPosY);
        marker.pose.position.z = 0.0;

        // 方向默认即可，球体不敏感
        marker.pose.orientation.w = 1.0;

        // 设置尺寸 (直径 m)
        // 可以根据时间 i 渐变大小，或者固定大小
        double scale = 0.1;
        marker.scale.x = scale;
        marker.scale.y = scale;
        marker.scale.z = scale;

        // 设置颜色 (RGBA)
        // 例如：绿色，透明度随时间递减
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;

        marker.lifetime = rclcpp::Duration::from_seconds(
            0.1);  // 生命周期短一点，自动消失防止重影

        marker_array.markers.push_back(marker);
    }

    predicted_path_pub_->publish(marker_array);
}

void HeroMpcController::publishReferencePath(const MincoTrajectoryData& traj,
                                             double t_start) {
    if (reference_path_pub_->get_subscription_count() == 0) {
        return;
    }

    visualization_msgs::msg::MarkerArray marker_array;
    rclcpp::Time current_time = clock_->now();

    const int N = MpcWrapper::get_horizon_steps();
    const double dt = MpcWrapper::get_timestep();

    for (int k = 0; k <= N; ++k) {
        double t_k = t_start + k * dt;
        TrajectoryState ref = sampleTrajectory(traj, t_k);

        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = current_time;
        marker.ns = "reference_trajectory";
        marker.id = static_cast<int>(k);
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // 设置位置
        marker.pose.position.x = ref.x;
        marker.pose.position.y = ref.y;
        marker.pose.position.z = 0.0;

        // 方向默认即可
        marker.pose.orientation.w = 1.0;

        // 设置尺寸 (直径 m)
        double scale = 0.08;
        marker.scale.x = scale;
        marker.scale.y = scale;
        marker.scale.z = scale;

        // 设置颜色 (RGBA) - 红色
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;

        marker.lifetime = rclcpp::Duration::from_seconds(0.1);

        marker_array.markers.push_back(marker);
    }

    reference_path_pub_->publish(marker_array);
}

}  // namespace hero_mpc_controller

// 注册 Nav2 插件
PLUGINLIB_EXPORT_CLASS(hero_mpc_controller::HeroMpcController,
                       nav2_core::Controller)
