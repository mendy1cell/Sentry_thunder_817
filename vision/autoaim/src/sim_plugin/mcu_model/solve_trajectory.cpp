#include "solve_trajectory.hpp"

#include <cmath>

// 逐函数对应 solve_trajectory.c，函数名在注释里给出。运算全部保持 float。

namespace sim_plugin::mcu
{

namespace
{

// normalize_angle_abs: 角度差归一化到 [0, PI]
float normalizeAngleAbs(float angle)
{
    angle = std::fmod(std::fabs(angle), 2.0f * kPi);
    if (angle > kPi)
        angle = 2.0f * kPi - angle;
    return angle;
}

// clamp_float
float clampFloat(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

} // namespace

void TrajectorySolver::reset()
{
    target_ = TargetState{};
    t_ = 0.5f;
    resetSelection();
}

void TrajectorySolver::resetSelection()
{
    has_last_sel_ = false;
    last_sel_armor_yaw_ = 0.0f;
    last_sel_yaw_ = 0.0f;
    last_sel_pitch_ = 0.0f;
}

// get_armor_count
int TrajectorySolver::armorCount() const
{
    if (target_.armors_num == 2)
        return 2;
    if (target_.armors_num == 3)
        return 3;
    return 4;
}

// ballistic_height_time: 只考虑水平方向空气阻力 F=-kv 的解析解
//   t = -ln(1 - k*x/v_x) / k，高度 y = v*sin(a)*t - g*t^2/2
float TrajectorySolver::ballisticHeightTime(float x, float v, float angle, float *flight_time) const
{
    float v_x;
    float local_t;

    x = std::fabs(x);
    if (x < 0.01f)
        x = 0.01f;

    v_x = v * std::cos(angle);
    if (v_x < 0.1f)
        v_x = 0.1f;

    if (config_.k > 1e-5f)
    {
        float temp = config_.k * x / v_x;
        temp = clampFloat(temp, 0.0f, 0.999f);
        local_t = -std::log(1.0f - temp) / config_.k;
    }
    else
    {
        local_t = x / v_x;
    }

    if (flight_time != nullptr)
        *flight_time = local_t;

    return v * std::sin(angle) * local_t - config_.gravity * local_t * local_t / 2.0f;
}

// estimate_flight_time_by_distance
float TrajectorySolver::estimateFlightTimeByDistance(float dist, float aim_z, float v) const
{
    const float pitch_est = std::atan2(aim_z, dist);
    float flight_time = 0.0f;

    (void)ballisticHeightTime(dist, v, pitch_est, &flight_time);
    return flight_time;
}

// calc_armor_at_time: 按 delay = bias + 飞行时间 外推整车中心与朝向，再展开第 armor_idx 块板
void TrajectorySolver::armorAtTime(float flight_time, int armor_idx, int armor_count,
                                   float bias_time_s, ArmorPose &out) const
{
    const float delay = bias_time_s + flight_time;
    const float center_x = target_.x + target_.vx * delay;
    const float center_y = target_.y + target_.vy * delay;
    const float center_z = target_.z + target_.vz * delay;
    const float yaw = target_.yaw + target_.v_yaw * delay;

    // MCU（SOLVE_USE_ARMOR_DZ=1）: 上位机按"当前跟踪板"基准发状态，
    //   4 板: 偶数序号 z，奇数序号 z+dz；3 板: 第 i 块 z+{0,dz,dz2}[i]；2 板: z。
    if (armor_count == 2)
    {
        const float armor_yaw = yaw + static_cast<float>(armor_idx) * kPi;
        const float r = target_.r1;
        out.x = center_x - r * std::cos(armor_yaw);
        out.y = center_y - r * std::sin(armor_yaw);
        out.z = center_z;
        out.yaw = armor_yaw;
    }
    else if (armor_count == 3)
    {
        // 前哨站: 3 块板，间隔 120 度，半径都是 r1
        const float armor_yaw = yaw + static_cast<float>(armor_idx) * 2.0f * kPi / 3.0f;
        const float r = target_.r1;
        const float z_offset = armor_idx == 1 ? target_.dz : (armor_idx == 2 ? target_.dz2 : 0.0f);
        out.x = center_x - r * std::cos(armor_yaw);
        out.y = center_y - r * std::sin(armor_yaw);
        out.z = center_z + z_offset;
        out.yaw = armor_yaw;
    }
    else
    {
        // 普通 4 板: 偶数序号 r1，奇数序号 r2，间隔 90 度
        const float armor_yaw = yaw + static_cast<float>(armor_idx) * kPi / 2.0f;
        const float r = ((armor_idx & 1) == 0) ? target_.r1 : target_.r2;
        const float z_offset = ((armor_idx & 1) == 0) ? 0.0f : target_.dz;
        out.x = center_x - r * std::cos(armor_yaw);
        out.y = center_y - r * std::sin(armor_yaw);
        out.z = center_z + z_offset;
        out.yaw = armor_yaw;
    }
}

// solve_armor_intercept_time:
//   t = T_ballistic(P(t))，P(t) 为 t 时刻装甲板位置。迭代 5 次到自洽（阻尼 0.6/0.4）。
float TrajectorySolver::solveInterceptTime(int armor_idx, int armor_count, float bias_time_s,
                                           ArmorPose &armor_out) const
{
    float t_guess = t_;

    if (t_guess < 0.02f || t_guess > 0.60f)
        t_guess = 0.20f;

    for (int iter = 0; iter < 5; iter++)
    {
        ArmorPose armor;
        armorAtTime(t_guess, armor_idx, armor_count, bias_time_s, armor);

        float shoot_dist = std::sqrt(armor.x * armor.x + armor.y * armor.y) - config_.s_static;
        if (shoot_dist < 0.01f)
            shoot_dist = 0.01f;

        float t_new = estimateFlightTimeByDistance(shoot_dist, armor.z - config_.z_static, config_.v0);
        t_new = clampFloat(t_new, 0.02f, 0.60f);
        if (std::fabs(t_new - t_guess) < 0.001f)
        {
            t_guess = t_new;
            break;
        }

        t_guess = 0.6f * t_guess + 0.4f * t_new;
    }

    armorAtTime(t_guess, armor_idx, armor_count, bias_time_s, armor_out);
    return t_guess;
}

// GimbalControlBulletModel
float TrajectorySolver::bulletHeight(float x, float v, float angle)
{
    return ballisticHeightTime(x, v, angle, &t_);
}

// GimbalControlGetPitch: 无阻力低抛解析解作初值，再用含阻力模型做 2 次牛顿修正
float TrajectorySolver::solvePitch(float x, float y, float v)
{
    float angle_pitch;
    const float v2 = v * v;

    if (x < 0.01f)
        x = 0.01f;

    const float disc = v2 * v2 - config_.gravity * (config_.gravity * x * x + 2.0f * y * v2);
    if (disc >= 0.0f)
        angle_pitch = std::atan((v2 - std::sqrt(disc)) / (config_.gravity * x));
    else
        angle_pitch = std::atan2(y, x);
    angle_pitch = clampFloat(angle_pitch, -1.0f, 1.0f);

    for (int i = 0; i < 2; i++)
    {
        const float h = 0.0005f;
        const float residual = ballisticHeightTime(x, v, angle_pitch, nullptr) - y;
        const float df = (ballisticHeightTime(x, v, angle_pitch + h, nullptr) -
                          ballisticHeightTime(x, v, angle_pitch - h, nullptr)) /
                         (2.0f * h);

        if (std::fabs(df) > 1e-6f)
        {
            angle_pitch -= residual / df;
            angle_pitch = clampFloat(angle_pitch, -1.0f, 1.0f);
        }
    }

    (void)ballisticHeightTime(x, v, angle_pitch, &t_);
    return angle_pitch;
}

// GimbalControlInit + GimbalControlTransform
// 对每块候选装甲板分别求自洽的命中时刻，再按"正面角 + 云台转动量 + 切板惩罚"选板。
AimSolution TrajectorySolver::solve(const TargetState &target)
{
    target_ = target; // GimbalControlInit: 每帧整体覆盖 st.*

    const float bias_time_s = static_cast<float>(config_.bias_time_ms) / 1000.0f;
    const int armor_count = armorCount();
    int idx = 0;
    float best_t = t_;
    float best_cost = 1e9f;
    float best_face = 1e9f;
    float best_yaw_geo = 0.0f;
    float best_pitch_geo = 0.0f;
    ArmorPose best_armor{};

    for (int i = 0; i < armor_count; i++)
    {
        ArmorPose armor;
        const float t_candidate = solveInterceptTime(i, armor_count, bias_time_s, armor);
        const float sight = std::atan2(armor.y, armor.x);
        const float face = normalizeAngleAbs(armor.yaw - sight);
        const float yaw_candidate = std::atan2(armor.y, armor.x);
        const float dist_candidate = std::sqrt(armor.x * armor.x + armor.y * armor.y);
        float shoot_dist_candidate = dist_candidate - config_.s_static;

        if (shoot_dist_candidate < 0.01f)
            shoot_dist_candidate = 0.01f;
        const float pitch_candidate = std::atan2(armor.z - config_.z_static, shoot_dist_candidate);

        // MCU 同: 与上一次选中板的几何视线角比较（yaw 左正、pitch 上正，同一约定），
        // 迟滞按装甲板绝对朝向判断是否同一块物理板。
        const float yaw_change =
            has_last_sel_ ? normalizeAngleAbs(yaw_candidate - last_sel_yaw_) : 0.0f;
        const float pitch_change =
            has_last_sel_ ? std::fabs(pitch_candidate - last_sel_pitch_) : 0.0f;
        const bool same_plate =
            has_last_sel_ && normalizeAngleAbs(armor.yaw - last_sel_armor_yaw_) <
                                 kPi / static_cast<float>(armor_count);
        const float switch_cost = same_plate ? 0.0f : 0.04f;
        const float cost = face + 0.20f * yaw_change + 0.10f * pitch_change + switch_cost;

        if (cost < best_cost)
        {
            best_cost = cost;
            best_face = face;
            best_t = t_candidate;
            best_armor = armor;
            best_yaw_geo = yaw_candidate;
            best_pitch_geo = pitch_candidate;
            idx = i;
        }
    }

    has_last_sel_ = true;
    last_sel_armor_yaw_ = best_armor.yaw;
    last_sel_yaw_ = best_yaw_geo;
    last_sel_pitch_ = best_pitch_geo;
    t_ = best_t;

    AimSolution out;
    out.face_angle = best_face;
    out.armor_index = idx;
    out.aim_x = best_armor.x;
    out.aim_y = best_armor.y;
    out.aim_z = best_armor.z;

    // solvePitch 会把 t_ 刷新为按最终仰角算出的飞行时间（MCU 同）
    out.pitch = -solvePitch(std::sqrt(out.aim_x * out.aim_x + out.aim_y * out.aim_y) - config_.s_static,
                            out.aim_z - config_.z_static, config_.v0) +
                config_.pitch_offset;
    out.yaw = std::atan2(out.aim_y, out.aim_x) - config_.yaw_offset;
    out.flight_time = t_;

    return out;
}

} // namespace sim_plugin::mcu
