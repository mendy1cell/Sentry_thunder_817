// 下位机模型（solve_trajectory / auto_aim）单测。
//
// golden 值由 C 代码 thunder_sentry_mcu-main/gimbal/application/solve_trajectory.c 直接编译运行得到
// （2026-11-28 重新生成：启用 SOLVE_USE_ARMOR_DZ、选板迟滞改按装甲板绝对朝向、
//  yaw/pitch 变化量改与上次选中板的几何视线角比较；b 组因此选中 z+dz 的那块板）
// （同一输入序列，先后调用，包含跨帧的选板记忆），20000 组随机输入的逐位对拍结果为 0 误差。
// 这里固化其中 4 组，保证移植后算法不被无意改动。

#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include "auto_aim.hpp"
#include "solve_trajectory.hpp"

using namespace sim_plugin::mcu;

namespace
{

TargetState makeTarget(float x, float y, float z, float vx, float vy, float vz, float yaw, float v_yaw,
                       float r1, float r2, float dz, float dz2, std::uint8_t n)
{
    TargetState t;
    t.x = x; t.y = y; t.z = z;
    t.vx = vx; t.vy = vy; t.vz = vz;
    t.yaw = yaw; t.v_yaw = v_yaw;
    t.r1 = r1; t.r2 = r2; t.dz = dz; t.dz2 = dz2;
    t.armors_num = n;
    return t;
}

} // namespace

TEST(McuSolveTrajectory, MatchesOriginalCGolden)
{
    TrajectorySolver solver; // 默认配置 == 实车宏常量

    const AimSolution a = solver.solve(makeTarget(4.0f, 0.0f, 0.0f, 0, 0, 0, 3.14159265f, 0, 0.25f, 0.25f, 0, 0, 4));
    EXPECT_FLOAT_EQ(a.pitch, -0.0775539577f);
    EXPECT_FLOAT_EQ(a.yaw, -0.0100000119f);
    EXPECT_FLOAT_EQ(a.aim_x, 3.75f);
    EXPECT_NEAR(a.aim_y, 0.0f, 1e-6f);
    EXPECT_FLOAT_EQ(a.face_angle, 0.0f);

    const AimSolution b = solver.solve(makeTarget(6.0f, 1.5f, 0.1f, 0.5f, -1.0f, 0, 2.5f, 6.0f, 0.22f, 0.26f, 0.03f, 0, 4));
    EXPECT_FLOAT_EQ(b.pitch, -0.115730777f);
    EXPECT_FLOAT_EQ(b.yaw, 0.215252206f);
    EXPECT_FLOAT_EQ(b.aim_x, 5.91646004f);
    EXPECT_FLOAT_EQ(b.aim_y, 1.3557024f);
    EXPECT_FLOAT_EQ(b.aim_z, 0.129999995f); // z + dz：高低差生效
    EXPECT_FLOAT_EQ(b.face_angle, 0.767199516f);

    const AimSolution c = solver.solve(makeTarget(3.0f, -1.0f, 0.05f, 0, 0, 0, -2.0f, -9.0f, 0.28f, 0.28f, 0, 0, 4));
    EXPECT_FLOAT_EQ(c.pitch, -0.0917452574f);
    EXPECT_FLOAT_EQ(c.yaw, -0.336157203f);
    EXPECT_FLOAT_EQ(c.face_angle, 0.0497883558f);

    // 平衡步兵（2 块板）
    const AimSolution d = solver.solve(makeTarget(7.0f, 0.5f, 0.2f, 1.0f, 0.0f, 0, 1.0f, 2.0f, 0.2f, 0.2f, 0, 0, 2));
    EXPECT_FLOAT_EQ(d.pitch, -0.132109225f);
    EXPECT_FLOAT_EQ(d.yaw, 0.0853893757f);
    EXPECT_FLOAT_EQ(d.face_angle, 1.58624506f);
}

// 物理自洽: 把解出的 pitch 代入同一个弹道模型，弹丸应在命中点附近落在装甲板高度。
TEST(McuSolveTrajectory, StaticTargetBulletLandsOnArmor)
{
    SolverConfig cfg;
    cfg.yaw_offset = 0.0f;   // 去掉实车标定偏置，只看纯弹道
    cfg.pitch_offset = 0.0f;
    TrajectorySolver solver(cfg);

    for (float distance : {2.0f, 4.0f, 6.0f, 8.0f})
    {
        for (float z : {-0.2f, 0.0f, 0.3f})
        {
            const AimSolution s = solver.solve(makeTarget(distance, 0, z, 0, 0, 0, 3.14159265f, 0, 0.25f, 0.25f, 0, 0, 4));

            const float elevation = -s.pitch; // 向上为正
            const float horizontal = std::sqrt(s.aim_x * s.aim_x + s.aim_y * s.aim_y) - cfg.s_static;
            const float v_x = cfg.v0 * std::cos(elevation);
            const float t = -std::log(1.0f - cfg.k * horizontal / v_x) / cfg.k;
            const float height = cfg.v0 * std::sin(elevation) * t - cfg.gravity * t * t / 2.0f + cfg.z_static;
            EXPECT_NEAR(height, s.aim_z, 0.01f) << "distance=" << distance << " z=" << z;
            EXPECT_NEAR(s.flight_time, t, 1e-3f);
        }
    }
}

TEST(McuSolveTrajectory, NoDragFlightTimeIsDistanceOverSpeed)
{
    SolverConfig cfg;
    cfg.k = 0.0f;
    cfg.pitch_offset = 0.0f;
    cfg.yaw_offset = 0.0f;
    cfg.z_static = 0.0f;
    cfg.s_static = 0.0f;
    cfg.bias_time_ms = 0;
    TrajectorySolver solver(cfg);

    // 水平靶 10 m，无阻力: 水平速度 v*cos(a)，t = x / (v*cos a)
    const AimSolution s = solver.solve(makeTarget(10.0f, 0, 0, 0, 0, 0, 3.14159265f, 0, 0.0f, 0.0f, 0, 0, 4));
    const float elevation = -s.pitch;
    EXPECT_NEAR(s.flight_time, 10.0f / (cfg.v0 * std::cos(elevation)), 1e-3f);
    EXPECT_GT(elevation, 0.0f); // 必须抬枪补重力
}

TEST(McuSolveTrajectory, ResetClearsMemory)
{
    TrajectorySolver solver;
    const TargetState t = makeTarget(5, 1, 0, 0.5f, 0, 0, 2.0f, 5.0f, 0.25f, 0.25f, 0, 0, 4);
    const AimSolution first = solver.solve(t);
    (void)solver.solve(makeTarget(3, -2, 0.1f, 0, 1, 0, -1.0f, -6.0f, 0.25f, 0.25f, 0, 0, 4));
    solver.reset();
    const AimSolution again = solver.solve(t);
    EXPECT_FLOAT_EQ(first.pitch, again.pitch);
    EXPECT_FLOAT_EQ(first.yaw, again.yaw);
    EXPECT_EQ(first.armor_index, again.armor_index);
}

// ---- AutoAim ----

namespace
{

VisionPacket facingPacket(bool allow_fire = true)
{
    VisionPacket p;
    p.tracking = true;
    p.allow_fire = allow_fire;
    p.target = makeTarget(4.0f, 0.0f, 0.0f, 0, 0, 0, 3.14159265f, 0, 0.25f, 0.25f, 0, 0, 4);
    return p;
}

} // namespace

TEST(McuAutoAim, FiresOnlyWhenAimedAndFacing)
{
    AutoAimConfig cfg;
    AutoAim aim(cfg);

    // 云台还没转到位: 不开火
    GimbalFeedback far{0.5, 0.0};
    EXPECT_FALSE(aim.step(facingPacket(), far, 1.00).fire);

    // 求出目标角后，云台刚好在目标角: 开火
    const AutoAimCommand target = aim.step(facingPacket(), far, 1.01);
    const GimbalFeedback on_target{target.yaw, target.pitch};
    EXPECT_TRUE(aim.step(facingPacket(), on_target, 1.02).fire);

    // allow_fire=false 且 tracking=true 是后视引导帧: 不开火
    EXPECT_FALSE(aim.step(facingPacket(false), on_target, 1.03).fire);
}

TEST(McuAutoAim, FireHoldsFor100msThenStops)
{
    AutoAim aim;
    const GimbalFeedback pose{0.0, 0.0};
    const AutoAimCommand c = aim.step(facingPacket(), pose, 1.0);
    const GimbalFeedback on_target{c.yaw, c.pitch};
    ASSERT_TRUE(aim.step(facingPacket(), on_target, 1.01).fire);

    // 目标短暂偏离（云台还在原位）: 100 ms 内保持
    EXPECT_TRUE(aim.step(facingPacket(), GimbalFeedback{1.0, 0.0}, 1.05).fire);
    EXPECT_FALSE(aim.step(facingPacket(), GimbalFeedback{1.0, 0.0}, 1.20).fire);
}

TEST(McuAutoAim, BackFaceArmorDoesNotFire)
{
    AutoAim aim;
    VisionPacket p = facingPacket();
    // 平衡步兵只有前后两板；yaw=pi/2 时两块板都侧对我们（face≈pi/2 > 0.44），即使云台对准也不能开火
    p.target.armors_num = 2;
    p.target.v_yaw = 0.0f;
    p.target.yaw = 1.5707963f;
    const AutoAimCommand c = aim.step(p, GimbalFeedback{0, 0}, 1.0);
    const AutoAimCommand c2 = aim.step(p, GimbalFeedback{c.yaw, c.pitch}, 1.01);
    EXPECT_GT(c2.solution->face_angle, 0.44f);
    EXPECT_FALSE(c2.fire);
}

TEST(McuAutoAim, LostTargetHoldsPoseAndNoFire)
{
    AutoAim aim;
    const AutoAimCommand c = aim.step(std::nullopt, GimbalFeedback{0.3, -0.1}, 2.0);
    EXPECT_DOUBLE_EQ(c.yaw, 0.3);
    EXPECT_DOUBLE_EQ(c.pitch, -0.1);
    EXPECT_FALSE(c.fire);
    EXPECT_FALSE(c.tracking);

    VisionPacket lost = facingPacket();
    lost.tracking = false;
    const AutoAimCommand c2 = aim.step(lost, GimbalFeedback{0.3, -0.1}, 2.01);
    EXPECT_DOUBLE_EQ(c2.yaw, 0.3);
    EXPECT_FALSE(c2.fire);
}

TEST(McuAutoAim, RearGuideTurnsYawOnlyAndHolds)
{
    AutoAim aim;
    VisionPacket guide;
    guide.tracking = true;
    guide.allow_fire = false;
    guide.target.yaw = 3.0f; // 后视引导: yaw 字段是要转到的全局绝对角

    const AutoAimCommand c = aim.step(guide, GimbalFeedback{0.0, 0.2}, 5.0);
    EXPECT_TRUE(c.rear_guide);
    EXPECT_NEAR(c.yaw, 3.0, 1e-6);
    EXPECT_DOUBLE_EQ(c.pitch, 0.2);
    EXPECT_FALSE(c.fire);

    // 引导包消失后，到位前继续保持目标 yaw
    const AutoAimCommand hold = aim.step(std::nullopt, GimbalFeedback{1.0, 0.2}, 5.1);
    EXPECT_TRUE(hold.rear_guide);
    EXPECT_NEAR(hold.yaw, 3.0, 1e-6);

    // 超过 700 ms 超时后释放
    const AutoAimCommand released = aim.step(std::nullopt, GimbalFeedback{1.0, 0.2}, 5.9);
    EXPECT_FALSE(released.rear_guide);
    EXPECT_DOUBLE_EQ(released.yaw, 1.0);
}

TEST(McuAutoAim, WrapAngle)
{
    EXPECT_NEAR(wrapAngle(3.5), 3.5 - 2 * 3.14159265358979, 1e-9);
    EXPECT_NEAR(wrapAngle(-3.5), -3.5 + 2 * 3.14159265358979, 1e-9);
    EXPECT_NEAR(wrapAngle(0.25), 0.25, 1e-12);
}
