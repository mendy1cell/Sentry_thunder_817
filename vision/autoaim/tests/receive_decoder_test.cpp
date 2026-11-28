// T3 ReceiveDecoder 单元测试：
//   1) 5 种 RX 帧字节流（含 0x5E）→ StreamParser → mapping → 发布结构体字段全等断言
//      （含映射表语义断言：detect_color=1 → enemy_color==Blue；bit2 rune_enable →
//       mode/ControlSignal（new404 现恒 0 → AutoAim；置 1 → SmallRune）；
//       is_start/is_ready 恒 true；收包时刻 → timestamp）
//   2) 半帧 / 粘包 / 帧间垃圾字节重同步（含映射层语义）
//   3) 坏 CRC 帧被丢弃（无任何发布产物）
//   4) ControlSignal 的 detect_color_changed 边沿语义（首帧 changed、同色不 changed）
//   5) RefereeData 三种子包字段合并语义（跨包类型保序）
//   6) config/plugins/ReceiveDecoder.json 解析 + 校验（失败抛异常）
//
// 说明：tests/CMakeLists.txt 只链 GTest + protocol_lib（传递 app_interface_lib 的
// 头路径），插件纯逻辑头经相对路径引入，保持 tests 构建脚本不动。
#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <vector>

#include "protocol/packet.hpp"
#include "protocol/crc.hpp"
#include "protocol/parser.hpp"

#include "../src/app_plugin/receive_decoder/include/receive_decoder/mapping.hpp"
#include "../src/app_plugin/receive_decoder/include/receive_decoder/config.hpp"
#include "../src/app_plugin/receive_decoder/include/receive_decoder/mock_config.hpp"

namespace
{

// 与发送端一致：清零 checksum → 序列化 → 追加 CRC16（反射 0x8408, init 0xFFFF）
template <typename T>
std::vector<std::uint8_t> encode(const T &packet)
{
    T p = packet;
    p.checksum = 0;
    std::vector<std::uint8_t> bytes = frame_protocol::toVector(p);
    crc16::Append_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size()));
    return bytes;
}

const timetool::Timestamp kRecvTime = [] {
    // 固定收包时刻：断言 ECSData.timestamp 语义（收包时刻透传）
    return timetool::Timestamp(std::chrono::system_clock::duration(1234567890));
}();

void write_text_file(const std::filesystem::path &path, const std::string &content)
{
    std::ofstream out(path, std::ios::trunc);
    out << content;
}

// 临时 JSON 配置文件：写入系统临时目录（temp_directory_path()）下的唯一路径，
// 析构时自动清理——不在仓库/build cwd 残留任何 receive_decoder_test_*.json。
class TempConfigFile
{
public:
    TempConfigFile(const char *tag, const std::string &content)
    {
        static std::atomic<uint64_t> seq{0};
        const auto id = seq.fetch_add(1);
        path_ = std::filesystem::temp_directory_path() /
                ("receive_decoder_test_" + std::string(tag) + "_" + std::to_string(id) + ".json");
        write_text_file(path_, content);
    }

    ~TempConfigFile() { std::filesystem::remove(path_); }

    const std::filesystem::path &path() const { return path_; }

    TempConfigFile(const TempConfigFile &) = delete;
    TempConfigFile &operator=(const TempConfigFile &) = delete;

private:
    std::filesystem::path path_;
};

} // namespace

// ---------------------------------------------------------------------------
// 1) 0x5A → ECSData + ControlSignal（映射表语义）
// ---------------------------------------------------------------------------
TEST(ReceiveDecoder, VisionFrameMapsToEcsDataAndControlSignal)
{
    frame_protocol::ReceivePacketVision p;
    p.detect_color = 1;   // 蓝
    p.reset_tracker = 0;
    p.rune_enable = 0;
    p.roll = 0.12f;
    p.pitch = -0.34f;
    p.yaw = 1.57f;
    p.aim_x = 0.1f;
    p.aim_y = 0.2f;
    p.aim_z = 0.3f;

    const auto packets = frame_protocol::parse_stream(encode(p));
    ASSERT_EQ(packets.size(), 1u);
    const auto *q = std::get_if<frame_protocol::ReceivePacketVision>(&packets[0]);
    ASSERT_NE(q, nullptr);

    const ECSData ecs = receive_decoder::to_ecs_data(*q, kRecvTime, std::nullopt);
    // 映射表语义断言
    EXPECT_EQ(ecs.enemy_color, MyColor::Blue);          // detect_color=1 → Blue（直接映射=敌方色语义）
    EXPECT_EQ(ecs.mode, AimMode::AutoAim);           // rune_enable=0 → AutoAim（new404 线上恒 0）
    EXPECT_TRUE(ecs.is_start);                       // 恒 true
    EXPECT_TRUE(ecs.is_ready);                       // 恒 true
    EXPECT_DOUBLE_EQ(ecs.yaw, 1.57f);                // rpy → yaw/pitch/roll
    EXPECT_DOUBLE_EQ(ecs.pitch, -0.34f);
    EXPECT_DOUBLE_EQ(ecs.roll, 0.12f);
    EXPECT_EQ(ecs.timestamp, kRecvTime);             // 收包时刻 → timestamp

    const ControlSignal signal = receive_decoder::to_control_signal(*q, std::nullopt, std::nullopt);
    EXPECT_EQ(signal.detect_color, MyColor::Blue);
    EXPECT_TRUE(signal.detect_color_changed);        // 首帧视为 changed
    EXPECT_FALSE(signal.reset_tracker);
    EXPECT_FALSE(signal.rune_enable);                // bit2=0 → false
}

TEST(ReceiveDecoder, VisionFrameTargetSelectBits)
{
    // bit3 relock / bit4 left / bit5 right, one at a time (byte1 layout check).
    for (int bit = 3; bit <= 5; ++bit)
    {
        frame_protocol::ReceivePacketVision p{};
        p.select_relock = bit == 3;
        p.select_left = bit == 4;
        p.select_right = bit == 5;
        const auto raw = encode(p);
        ASSERT_GE(raw.size(), 2u);
        EXPECT_EQ(static_cast<unsigned>(static_cast<std::uint8_t>(raw[1])), 1u << bit) << bit;

        const auto packets = frame_protocol::parse_stream(raw);
        ASSERT_EQ(packets.size(), 1u);
        const auto *q = std::get_if<frame_protocol::ReceivePacketVision>(&packets[0]);
        ASSERT_NE(q, nullptr);
        const ControlSignal signal =
            receive_decoder::to_control_signal(*q, std::nullopt, std::nullopt);
        EXPECT_EQ(signal.select_relock, bit == 3);
        EXPECT_EQ(signal.select_left, bit == 4);
        EXPECT_EQ(signal.select_right, bit == 5);
        EXPECT_FALSE(signal.reset_tracker);
        EXPECT_FALSE(signal.rune_enable);
    }
}

TEST(ReceiveDecoder, VisionFrameRedColorRuneEnableAndTrackerReset)
{
    frame_protocol::ReceivePacketVision p;
    p.detect_color = 0;   // 红
    p.reset_tracker = 1;
    p.rune_enable = 1;
    p.roll = -1.0f;
    p.pitch = 2.0f;
    p.yaw = -3.5f;

    const auto packets = frame_protocol::parse_stream(encode(p));
    ASSERT_EQ(packets.size(), 1u);
    const auto *q = std::get_if<frame_protocol::ReceivePacketVision>(&packets[0]);
    ASSERT_NE(q, nullptr);

    const ECSData ecs = receive_decoder::to_ecs_data(*q, kRecvTime, std::nullopt);
    EXPECT_EQ(ecs.enemy_color, MyColor::Red);           // detect_color=0 → Red
    EXPECT_EQ(ecs.mode, AimMode::SmallRune);         // rune_enable=1 → SmallRune（MCU 接入开关后端到端激活）
    EXPECT_NE(ecs.mode, AimMode::AutoAim);           // bit2 驱动 mode（401 "fire 不驱动 mode" 语义已废弃）

    const ControlSignal first = receive_decoder::to_control_signal(*q, std::nullopt, std::nullopt);
    EXPECT_TRUE(first.reset_tracker);
    EXPECT_TRUE(first.rune_enable);                  // bit2=1 → rune_enable 透传

    // 同色第二帧：changed 翻回 false；换色第三帧：changed 再次为 true
    const ControlSignal second = receive_decoder::to_control_signal(*q, ecs.enemy_color, std::nullopt);
    EXPECT_FALSE(second.detect_color_changed);

    frame_protocol::ReceivePacketVision flipped = p;
    flipped.detect_color = 1;
    const ControlSignal third = receive_decoder::to_control_signal(flipped, ecs.enemy_color, std::nullopt);
    EXPECT_TRUE(third.detect_color_changed);
    EXPECT_EQ(third.detect_color, MyColor::Blue);
}

// ---------------------------------------------------------------------------
// 1b) 敌色合并（裁判优先）：resolve_enemy_color / opposite 纯函数 + 0x5D 覆盖 0x5A
// ---------------------------------------------------------------------------
TEST(ReceiveDecoder, ResolveEnemyColorMatrix)
{
    // 0x5D 未到（nullopt）→ 回退 0x5A detect_color 直接映射（现状行为）
    EXPECT_EQ(receive_decoder::resolve_enemy_color(0, std::nullopt), MyColor::Red);
    EXPECT_EQ(receive_decoder::resolve_enemy_color(1, std::nullopt), MyColor::Blue);
    // 0x5D 已到 → 敌方色 = 己方 team_color 反色，覆盖 0x5A detect_color
    EXPECT_EQ(receive_decoder::resolve_enemy_color(0, false), MyColor::Blue);
    EXPECT_EQ(receive_decoder::resolve_enemy_color(0, true), MyColor::Red);
    EXPECT_EQ(receive_decoder::resolve_enemy_color(1, true), MyColor::Red);
    EXPECT_EQ(receive_decoder::resolve_enemy_color(1, false), MyColor::Blue);
    // 己方色 ↔ 敌方色
    EXPECT_EQ(receive_decoder::opposite(MyColor::Red), MyColor::Blue);
    EXPECT_EQ(receive_decoder::opposite(MyColor::Blue), MyColor::Red);
}

TEST(ReceiveDecoder, RefereeTeamColorOverridesDetectColor)
{
    frame_protocol::ReceivePacketVision p;
    p.detect_color = 1;   // 0x5A 声称敌色蓝
    p.reset_tracker = 0;
    p.rune_enable = 0;
    p.roll = 0.1f;
    p.pitch = 0.2f;
    p.yaw = 0.3f;

    // 0x5D team_color=true（己方蓝）→ 敌方色 = Red，覆盖 0x5A 的蓝
    const ECSData ecs = receive_decoder::to_ecs_data(p, kRecvTime, true);
    EXPECT_EQ(ecs.enemy_color, MyColor::Red);

    // 上一帧蓝 → 裁判翻转红：detect_color_changed = true（裁判驱动翻转同样计入）
    const ControlSignal first =
        receive_decoder::to_control_signal(p, MyColor::Blue, true);
    EXPECT_EQ(first.detect_color, MyColor::Red);
    EXPECT_TRUE(first.detect_color_changed);

    // 同色第二帧：changed 翻回 false
    const ControlSignal second =
        receive_decoder::to_control_signal(p, first.detect_color, true);
    EXPECT_FALSE(second.detect_color_changed);
}

TEST(ReceiveDecoder, RefereeAbsentFallsBackToDetectColor)
{
    frame_protocol::ReceivePacketVision p;
    p.detect_color = 1;   // 蓝
    p.reset_tracker = 0;
    p.rune_enable = 0;
    p.roll = 0.1f;
    p.pitch = 0.2f;
    p.yaw = 0.3f;

    // 0x5D 未到（nullopt）→ 0x5A 直接映射，两函数口径一致
    EXPECT_EQ(receive_decoder::to_ecs_data(p, kRecvTime, std::nullopt).enemy_color,
              MyColor::Blue);
    const ControlSignal signal =
        receive_decoder::to_control_signal(p, std::nullopt, std::nullopt);
    EXPECT_EQ(signal.detect_color, MyColor::Blue);
}

// ---------------------------------------------------------------------------
// 2) 0x5E → GimbalState（六字段）
// ---------------------------------------------------------------------------
TEST(ReceiveDecoder, GimbalStateFrameMapsAllSixFields)
{
    frame_protocol::ReceivePacketGimbalState p;
    p.small_yaw_ready = 1;
    p.roll = 0.5f;
    p.pitch = -0.25f;
    p.small_yaw_abs = 2.0f;
    p.big_yaw_abs = -3.0f;
    p.small_yaw_rel = 0.75f;

    const auto packets = frame_protocol::parse_stream(encode(p));
    ASSERT_EQ(packets.size(), 1u);
    const auto *q = std::get_if<frame_protocol::ReceivePacketGimbalState>(&packets[0]);
    ASSERT_NE(q, nullptr);

    const GimbalState state = receive_decoder::to_gimbal_state(*q);
    EXPECT_TRUE(state.small_yaw_ready);
    EXPECT_DOUBLE_EQ(state.roll, 0.5f);
    EXPECT_DOUBLE_EQ(state.pitch, -0.25f);
    EXPECT_DOUBLE_EQ(state.small_yaw_abs, 2.0f);
    EXPECT_DOUBLE_EQ(state.big_yaw_abs, -3.0f);
    EXPECT_DOUBLE_EQ(state.small_yaw_rel, 0.75f);
}

// ---------------------------------------------------------------------------
// 3) 0x5B → RefereeData（16 血量字段）
// ---------------------------------------------------------------------------
TEST(ReceiveDecoder, AllRobotHpFrameMapsSixteenFields)
{
    frame_protocol::ReceivePacketAllRobotHP p;
    p.red_1_robot_hp = 101;
    p.red_2_robot_hp = 102;
    p.red_3_robot_hp = 103;
    p.red_4_robot_hp = 104;
    p.red_5_robot_hp = 105;
    p.red_7_robot_hp = 106;
    p.red_outpost_hp = 107;
    p.red_base_hp = 108;
    p.blue_1_robot_hp = 201;
    p.blue_2_robot_hp = 202;
    p.blue_3_robot_hp = 203;
    p.blue_4_robot_hp = 204;
    p.blue_5_robot_hp = 205;
    p.blue_7_robot_hp = 206;
    p.blue_outpost_hp = 207;
    p.blue_base_hp = 208;

    const auto packets = frame_protocol::parse_stream(encode(p));
    ASSERT_EQ(packets.size(), 1u);
    const auto *q = std::get_if<frame_protocol::ReceivePacketAllRobotHP>(&packets[0]);
    ASSERT_NE(q, nullptr);

    const RefereeData referee = receive_decoder::apply_robot_hp(RefereeData{}, *q);
    EXPECT_EQ(referee.red_1_robot_hp, 101u);
    EXPECT_EQ(referee.red_2_robot_hp, 102u);
    EXPECT_EQ(referee.red_3_robot_hp, 103u);
    EXPECT_EQ(referee.red_4_robot_hp, 104u);
    EXPECT_EQ(referee.red_5_robot_hp, 105u);
    EXPECT_EQ(referee.red_7_robot_hp, 106u);
    EXPECT_EQ(referee.red_outpost_hp, 107u);
    EXPECT_EQ(referee.red_base_hp, 108u);
    EXPECT_EQ(referee.blue_1_robot_hp, 201u);
    EXPECT_EQ(referee.blue_2_robot_hp, 202u);
    EXPECT_EQ(referee.blue_3_robot_hp, 203u);
    EXPECT_EQ(referee.blue_4_robot_hp, 204u);
    EXPECT_EQ(referee.blue_5_robot_hp, 205u);
    EXPECT_EQ(referee.blue_7_robot_hp, 206u);
    EXPECT_EQ(referee.blue_outpost_hp, 207u);
    EXPECT_EQ(referee.blue_base_hp, 208u);
}

// ---------------------------------------------------------------------------
// 4) 0x5C / 0x5D → RefereeData 字段组 + 跨包类型合并保序
// ---------------------------------------------------------------------------
TEST(ReceiveDecoder, RefereeSubPacketsMergeAcrossFrameTypes)
{
    frame_protocol::ReceivePacketAllRobotHP hp;
    hp.red_1_robot_hp = 100;
    hp.blue_base_hp = 5000;

    frame_protocol::ReceivePacketGameStatus game;
    game.game_progress = 4;
    game.stage_remain_time = 180;

    frame_protocol::ReceivePacketRobotStatus robot;
    robot.robot_id = 17;
    robot.current_hp = 400;
    robot.shooter_heat = 240;
    robot.team_color = true;
    robot.is_attacked = false;

    RefereeData referee = RefereeData{};
    referee = receive_decoder::apply_robot_hp(referee, hp);
    referee = receive_decoder::apply_game_status(referee, game);
    referee = receive_decoder::apply_robot_status(referee, robot);

    // 0x5C 字段
    EXPECT_EQ(referee.game_progress, 4u);
    EXPECT_EQ(referee.stage_remain_time, 180u);
    // 0x5D 字段
    EXPECT_EQ(referee.robot_id, 17u);
    EXPECT_EQ(referee.current_hp, 400u);
    EXPECT_EQ(referee.shooter_heat, 240u);
    EXPECT_TRUE(referee.team_color);
    EXPECT_FALSE(referee.is_attacked);
    // 0x5B 字段在后续子包到达后保持（合并保序）
    EXPECT_EQ(referee.red_1_robot_hp, 100u);
    EXPECT_EQ(referee.blue_base_hp, 5000u);
}

// ---------------------------------------------------------------------------
// 5) 半帧 / 粘包 / 帧间垃圾字节重同步（插件级 StreamParser 用法）
// ---------------------------------------------------------------------------
TEST(ReceiveDecoder, HalfFrameStickyGarbageAndBadCrc)
{
    frame_protocol::ReceivePacketVision vision;
    vision.detect_color = 1;
    vision.reset_tracker = 0;
    vision.rune_enable = 0;
    vision.roll = 0.1f;
    vision.pitch = 0.2f;
    vision.yaw = 0.3f;
    const auto vision_bytes = encode(vision);

    frame_protocol::ReceivePacketGimbalState gimbal;
    gimbal.small_yaw_ready = 1;
    gimbal.small_yaw_rel = -0.75f;
    const auto gimbal_bytes = encode(gimbal);

    frame_protocol::StreamParser parser;

    // 半帧：0x5A 帧前 10 字节
    auto out1 = parser.feed(std::vector<std::uint8_t>(vision_bytes.begin(), vision_bytes.begin() + 10));
    EXPECT_TRUE(out1.empty());

    // 半帧剩余 + 普通垃圾字节 + “恰好是合法帧头的垃圾”（幻影帧） + 粘包两完整帧。
    // 幻影 0x5A 会吞掉其后 26 字节导致 CRC 失败 → 丢帧头重同步 → 真实帧仍解出。
    std::vector<std::uint8_t> chunk(vision_bytes.begin() + 10, vision_bytes.end());
    chunk.push_back(0x00);
    chunk.push_back(0xFF);
    chunk.push_back(0x5A); // 恰好是合法帧头的垃圾字节（触发坏 CRC 重同步路径）
    chunk.push_back(0x99);
    chunk.insert(chunk.end(), vision_bytes.begin(), vision_bytes.end());
    chunk.insert(chunk.end(), gimbal_bytes.begin(), gimbal_bytes.end());

    auto out2 = parser.feed(chunk);
    ASSERT_EQ(out2.size(), 3u); // 半帧拼接的 0x5A + 重同步后的 0x5A + 粘包 0x5E

    const auto *v = std::get_if<frame_protocol::ReceivePacketVision>(&out2[0]);
    const auto *v_resync = std::get_if<frame_protocol::ReceivePacketVision>(&out2[1]);
    const auto *g = std::get_if<frame_protocol::ReceivePacketGimbalState>(&out2[2]);
    ASSERT_NE(v, nullptr);
    ASSERT_NE(v_resync, nullptr);
    ASSERT_NE(g, nullptr);

    // 半帧拼接后映射语义仍成立
    const ECSData ecs = receive_decoder::to_ecs_data(*v, kRecvTime, std::nullopt);
    EXPECT_EQ(ecs.enemy_color, MyColor::Blue);
    EXPECT_DOUBLE_EQ(ecs.yaw, 0.3f);
    // 重同步路径解出的第二帧同样字段全等
    EXPECT_DOUBLE_EQ(receive_decoder::to_ecs_data(*v_resync, kRecvTime, std::nullopt).roll, 0.1f);
    const GimbalState state = receive_decoder::to_gimbal_state(*g);
    EXPECT_TRUE(state.small_yaw_ready);
    EXPECT_DOUBLE_EQ(state.small_yaw_rel, -0.75f);

    // 坏 CRC 帧（翻转 payload 字节）：整帧丢弃，无发布产物
    auto bad = encode(vision);
    bad[3] ^= 0xFF; // roll 首字节
    auto out3 = parser.feed(bad);
    EXPECT_TRUE(out3.empty());

    // 坏帧之后的合法帧仍可解析（重同步续流）
    auto out4 = parser.feed(encode(vision));
    ASSERT_EQ(out4.size(), 1u);
    const auto *v2 = std::get_if<frame_protocol::ReceivePacketVision>(&out4[0]);
    ASSERT_NE(v2, nullptr);
    EXPECT_DOUBLE_EQ(receive_decoder::to_ecs_data(*v2, kRecvTime, std::nullopt).roll, 0.1f);
}

// ---------------------------------------------------------------------------
// 6) 配置解析 + 校验（declare() fail-fast 语义的纯函数部分）
// ---------------------------------------------------------------------------
TEST(ReceiveDecoderConfig, ParsesValidConfig)
{
    TempConfigFile valid("valid", R"({"device": "/dev/ttyACM0", "baud": 115200, "timestamp_offset": 0.006})");
    const auto config = receive_decoder::load_config(valid.path());
    EXPECT_EQ(config.device, "/dev/ttyACM0");
    EXPECT_EQ(config.baud, 115200);
    EXPECT_DOUBLE_EQ(config.timestamp_offset, 0.006);

    // 默认值：缺 baud / timestamp_offset 时回落
    TempConfigFile minimal("minimal", R"({"device": "/dev/pts/3"})");
    const auto config2 = receive_decoder::load_config(minimal.path());
    EXPECT_EQ(config2.device, "/dev/pts/3");
    EXPECT_EQ(config2.baud, 115200);
    EXPECT_DOUBLE_EQ(config2.timestamp_offset, 0.006);
}

TEST(ReceiveDecoderConfig, RejectsInvalidConfigs)
{
    TempConfigFile missing("missing", R"({"baud": 115200})");
    EXPECT_THROW(receive_decoder::load_config(missing.path()), std::runtime_error);

    TempConfigFile empty_device("empty_device", R"({"device": "", "baud": 115200})");
    EXPECT_THROW(receive_decoder::load_config(empty_device.path()), std::runtime_error);

    TempConfigFile bad_baud("bad_baud", R"({"device": "/dev/ttyACM0", "baud": 9600})");
    EXPECT_THROW(receive_decoder::load_config(bad_baud.path()), std::runtime_error);

    TempConfigFile bad_json("bad_json", R"({"device": )");
    EXPECT_THROW(receive_decoder::load_config(bad_json.path()), std::runtime_error);

    EXPECT_THROW(receive_decoder::load_config(
                     std::filesystem::temp_directory_path() / "receive_decoder_test_nonexistent.json"),
                 std::runtime_error);
}

// ---------------------------------------------------------------------------
// 7) Mock 配置解析（team_color 己方色语义；declare() fail-fast 纯函数部分）
//    敌色由 opposite(team_color) 推导（与真解码器同一原语），配置只认己方色。
// ---------------------------------------------------------------------------
TEST(MockReceiveDecoderConfig, ParsesTeamColor)
{
    TempConfigFile red("mock_red", R"({"team_color": "Red"})");
    EXPECT_EQ(receive_decoder::load_mock_config(red.path()).team_color, MyColor::Red);

    TempConfigFile blue("mock_blue", R"({"team_color": "Blue"})");
    EXPECT_EQ(receive_decoder::load_mock_config(blue.path()).team_color, MyColor::Blue);

    // 大小写变体 + 其余键仍正常解析
    TempConfigFile lower(
        "mock_lower", R"({"team_color": "blue", "rate_hz": 50, "rune_enable": 1, "yaw": 0.5})");
    const auto config = receive_decoder::load_mock_config(lower.path());
    EXPECT_EQ(config.team_color, MyColor::Blue);
    EXPECT_EQ(config.rate_hz, 50);
    EXPECT_TRUE(config.rune_enable);
    EXPECT_DOUBLE_EQ(config.yaw, 0.5);

    // 缺省：team_color 键缺失 → 默认 Red（我方红 → 敌方蓝）
    TempConfigFile absent("mock_absent", R"({"rate_hz": 100})");
    EXPECT_EQ(receive_decoder::load_mock_config(absent.path()).team_color, MyColor::Red);
}

TEST(MockReceiveDecoderConfig, RejectsInvalidTeamColor)
{
    TempConfigFile green("mock_green", R"({"team_color": "Green"})");
    EXPECT_THROW(receive_decoder::load_mock_config(green.path()), std::runtime_error);

    TempConfigFile bad_rate("mock_bad_rate", R"({"team_color": "Red", "rate_hz": 0})");
    EXPECT_THROW(receive_decoder::load_mock_config(bad_rate.path()), std::runtime_error);
}

TEST(MockReceiveDecoderConfig, IgnoresLegacyMyColorKey)
{
    // 旧键 my_color 静默忽略（不报错），team_color 缺省 Red——升级配置时以
    // declare() 日志打印的生效颜色为准（docs/MIGRATION_NOTES.md §10）。
    TempConfigFile legacy("mock_legacy", R"({"my_color": "Blue"})");
    EXPECT_EQ(receive_decoder::load_mock_config(legacy.path()).team_color, MyColor::Red);
}
