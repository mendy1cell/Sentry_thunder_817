// viz_config_test: pure parse seam of the foxglove_viz visualize config
// (config/visualize.json). parseVizConfig is the same fail-fast parser the
// viz:: runtime singleton wraps (bad file -> WARNING + last good/defaults,
// never a crash); here we drive it directly with in-memory JSON
// (cv::FileStorage MEMORY, same technique as receive_decoder/config.hpp).
//
// Coverage contract (task: visualize config infrastructure):
//   1. full config parses correctly
//   2. minimal config (only "enable") uses built-in defaults
//   3. "enable" type error throws
//   4. "foxglove.port" out of range throws
//   5. modules missing key -> topic query false
//   6. nested module switches read correctly

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include <opencv2/core/persistence.hpp>

#include "foxglove_viz/viz_config.hpp"

namespace
{

using foxglove_viz::viz::VizConfig;

// Parse an in-memory JSON document (receive_decoder/config.hpp MEMORY style).
VizConfig parse_json(const std::string &json)
{
    const cv::FileStorage storage(json, cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!storage.isOpened())
        throw std::runtime_error("test fixture: failed to open test JSON");

    return foxglove_viz::viz::parseVizConfig(storage.root());
}

// Same shape as the shipped config/visualize.json (non-default values on
// purpose so defaults vs. parsed values are distinguishable).
const char *kFullConfig = R"({
    "enable": 1,
    "windows": { "enable": 1 },
    "foxglove": { "host": "127.0.0.1", "port": 9876 },
    "modules": {
        "detector": { "image_front": 1, "image_rear": 1, "metrics": 1 },
        "tracker":  { "state": 1, "pos": 1, "scene": 1 },
        "pnp":      { "armor_pose": 0, "reprojection": 0, "scene_raw": 0, "rune_pose": 0 }
    }
})";

// 1. Full config parses correctly.
TEST(VizConfigTest, ParsesFullConfig)
{
    const VizConfig config = parse_json(kFullConfig);

    EXPECT_TRUE(config.enable);
    EXPECT_TRUE(config.windows_enable);
    EXPECT_EQ(config.host, "127.0.0.1");
    EXPECT_EQ(config.port, 9876);

    ASSERT_EQ(config.modules.size(), 3u);
}

// 2. Minimal config (only "enable") uses built-in defaults for everything else.
TEST(VizConfigTest, MinimalConfigUsesDefaults)
{
    const VizConfig config = parse_json(R"({ "enable": 0 })");

    EXPECT_FALSE(config.enable);
    EXPECT_TRUE(config.windows_enable);
    EXPECT_EQ(config.host, "0.0.0.0");
    EXPECT_EQ(config.port, 8765);
    EXPECT_TRUE(config.modules.empty());
}

// Empty object: every key falls back to its default.
TEST(VizConfigTest, EmptyConfigUsesDefaults)
{
    const VizConfig config = parse_json("{}");

    EXPECT_TRUE(config.enable);
    EXPECT_TRUE(config.windows_enable);
    EXPECT_EQ(config.host, "0.0.0.0");
    EXPECT_EQ(config.port, 8765);
    EXPECT_TRUE(config.modules.empty());
}

// 3. "enable" type errors throw std::runtime_error with the [VizConfig] prefix.
TEST(VizConfigTest, EnableTypeErrorThrows)
{
    for (const char *bad : {R"({ "enable": "yes" })", R"({ "enable": 1.5 })"})
    {
        try
        {
            parse_json(bad);
            FAIL() << "expected std::runtime_error for: " << bad;
        }
        catch (const std::runtime_error &e)
        {
            EXPECT_NE(std::string(e.what()).find("[VizConfig]"), std::string::npos)
                << "message missing [VizConfig] prefix: " << e.what();
        }
    }
}

// 4. "foxglove.port" out of the uint16 range (or 0) throws; boundaries pass.
TEST(VizConfigTest, PortOutOfRangeThrows)
{
    EXPECT_THROW(parse_json(R"({ "foxglove": { "port": 0 } })"), std::runtime_error);
    EXPECT_THROW(parse_json(R"({ "foxglove": { "port": 70000 } })"), std::runtime_error);
    EXPECT_THROW(parse_json(R"({ "foxglove": { "port": -1 } })"), std::runtime_error);

    EXPECT_EQ(parse_json(R"({ "foxglove": { "port": 1 } })").port, 1u);
    EXPECT_EQ(parse_json(R"({ "foxglove": { "port": 65535 } })").port, 65535u);
}

// 5. Missing module/key queries report the topic disabled (return false).
TEST(VizConfigTest, MissingModuleKeyDisablesTopic)
{
    const VizConfig config = parse_json(kFullConfig);

    // Pure parse layer: unknown module/key simply absent from the map.
    EXPECT_EQ(config.modules.count("no_such_module"), 0u);
    ASSERT_NE(config.modules.find("detector"), config.modules.end());
    EXPECT_EQ(config.modules.at("detector").count("no_such_key"), 0u);

    // Runtime singleton layer (reads the shipped <repo>/config/visualize.json
    // via the same executable-relative rule as main.cpp): missing module or
    // missing key inside an existing module both report disabled.
    EXPECT_FALSE(foxglove_viz::viz::topic_enabled("no_such_module", "image_front"));
    EXPECT_FALSE(foxglove_viz::viz::topic_enabled("detector", "no_such_key"));
    EXPECT_FALSE(foxglove_viz::viz::topic_enabled(nullptr, "image_front"));
    EXPECT_FALSE(foxglove_viz::viz::topic_enabled("detector", nullptr));
}

// 6. Nested module switches are read with the right module.key granularity.
TEST(VizConfigTest, NestedModuleSwitchesReadCorrectly)
{
    const VizConfig config = parse_json(kFullConfig);

    EXPECT_TRUE(config.modules.at("detector").at("image_front"));
    EXPECT_TRUE(config.modules.at("detector").at("image_rear"));
    EXPECT_TRUE(config.modules.at("detector").at("metrics"));

    EXPECT_TRUE(config.modules.at("tracker").at("state"));
    EXPECT_TRUE(config.modules.at("tracker").at("pos"));
    EXPECT_TRUE(config.modules.at("tracker").at("scene"));

    EXPECT_FALSE(config.modules.at("pnp").at("armor_pose"));
    EXPECT_FALSE(config.modules.at("pnp").at("reprojection"));
    EXPECT_FALSE(config.modules.at("pnp").at("scene_raw"));
    EXPECT_FALSE(config.modules.at("pnp").at("rune_pose"));
}

// A switch inside a module with a wrong type is a parse error, not a default.
TEST(VizConfigTest, ModuleSwitchTypeErrorThrows)
{
    EXPECT_THROW(
        parse_json(R"({ "modules": { "detector": { "image_front": "on" } } })"),
        std::runtime_error);
}

// Singleton smoke invariants only — assertions must hold for ANY valid
// visualize.json content, so the test stays robust against config edits.
TEST(VizConfigTest, SingletonInvariants)
{
    EXPECT_FALSE(foxglove_viz::viz::host().empty());
    EXPECT_GE(foxglove_viz::viz::port(), 1u);
    EXPECT_LE(foxglove_viz::viz::port(), 65535u);

    // windows_enabled() is the one-shot read used by main (ImgViz::init); it
    // must stay stable across calls within a process.
    EXPECT_EQ(foxglove_viz::viz::windows_enabled(), foxglove_viz::viz::windows_enabled());
}

} // namespace
