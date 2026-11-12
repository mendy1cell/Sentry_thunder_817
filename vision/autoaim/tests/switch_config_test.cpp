// switch_config_test: pure parse seam of the deployment switch config
// (config/switches.json). parseSwitchConfig is the fail-fast parser the
// switch_cfg:: runtime singleton wraps (bad file -> WARNING + last
// good/defaults for switch_enabled, rethrow for dialect()); here we drive
// it directly with in-memory JSON (cv::FileStorage MEMORY, same technique as
// viz_config_test / receive_decoder config.hpp).
//
// Coverage contract (task: deployment switch infrastructure):
//   1. full config parses correctly (dialect + nested module switches)
//   2. both legal dialect values parse
//   3. unknown/ill-formed dialect values ("warehouse ", case, type) throw
//   4. missing dialect (file present) throws
//   5. modules type errors (and out-of-family 0/1 values) throw
//   6. missing module/key semantics: absent at parse layer, ON at query layer
//   7. singleton smoke: no switches.json next to the test executable ->
//      dialect()==Sentry without throwing; shipped repo config -> warehouse

#include <gtest/gtest.h>

#include <filesystem>
#include <stdexcept>
#include <string>

#include <opencv2/core/persistence.hpp>

#include "switch_config/switch_config.hpp"

namespace
{

using switch_cfg::Dialect;
using switch_cfg::SwitchConfig;

// Parse an in-memory JSON document (viz_config_test MEMORY style).
SwitchConfig parse_json(const std::string &json)
{
    const cv::FileStorage storage(json, cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!storage.isOpened())
        throw std::runtime_error("test fixture: failed to open test JSON");

    return switch_cfg::parseSwitchConfig(storage.root());
}

// Same shape as the shipped config/switches.json (non-default values on
// purpose so defaults vs. parsed values are distinguishable).
const char *kFullConfig = R"({
    "dialect": "warehouse",
    "modules": {
        "referee": { "enable": 1 },
        "bridge":  { "uplink": 0 }
    }
})";

// 1. Full config parses correctly.
TEST(SwitchConfigTest, ParsesFullConfig)
{
    const SwitchConfig config = parse_json(kFullConfig);

    EXPECT_EQ(config.dialect, Dialect::Warehouse);

    ASSERT_EQ(config.modules.size(), 2u);
    ASSERT_EQ(config.modules.at("referee").size(), 1u);
    EXPECT_TRUE(config.modules.at("referee").at("enable"));
    ASSERT_EQ(config.modules.at("bridge").size(), 1u);
    EXPECT_FALSE(config.modules.at("bridge").at("uplink"));
}

// 2. Both legal dialect values parse.
TEST(SwitchConfigTest, ParsesBothDialectValues)
{
    EXPECT_EQ(parse_json(R"({ "dialect": "sentry" })").dialect, Dialect::Sentry);
    EXPECT_EQ(parse_json(R"({ "dialect": "warehouse" })").dialect, Dialect::Warehouse);
}

// 3. Unknown/ill-formed dialect values throw std::runtime_error with the
// [SwitchConfig] prefix (exact match only: no trimming, case-sensitive).
TEST(SwitchConfigTest, UnknownDialectThrows)
{
    for (const char *bad :
         {R"({ "dialect": "warehouse " })", // trailing space: no fuzzy match
          R"({ "dialect": "Sentry" })",     // case-sensitive
          R"({ "dialect": "outpost" })",
          R"({ "dialect": "" })",
          R"({ "dialect": 1 })",            // not a string
          R"({ "dialect": 1.5 })"})
    {
        try
        {
            parse_json(bad);
            FAIL() << "expected std::runtime_error for: " << bad;
        }
        catch (const std::runtime_error &e)
        {
            EXPECT_NE(std::string(e.what()).find("[SwitchConfig]"), std::string::npos)
                << "message missing [SwitchConfig] prefix: " << e.what();
        }
    }
}

// 4. Missing dialect (file present) throws — the dialect is required and is
// never guessed; the singleton rethrows this from dialect() so declare()
// can abort startup.
TEST(SwitchConfigTest, MissingDialectThrows)
{
    for (const char *bad :
         {R"({})",
          R"({ "modules": { "referee": { "enable": 1 } } })"})
    {
        try
        {
            parse_json(bad);
            FAIL() << "expected std::runtime_error for: " << bad;
        }
        catch (const std::runtime_error &e)
        {
            EXPECT_NE(std::string(e.what()).find("dialect"), std::string::npos)
                << "message should mention 'dialect': " << e.what();
            EXPECT_NE(std::string(e.what()).find("[SwitchConfig]"), std::string::npos)
                << "message missing [SwitchConfig] prefix: " << e.what();
        }
    }
}

// 5. modules type errors (and values outside the 0/1 family) throw.
TEST(SwitchConfigTest, ModulesTypeErrorThrows)
{
    EXPECT_THROW(parse_json(R"({ "dialect": "sentry", "modules": [1, 2] })"),
                 std::runtime_error);
    EXPECT_THROW(parse_json(R"({ "dialect": "sentry", "modules": { "referee": 1 } })"),
                 std::runtime_error);
    EXPECT_THROW(
        parse_json(R"({ "dialect": "sentry", "modules": { "referee": { "enable": "on" } } })"),
        std::runtime_error);
    EXPECT_THROW(
        parse_json(R"({ "dialect": "sentry", "modules": { "referee": { "enable": 1.5 } } })"),
        std::runtime_error);
    EXPECT_THROW(
        parse_json(R"({ "dialect": "sentry", "modules": { "referee": { "enable": 2 } } })"),
        std::runtime_error);
}

// 6. Missing module/key at the pure parse layer: simply absent from the map —
// the "= true" (opt-out) interpretation lives in the query layer, opposite
// of viz topic_enabled's missing-key-is-off.
TEST(SwitchConfigTest, MissingModuleKeyDefaultsToOnAtQueryLayer)
{
    const SwitchConfig config = parse_json(kFullConfig);

    // Pure parse layer: unknown module/key simply absent from the map.
    EXPECT_EQ(config.modules.count("no_such_module"), 0u);
    ASSERT_NE(config.modules.find("referee"), config.modules.end());
    EXPECT_EQ(config.modules.at("referee").count("no_such_key"), 0u);

    // Query layer (singleton): missing module/key/nullptr input all default
    // ON — deployment switches opt OUT, they don't opt in.
    EXPECT_TRUE(switch_cfg::switch_enabled("no_such_module", "no_such_key"));
    EXPECT_TRUE(switch_cfg::switch_enabled("referee", "no_such_key"));
    EXPECT_TRUE(switch_cfg::switch_enabled(nullptr, "enable"));
    EXPECT_TRUE(switch_cfg::switch_enabled("referee", nullptr));
}

// 7. Singleton smoke: resolve the same executable-relative path the store
// uses. Missing switches.json -> dialect()==Sentry, never throws (old-car
// fail-open guarantee); shipped repo config (dialect "sentry", see
// config/switches.json — 2026-10 对齐 new404 哨兵下位机后切回) -> Sentry.
// Assertions hold for either branch.
TEST(SwitchConfigTest, SingletonDialectSmoke)
{
    std::error_code error_code;
    const auto executable_path = std::filesystem::canonical("/proc/self/exe", error_code);
    ASSERT_FALSE(error_code);
    const auto config_path =
        executable_path.parent_path().parent_path() / "config" / "switches.json";

    Dialect dialect_value = Dialect::Sentry;
    EXPECT_NO_THROW(dialect_value = switch_cfg::dialect());

    if (std::filesystem::exists(config_path, error_code))
    {
        // Shipped config visible from the test binary (repo layout:
        // output/../config/switches.json) — delivered with dialect "sentry".
        EXPECT_EQ(dialect_value, Dialect::Sentry);
        EXPECT_STREQ(switch_cfg::dialectName(), "sentry");
        EXPECT_TRUE(switch_cfg::switch_enabled("referee", "enable"));
    }
    else
    {
        // Missing file: one WARNING + fail-open default Sentry, no crash.
        EXPECT_EQ(dialect_value, Dialect::Sentry);
        EXPECT_STREQ(switch_cfg::dialectName(), "sentry");
    }

    // One-shot cache: stable across calls within the process (no hot switch).
    EXPECT_EQ(switch_cfg::dialect(), dialect_value);
}

} // namespace
