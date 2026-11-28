// T5-gen2 — ThunderDetector pure packing seam: NetArmorResult -> NNArmorInfo.
//
// Deterministic by construction: no model load, no file I/O, no timing —
// only thunder::packNetArmorResults plus the identity-lock tables it guards.
// Covers (plan task 5 acceptance + failure QA):
//   happy : field copy, num = armor_id IDENTITY (all 9 classes), color_id
//           0->Blue / 1->Red / 2->White, point order TL,BL,BR,TR preserved,
//           ROI offsets applied
//   guard : class_name/armor_id mismatch -> result DROPPED (model-retrain /
//           lib table drift protection), malformed shapes dropped, unknown
//           color dropped, empty input -> empty output
//   lock  : thunder::kLibClassNamesZh pinned to the lib's verified order
//           (network_postprocess.hpp:35) and sized to ArmorClass
#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include <opencv2/core.hpp>

#include "ThunderDetector.hpp"
#include "common/roi_guard.hpp"
#include "type/ArmorClass.hpp"

namespace
{

// TL, BL, BR, TR — the lib's documented point order (== gen1's order).
NetArmorResult makeResult(int armor_id, int color_id, int size)
{
    NetArmorResult r;
    r.points = {{10.0, 20.0}, {10.0, 60.0}, {50.0, 60.0}, {50.0, 20.0}};
    r.armor_id = armor_id;
    r.color_id = color_id;
    r.size = size;
    r.score = 0.9;
    r.class_name = thunder::kLibClassNamesZh[static_cast<std::size_t>(armor_id)];
    return r;
}

}  // namespace

// --------------------------------------------------------------------------
// happy path
// --------------------------------------------------------------------------

TEST(ThunderPack, FieldCopyPointOrderAndRoiRestore)
{
    const std::vector<NetArmorResult> inputs = {makeResult(3, 1, 0)};  // 3号步兵, red, small
    int dropped = -1;
    const std::vector<NNArmorInfo> out = thunder::packNetArmorResults(inputs, 0, 112, &dropped);

    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(dropped, 0);
    EXPECT_EQ(out[0].num, 3);            // identity, not a remap
    EXPECT_EQ(out[0].size, 0);
    EXPECT_EQ(out[0].nn_color, NNArmorInfo::NNColor::Red);

    ASSERT_EQ(out[0].end_points.size(), 4u);
    // Same order in, same order out — TL, BL, BR, TR (+0 x, +112 y ROI restore).
    EXPECT_DOUBLE_EQ(out[0].end_points[0].x, 10.0);
    EXPECT_DOUBLE_EQ(out[0].end_points[0].y, 20.0 + 112.0);
    EXPECT_DOUBLE_EQ(out[0].end_points[1].x, 10.0);
    EXPECT_DOUBLE_EQ(out[0].end_points[1].y, 60.0 + 112.0);
    EXPECT_DOUBLE_EQ(out[0].end_points[2].x, 50.0);
    EXPECT_DOUBLE_EQ(out[0].end_points[2].y, 60.0 + 112.0);
    EXPECT_DOUBLE_EQ(out[0].end_points[3].x, 50.0);
    EXPECT_DOUBLE_EQ(out[0].end_points[3].y, 20.0 + 112.0);
}

TEST(ThunderPack, RoiOffsetXAppliedToo)
{
    const std::vector<NNArmorInfo> out =
        thunder::packNetArmorResults({makeResult(0, 0, 1)}, 7, 9, nullptr);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_DOUBLE_EQ(out[0].end_points[0].x, 10.0 + 7.0);
    EXPECT_DOUBLE_EQ(out[0].end_points[0].y, 20.0 + 9.0);
}

TEST(ThunderPack, ColorMappingBlueRedWhite)
{
    EXPECT_EQ(thunder::packNetArmorResults({makeResult(1, 0, 1)}, 0, 0)[0].nn_color,
              NNArmorInfo::NNColor::Blue);
    EXPECT_EQ(thunder::packNetArmorResults({makeResult(1, 1, 1)}, 0, 0)[0].nn_color,
              NNArmorInfo::NNColor::Red);
    // White armor (color_id == 2) passes through as White — the 5-frame
    // temporal filter lives INSIDE the lib and must not be reimplemented.
    EXPECT_EQ(thunder::packNetArmorResults({makeResult(5, 2, 0)}, 0, 0)[0].nn_color,
              NNArmorInfo::NNColor::White);
}

TEST(ThunderPack, IdentityNumAcrossAllNineClasses)
{
    for (int id = 0; id < kArmorClassCount; ++id) {
        const std::vector<NNArmorInfo> out =
            thunder::packNetArmorResults({makeResult(id, 1, 0)}, 0, 0);
        ASSERT_EQ(out.size(), 1u) << "armor_id=" << id;
        EXPECT_EQ(out[0].num, id) << "num must equal armor_id verbatim (identity mapping)";
    }
}

TEST(ThunderPack, EmptyInputGivesEmptyOutput)
{
    int dropped = -1;
    const std::vector<NNArmorInfo> out = thunder::packNetArmorResults({}, 0, 112, &dropped);
    EXPECT_TRUE(out.empty());
    EXPECT_EQ(dropped, 0);
}

// --------------------------------------------------------------------------
// guards (drop policy: LOG(ERROR) + skip, never throw, never re-label)
// --------------------------------------------------------------------------

TEST(ThunderPack, ClassNameMismatchDropped)
{
    NetArmorResult swapped = makeResult(0, 1, 0);  // armor_id 0 = 哨兵
    swapped.class_name = "英雄";                    // ...but named 英雄 (index 1)
    NetArmorResult honest = makeResult(4, 1, 0);    // 4号步兵, consistent

    int dropped = 0;
    const std::vector<NNArmorInfo> out =
        thunder::packNetArmorResults({swapped, honest}, 0, 0, &dropped);
    ASSERT_EQ(out.size(), 1u);  // mismatched entry dropped, honest one kept
    EXPECT_EQ(out[0].num, 4);
    EXPECT_EQ(dropped, 1);
}

TEST(ThunderPack, MalformedResultsDropped)
{
    NetArmorResult bad_id_low = makeResult(3, 1, 0);
    bad_id_low.armor_id = -1;
    NetArmorResult bad_id_high = makeResult(3, 1, 0);
    bad_id_high.armor_id = kArmorClassCount;  // 9 — past the table
    NetArmorResult bad_points = makeResult(3, 1, 0);
    bad_points.points.pop_back();             // 3 points, not 4
    NetArmorResult bad_color = makeResult(3, 3, 0);  // purple (lib filters it; defensive here)

    for (const NetArmorResult & bad : {bad_id_low, bad_id_high, bad_points, bad_color}) {
        int dropped = 0;
        const std::vector<NNArmorInfo> out =
            thunder::packNetArmorResults({bad, makeResult(2, 1, 0)}, 0, 0, &dropped);
        EXPECT_EQ(out.size(), 1u) << "only the valid neighbor survives";
        EXPECT_EQ(dropped, 1);
    }
}

// --------------------------------------------------------------------------
// identity lock — pin the header tables to the VERIFIED lib order
// (network_postprocess.hpp:35 m_armor_names). If the lib table changes and
// this header is not updated, this goes red BEFORE any robot fires.
// --------------------------------------------------------------------------

TEST(ThunderIdentityLock, LibClassNamesZhPinnedToVerifiedLibOrder)
{
    ASSERT_EQ(thunder::kLibClassNamesZh.size(), static_cast<std::size_t>(kArmorClassCount));
    EXPECT_EQ(kArmorClassCount, 9);

    const std::vector<std::string> verified = {
        "哨兵", "英雄", "工程", "3号步兵", "4号步兵", "5号步兵", "前哨站", "基地（底部）", "基地（顶部）"};
    for (std::size_t i = 0; i < verified.size(); ++i)
        EXPECT_STREQ(thunder::kLibClassNamesZh[i], verified[i].c_str()) << "index " << i;
}

TEST(ThunderIdentityLock, AuthorityTableCoversEveryClass)
{
    // The ASCII authority table (ArmorClass.hpp) must cover every armor_id the
    // identity mapping can emit — the viz label indexes it unchecked-by-lint.
    ASSERT_EQ(kArmorClassNames.size(), static_cast<std::size_t>(kArmorClassCount));
    for (std::size_t i = 0; i < kArmorClassNames.size(); ++i)
        EXPECT_STRNE(kArmorClassNames[i], "") << "index " << i;
}

// --------------------------------------------------------------------------
// color-semantics lock — ECS enemy-color -> lib my-color translation
// (SEMANTIC-INVERSION bug fix). ECSData.enemy_color carries the serial 0x5A
// detect_color = ENEMY color: gen1 packArmorInfos KEEPS armors matching it
// (nn_detector.cpp:167-170, pinned by nn_decode_test.cpp
// ColorFilterDropsMismatch — detect_color=Red drops a BLUE object). The lib's
// my_color is OUR color: 1 = we are blue (lib keeps red), 0 = we are red
// (lib keeps blue), network_postprocess.cpp:184-186. The translation is the
// inverse mapping; if it is ever reverted to a direct static_cast the lib
// filter flips to the wrong side and these cases go red.
// --------------------------------------------------------------------------

TEST(ThunderColorSemantics, EnemyRedTranslatesToLibWeAreBlue)
{
    // Enemy = Red (0) -> we are blue -> lib keeps RED armors (the enemy side).
    EXPECT_EQ(thunder::ecsEnemyColorToLibMyColor(MyColor::Red), 1);
}

TEST(ThunderColorSemantics, EnemyBlueTranslatesToLibWeAreRed)
{
    // Enemy = Blue (1) -> we are red -> lib keeps BLUE armors (the enemy side).
    EXPECT_EQ(thunder::ecsEnemyColorToLibMyColor(MyColor::Blue), 0);
}

// --------------------------------------------------------------------------
// T7-gen2 — RearThunderDetector wiring (plan task 7): the subclass must swap
// imageTopic()/nnTopic() to the rear chain constants and keep the rune branch
// off. The ctor is context-free (only stores its config file name), so a
// default-constructed instance is probed directly; the protected hooks are
// exposed through a test-local subclass. Topic strings are compile-time
// constants from plugin_topics.hpp (single source of truth) — a wrong topic
// string fails here BEFORE any runtime wiring can silently merge buffers.
// --------------------------------------------------------------------------
#include "plugin_topics.hpp"

namespace
{

class RearThunderDetectorProbe : public RearThunderDetector
{
public:
    using RearThunderDetector::hasRuneBranch;
    using RearThunderDetector::imageTopic;
    using RearThunderDetector::nnTopic;
};

}  // namespace

TEST(RearThunderDetector, TopicsResolveToRearChain)
{
    RearThunderDetectorProbe det;
    EXPECT_STREQ(det.imageTopic(), plugin_topics::kImageRear);
    EXPECT_STREQ(det.nnTopic(), plugin_topics::kNnRear);
}

TEST(RearThunderDetector, RuneBranchStaysOff)
{
    // Armor-only rear chain: the inherited default (false) must remain —
    // plan task 8's rune branch is a front-camera concern only.
    EXPECT_FALSE(RearThunderDetectorProbe().hasRuneBranch());
}

TEST(RearThunderDetector, IsAThunderDetector)
{
    // Subtype relationship locks the inheritance path: all gen2 constraints
    // (try_pop, lazy model load, member endpoint cache, foxglove telemetry)
    // are inherited by construction, not re-implemented.
    static_assert(std::is_base_of_v<ThunderDetector, RearThunderDetector>,
                  "RearThunderDetector must derive from ThunderDetector");
    EXPECT_TRUE(true);  // static_assert is the test
}

// --------------------------------------------------------------------------
// T8-gen2 — rune packing seam: NetRuneResult -> NNRuneInfo (plan task 8).
// --------------------------------------------------------------------------

namespace
{

// 5 DISTINCT keypoints so any field transposition fails the mapping asserts.
// Lib point order is top, left, R, right, bottom (network_postprocess.cpp:923).
NetRuneResult makeRuneResult(int class_id)
{
    NetRuneResult r;
    r.points = {{1.0, 2.0}, {3.0, 4.0}, {5.0, 6.0}, {7.0, 8.0}, {9.0, 10.0}};
    r.top = r.points[0];       // (1,2)
    r.left = r.points[1];      // (3,4)
    r.point_R = r.points[2];   // (5,6)
    r.right = r.points[3];     // (7,8)
    r.bottom = r.points[4];    // (9,10)
    r.class_id = class_id;
    r.score = 0.9;
    return r;
}

}  // namespace

TEST(ThunderRunePack, FivePointMappingOrderPreserved)
{
    const std::vector<NNRuneInfo> out = thunder::packNetRuneResults({makeRuneResult(1)});
    ASSERT_EQ(out.size(), 1u);

    // Downstream rune-solver contract (RmTrackerManager.cpp:170-175):
    //   pts[0]=point_R, pts[1]=left, pts[2]=top, pts[3]=right, pts[4]=bottom.
    // The repack places each lib keypoint into the matching NNRuneInfo field;
    // any transposition reds here.
    EXPECT_EQ(out[0].point_R, cv::Point(5, 6));
    EXPECT_EQ(out[0].left, cv::Point(3, 4));
    EXPECT_EQ(out[0].top, cv::Point(1, 2));
    EXPECT_EQ(out[0].right, cv::Point(7, 8));
    EXPECT_EQ(out[0].bottom, cv::Point(9, 10));
}

TEST(ThunderRunePack, ClassIdCarriedVerbatim)
{
    const std::vector<NNRuneInfo> out =
        thunder::packNetRuneResults({makeRuneResult(0), makeRuneResult(2)});
    ASSERT_EQ(out.size(), 2u);
    EXPECT_EQ(out[0].class_id, 0);  // 未激活
    EXPECT_EQ(out[1].class_id, 2);  // 大符已激活
}

TEST(ThunderRunePack, EmptyResultsYieldLostFrame)
{
    // gen1 parity: downstream reads is_lost = nn_rune_infos.empty()
    // (RmTrackerManager.cpp:165). Empty lib output must repack to empty so
    // the rune solver sees is_lost == true.
    const std::vector<NNRuneInfo> out = thunder::packNetRuneResults({});
    EXPECT_TRUE(out.empty());
}

// --------------------------------------------------------------------------
// ROI cross-config startup guard (redundancy-cleanup task 3): the detector's
// ROI restore offset must equal the camera manager's hardware-AOI offset, else
// PnP full-frame coords are systematically biased with no error (silent
// drift). loadCameraRoi/assertRoiConsistent resolve real config files via
// common::pluginConfigPath (/proc/self/exe -> <repo>/config/plugins), so these
// tests pin the LIVE production values — not copies. (Before the gen1
// retirement, RearThunderDetector's declare was exercised by no runtime
// profile — the rear slot still ran the gen1 plugin — so these gtests were
// the only lock on the rear-side logic; the gen1 retirement wired
// RearThunderDetector into both production profiles, but the gtests stay as
// the direct, profile-independent lock.)
// --------------------------------------------------------------------------

TEST(RoiGuard, LoadsProductionFrontCameraRoi)
{
    const common::RoiSpec roi = common::loadCameraRoi("CameraManager.json");
    EXPECT_EQ(roi.offset_x, 0);
    EXPECT_EQ(roi.offset_y, 112);
    EXPECT_EQ(roi.width, 1440);
    EXPECT_EQ(roi.height, 800);
}

TEST(RoiGuard, LoadsProductionRearCameraRoi)
{
    const common::RoiSpec roi = common::loadCameraRoi("RearCameraManager.json");
    EXPECT_EQ(roi.offset_x, 0);
    EXPECT_EQ(roi.offset_y, 0);
    EXPECT_EQ(roi.width, 1440);
    EXPECT_EQ(roi.height, 1024);
}

TEST(RoiGuard, ConsistentOffsetsDoNotThrow)
{
    EXPECT_NO_THROW(common::assertRoiConsistent(0, 112, "ThunderDetector", "CameraManager.json"));
    EXPECT_NO_THROW(
        common::assertRoiConsistent(0, 0, "RearThunderDetector", "RearCameraManager.json"));
}

TEST(RoiGuard, MismatchedFrontOffsetThrowsWithBothValues)
{
    try {
        common::assertRoiConsistent(0, 120, "ThunderDetector", "CameraManager.json");
        FAIL() << "expected assertRoiConsistent to throw on (0,120) vs front AOI (0,112)";
    } catch (const std::exception & e) {
        const std::string msg = e.what();
        EXPECT_NE(msg.find("ThunderDetector"), std::string::npos);
        EXPECT_NE(msg.find("(0,120)"), std::string::npos);
        EXPECT_NE(msg.find("(0,112)"), std::string::npos);
    }
}

TEST(RoiGuard, MismatchedRearOffsetThrowsWithBothValues)
{
    // RearThunderDetector.json (0,0) vs a mutated rear AOI — covers the rear
    // name -> RearCameraManager.json selection without needing a live profile.
    try {
        common::assertRoiConsistent(2, 0, "RearThunderDetector", "RearCameraManager.json");
        FAIL() << "expected assertRoiConsistent to throw on (2,0) vs rear AOI (0,0)";
    } catch (const std::exception & e) {
        const std::string msg = e.what();
        EXPECT_NE(msg.find("RearThunderDetector"), std::string::npos);
        EXPECT_NE(msg.find("(2,0)"), std::string::npos);
        EXPECT_NE(msg.find("(0,0)"), std::string::npos);
    }
}

TEST(RoiGuard, MissingCameraConfigThrows)
{
    try {
        (void)common::loadCameraRoi("NoSuchCameraManager.json");
        FAIL() << "expected loadCameraRoi to throw for a missing config";
    } catch (const std::exception &) {
        // expected — the missing file must surface as std::runtime_error, not a crash
    }
}

// ---------------------------------------------------------------------------
// FrameDelay — one-frame delay line pairing the async infer result (which the
// lib returns one call late) with the frame it actually belongs to.
// ---------------------------------------------------------------------------

TEST(FrameDelay, FirstCallHasNoPreviousSoStartupResultIsDiscarded)
{
    thunder::FrameDelay<int> delay;
    EXPECT_FALSE(delay.holding());
    EXPECT_FALSE(delay.exchange(1).has_value());
    EXPECT_TRUE(delay.holding());
}

TEST(FrameDelay, ReturnsTheFramePassedOnThePreviousCall)
{
    thunder::FrameDelay<int> delay;
    (void)delay.exchange(10);
    const auto p1 = delay.exchange(11);
    const auto p2 = delay.exchange(12);
    ASSERT_TRUE(p1.has_value());
    ASSERT_TRUE(p2.has_value());
    EXPECT_EQ(*p1, 10);  // result returned on call 2 belongs to frame 10 ...
    EXPECT_EQ(*p2, 11);  // ... and on call 3 to frame 11: never the current frame
}

TEST(FrameDelay, ResetDropsHeldFrameSoNextResultIsDiscarded)
{
    // Rune mode bypasses the armor model while an async result is still in
    // flight; after reset() the first armor call must not pair that stale
    // result with any frame.
    thunder::FrameDelay<int> delay;
    (void)delay.exchange(1);
    (void)delay.exchange(2);
    delay.reset();
    EXPECT_FALSE(delay.holding());
    EXPECT_FALSE(delay.exchange(3).has_value());
    const auto p = delay.exchange(4);
    ASSERT_TRUE(p.has_value());
    EXPECT_EQ(*p, 3);
}

TEST(FrameDelay, MovesNonCopyableFrames)
{
    thunder::FrameDelay<std::unique_ptr<int>> delay;
    (void)delay.exchange(std::make_unique<int>(7));
    auto prev = delay.exchange(std::make_unique<int>(8));
    ASSERT_TRUE(prev.has_value());
    ASSERT_NE(*prev, nullptr);
    EXPECT_EQ(**prev, 7);
}
