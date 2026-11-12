#pragma once
// ============================================================================
// power_rune_adapt.hpp — detection→power_rune class map + is_big latch,
// extracted from RmTrackerManager.cpp power_rune path (plan integrate-power-rune
// T3 → T5 consolidation). Behavior-identical to the T3 inline code; this header
// makes the two state-machine pieces independently testable.
//
// Authority = plan "串联拓扑与全局约定":
//   - class 映射表: id==0→0 (未击打); id!=0→1 (已击打); 模式过滤:
//     is_big_rune 时丢弃 id==1、!is_big_rune 时丢弃 id==2
//     (ref RP-26Rune NNDetector.cpp:143-153 map_class_for_mode).
//   - is_big 升格闩锁 (approved deviation D3, 无窗口计数): rune 模式内任一帧
//     出现 id==2 → is_big=true 并保持; 退出 rune 模式重置。纯锁存，无窗口计数。
// ============================================================================

#include <optional>

namespace tracker_manager
{

// class 映射 + 模式过滤。raw_class_id 为检测侧 0/1/2；返回 nullopt 表示该检出
// 被模式过滤丢弃，否则返回映射后的 0/1（id==0→0, id!=0→1）。
[[nodiscard]] inline std::optional<int> mapRuneClassForPowerRune(int raw_class_id,
                                                                bool is_big_rune)
{
    // 模式过滤（与 T3 内联逐字符一致）：
    //   is_big_rune  -> 丢弃 id==1（小符已击打检出，大符模式下无效）
    //   !is_big_rune -> 丢弃 id==2（大符已击打检出，小符模式下无效）
    if ((is_big_rune && raw_class_id == 1) || (!is_big_rune && raw_class_id == 2))
        return std::nullopt;

    return (raw_class_id == 0) ? 0 : 1;
}

// is_big 升格闩锁（纯锁存，无窗口计数——批准偏差 D3）。任一帧出现 id==2 检出
// 即置位并保持；仅在退出 rune 模式时显式 reset。
struct PowerRuneBigLatch
{
    [[nodiscard]] bool value() const { return value_; }

    // 每帧调用一次；saw_class2 = 本帧是否存在 id==2 检出。置位后保持，不会
    // 因后续帧无 id==2 而自动回落（锁存语义，非窗口计数）。
    void onFrame(bool saw_class2)
    {
        if (saw_class2)
            value_ = true;
    }

    // 退出 rune 模式时显式复位（RmTrackerManager.cpp 非 rune 路径调用）。
    void reset() { value_ = false; }

private:
    bool value_ = false;
};

}  // namespace tracker_manager
