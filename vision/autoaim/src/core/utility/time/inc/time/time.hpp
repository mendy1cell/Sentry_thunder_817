#pragma once
#include <chrono>
#include <cstdint>
#include <array>

namespace timetool::detail
{

template <typename T>
concept DurationUnit = 
    std::same_as<T, std::chrono::nanoseconds> ||
    std::same_as<T, std::chrono::microseconds> ||
    std::same_as<T, std::chrono::milliseconds> ||
    std::same_as<T, std::chrono::seconds> ||
    std::same_as<T, std::chrono::minutes> ||
    std::same_as<T, std::chrono::hours>;

template <DurationUnit Target, DurationUnit...Units>
inline consteval std::size_t duration_unit_index()
{
    // 空包保护：sizeof...(Units) == 0（未提供任何 Unit）时编译期直接报错
    static_assert(sizeof...(Units) != 0, "The DurationUnit pack is null!");
    
    std::array<bool, sizeof...(Units)> matches = { std::same_as<Target, Units>... };
    for (std::size_t i = 0; i < matches.size(); ++i)
            if (matches[i])
                return i; // 找到后直接返回

    return sizeof...(Units); // 没找到时返回包的大小
}

template <DurationUnit Unit>
inline consteval const char* duration_suffix()
{
    constexpr const char* suffixes[] = {
        "ns", "µs", "ms", "s", "min", "h"
    };
    return suffixes[detail::duration_unit_index<
        Unit,
        std::chrono::nanoseconds,
        std::chrono::microseconds,
        std::chrono::milliseconds,
        std::chrono::seconds,
        std::chrono::minutes,
        std::chrono::hours>()];
}

} // namespace timetool::detail

// 工具函数 
namespace timetool
{
    // 从系统时钟（std::chrono::system_clock）获取的时间戳，精度为纳秒
    using Timestamp = std::chrono::time_point<std::chrono::system_clock>;

    /**
     * @brief 获取当前时间戳（纳秒）
     * @return 当前时间的纳秒时间戳
     */
    inline Timestamp now()
    {
        return std::chrono::system_clock::now();
    }

    /**
     * @brief 将统一时间戳转换为 epoch nanoseconds。
     * @param timestamp 统一时间戳
     * @return 从 epoch 开始的纳秒数
     */
    inline uint64_t to_epoch_nanoseconds(Timestamp timestamp)
    {
        return std::chrono::nanoseconds(timestamp.time_since_epoch()).count();
    }

    /**
     * @brief 计算两个时间戳的差值（前减后）
     * @tparam Duration std::chrono::duration 类型（如 milliseconds、seconds）
     * @param timestamp1 被减数时间戳（纳秒）
     * @param timestamp2 减数时间戳（纳秒）
     * @return 差值，转换为 Duration 单位的数值
     */
    template <timetool::detail::DurationUnit Unit>
    inline double minus(Timestamp timestamp1, Timestamp timestamp2)
    {
        auto diff = timestamp1 - timestamp2;
        return std::chrono::duration<double, typename Unit::period>(diff).count();
    }

    /**
     * @brief 计算两个时间戳的差值（前减后），单位为毫秒
     * @param timestamp1 被减数时间戳（纳秒）
     * @param timestamp2 减数时间戳（纳秒）
     * @return 时间差（毫秒）
     */
    inline double minus_ms(Timestamp timestamp1, Timestamp timestamp2)
    {
        return minus<std::chrono::milliseconds>(timestamp1, timestamp2);
    }
}
