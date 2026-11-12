#pragma once

#include <memory>
#include <string_view>

#include <opencv2/core.hpp>

#include <foxglove/schemas.hpp>

namespace foxglove_viz
{

/// @brief JPEG 图像 publisher（Foxglove CompressedImage）。
///
/// 对齐库内其他 publisher 的 RAII 语义：create 工厂构造、禁拷贝禁移动、
/// 底层 channel 随对象析构释放；实例应作为长期成员持有（勿在循环内反复 create）。
/// 替代插件里裸用 foxglove::schemas::CompressedImageChannel 的模式：
/// 发布路径第一行内置可视化总闸（foxglove_viz::viz::enabled()，热重载），
/// 关闭时零开销返回 false。
class ImagePublisher final
{
public:
    using Ptr = std::shared_ptr<ImagePublisher>;

    /// @brief 创建 image publisher。
    /// @param topic Foxglove topic 名（如 "/image_front"）。
    /// @return publisher 智能指针。
    /// @throw std::runtime_error CompressedImageChannel::create 失败时抛出。
    static Ptr create(std::string_view topic);

    ImagePublisher(const ImagePublisher &) = delete;
    ImagePublisher &operator=(const ImagePublisher &) = delete;
    ImagePublisher(ImagePublisher &&other) = delete;
    ImagePublisher &operator=(ImagePublisher &&other) = delete;
    ~ImagePublisher() = default;

    /// @brief 发布一帧 BGR 图像（内部 imencode JPEG + CompressedImage log）。
    /// @param bgr BGR 图像。
    /// @param frame_id Foxglove frame 标识（一般填对应相机/坐标系名）。
    /// @param jpeg_quality JPEG 质量 [1, 100]，越界截断到该区间。
    /// @return 发布成功返回 true；总闸关闭、图像为空、编码失败或底层 log
    ///         失败返回 false。本函数不抛异常——可视化是调试设施，绝不让它
    ///         拖垮调用方插件。
    bool publish_jpeg(const cv::Mat &bgr, std::string_view frame_id, int jpeg_quality = 80);

private:
    explicit ImagePublisher(foxglove::schemas::CompressedImageChannel channel);

    foxglove::schemas::CompressedImageChannel m_channel;
};

} // namespace foxglove_viz
