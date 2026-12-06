#include "foxglove_viz/image_publisher.hpp"

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <foxglove/foxglove.hpp>

#include "foxglove_viz/foxglove_server.hpp"
#include "foxglove_viz/viz_config.hpp"

namespace foxglove_viz
{

ImagePublisher::Ptr ImagePublisher::create(std::string_view topic)
{
    // 确保全局 WebSocket server 已启动（否则在关闭其他 DataPublisher 时，
    // 仅创建 ImagePublisher 不会触发 server 绑定端口）。
    (void)global_foxglove_server();

    auto channel_result = foxglove::schemas::CompressedImageChannel::create(topic);
    if (!channel_result.has_value())
    {
        throw std::runtime_error(
            std::string("failed to create Foxglove compressed image channel: ") +
            foxglove::strerror(channel_result.error()));
    }

    return Ptr(new ImagePublisher(std::move(channel_result.value())));
}

ImagePublisher::ImagePublisher(foxglove::schemas::CompressedImageChannel channel)
    : m_channel(std::move(channel))
{
}

bool ImagePublisher::publish_jpeg(const cv::Mat &bgr, std::string_view frame_id, int jpeg_quality)
{
    // 可视化总闸（config/visualize.json 的 enable，热重载）：关闭时零开销返回。
    if (!viz::enabled())
        return false;

    if (bgr.empty())
        return false;

    const int quality = std::clamp(jpeg_quality, 1, 100);

    std::vector<uchar> jpeg;
    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, quality};
    try
    {
        if (!cv::imencode(".jpg", bgr, jpeg, params))
            return false;
    }
    catch (const cv::Exception &)
    {
        // 可视化是调试设施：编码失败按发布失败处理，不向调用方抛异常。
        return false;
    }

    foxglove::schemas::CompressedImage message;
    message.frame_id = std::string(frame_id);
    message.data.assign(
        reinterpret_cast<const std::byte *>(jpeg.data()),
        reinterpret_cast<const std::byte *>(jpeg.data()) + jpeg.size());
    message.format = "jpeg";

    const foxglove::FoxgloveError error = m_channel.log(message);
    return error == foxglove::FoxgloveError::Ok;
}

} // namespace foxglove_viz
