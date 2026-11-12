// 串口 RX 帧解析器 —— 字节流 → 结构化 Packet 变体。
// 供 ReceiveDecoder 插件（T3）复用：有状态 StreamParser 跨 process() 调用维护缓冲，
// 处理半帧/粘包/帧间垃圾字节重同步；parse_stream 为无状态单次解析纯函数骨架。
#ifndef FRAME_PROTOCOL_PARSER_HPP_
#define FRAME_PROTOCOL_PARSER_HPP_

#include <cstddef>
#include <cstdint>
#include <variant>
#include <vector>

#include "protocol/packet.hpp"

namespace frame_protocol {

// RX 帧变体（parse_stream / StreamParser 的解析产物）
using Packet = std::variant<
    ReceivePacketVision,        // 0x5A
    ReceivePacketGimbalState,   // 0x5E
    ReceivePacketAllRobotHP,    // 0x5B
    ReceivePacketGameStatus,    // 0x5C
    ReceivePacketRobotStatus    // 0x5D
>;

// 有状态字节流解析器：跨多次 feed() 维护缓冲。
class StreamParser
{
public:
    // 喂入一段字节流，返回解析出的所有 CRC 校验通过的完整帧。
    // 尾部不完整帧（半帧）留待后续字节；帧头未知字节与坏 CRC 帧被丢弃并重同步。
    std::vector<Packet> feed(const uint8_t * data, std::size_t len);
    std::vector<Packet> feed(const std::vector<uint8_t> & bytes);

    void reset();

private:
    std::vector<uint8_t> m_buffer;
};

// 无状态单次解析纯函数（T3 复用骨架）：内部构造临时 StreamParser。
// 注意：跨调用的半帧无法经本接口保留，仅适用于单次完整字节流 / 单测。
std::vector<Packet> parse_stream(const std::vector<uint8_t> & bytes);

} // namespace frame_protocol

#endif // FRAME_PROTOCOL_PARSER_HPP_
