// 串口 RX 帧解析器实现 —— 帧状态机：帧头(1B) → 定长 payload → CRC16。
// 帧长由帧头字节唯一确定（冻结协议无显式长度域）。

#include "protocol/parser.hpp"

#include <cstddef>
#include <cstdint>

#include "protocol/crc.hpp"

namespace frame_protocol {
namespace {

// 帧头 → 帧长（含 1B 帧头 + 2B checksum）
bool frame_size(uint8_t header, std::size_t & size)
{
    switch (header) {
        case 0x5A: size = sizeof(ReceivePacketVision); return true;
        case 0x5E: size = sizeof(ReceivePacketGimbalState); return true;
        case 0x5B: size = sizeof(ReceivePacketAllRobotHP); return true;
        case 0x5C: size = sizeof(ReceivePacketGameStatus); return true;
        case 0x5D: size = sizeof(ReceivePacketRobotStatus); return true;
        default: return false;
    }
}

Packet decode(uint8_t header, const uint8_t * data)
{
    switch (header) {
        case 0x5A: return fromVector<ReceivePacketVision>(std::vector<uint8_t>(data, data + sizeof(ReceivePacketVision)));
        case 0x5E: return fromVector<ReceivePacketGimbalState>(std::vector<uint8_t>(data, data + sizeof(ReceivePacketGimbalState)));
        case 0x5B: return fromVector<ReceivePacketAllRobotHP>(std::vector<uint8_t>(data, data + sizeof(ReceivePacketAllRobotHP)));
        case 0x5C: return fromVector<ReceivePacketGameStatus>(std::vector<uint8_t>(data, data + sizeof(ReceivePacketGameStatus)));
        case 0x5D: return fromVector<ReceivePacketRobotStatus>(std::vector<uint8_t>(data, data + sizeof(ReceivePacketRobotStatus)));
        default: return ReceivePacketVision{}; // 不可达（frame_size 已门控）
    }
}

} // namespace

std::vector<Packet> StreamParser::feed(const uint8_t * data, std::size_t len)
{
    if (len == 0) {
        return {};
    }

    m_buffer.insert(m_buffer.end(), data, data + len);

    std::vector<Packet> out;
    std::size_t pos = 0;

    while (pos < m_buffer.size()) {
        const uint8_t header = m_buffer[pos];
        std::size_t size = 0;
        if (!frame_size(header, size)) {
            // 未知/垃圾字节：跳过，重同步
            ++pos;
            continue;
        }
        if (m_buffer.size() - pos < size) {
            // 半帧：保留待后续字节
            break;
        }
        const uint8_t * frame = m_buffer.data() + pos;
        if (crc16::Verify_CRC16_Check_Sum(frame, static_cast<uint32_t>(size))) {
            out.push_back(decode(header, frame));
            pos += size;
        } else {
            // 坏 CRC：丢弃本帧头字节，重同步
            ++pos;
        }
    }

    if (pos > 0) {
        m_buffer.erase(m_buffer.begin(), m_buffer.begin() + static_cast<std::ptrdiff_t>(pos));
    }
    return out;
}

std::vector<Packet> StreamParser::feed(const std::vector<uint8_t> & bytes)
{
    return feed(bytes.data(), bytes.size());
}

void StreamParser::reset()
{
    m_buffer.clear();
}

std::vector<Packet> parse_stream(const std::vector<uint8_t> & bytes)
{
    StreamParser parser;
    return parser.feed(bytes);
}

} // namespace frame_protocol
