// 冻结串口协议 CRC16（反射多项式 0x8408，init 0xFFFF）—— 字节级原样移植。
// 字节级来源: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/include/rm_serial_driver/crc.hpp
#ifndef FRAME_PROTOCOL_CRC_HPP_
#define FRAME_PROTOCOL_CRC_HPP_

#include <cstdint>

namespace crc16
{
/**
  * @brief CRC16 Caculation function
  * @param[in] pchMessage : Data to Verify,
  * @param[in] dwLength : Stream length = Data + checksum
  * @param[in] wCRC : CRC16 init value(default : 0xFFFF)
  * @return : CRC16 checksum
  */
uint16_t Get_CRC16_Check_Sum(const uint8_t * pchMessage, uint32_t dwLength, uint16_t wCRC);

/**
  * @brief CRC16 Verify function
  * @param[in] pchMessage : Data to Verify,
  * @param[in] dwLength : Stream length = Data + checksum
  * @return : True or False (CRC Verify Result)
  */
uint32_t Verify_CRC16_Check_Sum(const uint8_t * pchMessage, uint32_t dwLength);

/**
  * @brief Append CRC16 value to the end of the buffer
  * @param[in] pchMessage : Data to Verify,
  * @param[in] dwLength : Stream length = Data + checksum
  * @return none
  */
void Append_CRC16_Check_Sum(uint8_t * pchMessage, uint32_t dwLength);

}  // namespace crc16

#endif  // FRAME_PROTOCOL_CRC_HPP_
