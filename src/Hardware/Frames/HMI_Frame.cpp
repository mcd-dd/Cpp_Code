#include "HMI_Frame.h"

#include <cstring>
#include <stdexcept>

HMIPacket::HMIPacket(std::uint8_t peer)
    : peer_(peer),
      nextFrameId_(0U)
{
}

std::uint8_t HMIPacket::genFrameId()
{
    std::uint8_t id = nextFrameId_;
    ++nextFrameId_;

    const std::uint8_t maxId = (1U << (ID_BYTES * 8U - 1U)) - 1U;
    if (nextFrameId_ > maxId)
    {
        nextFrameId_ = 0U;
    }

    if (peer_ == 1U)
    {
        id |= (1U << (ID_BYTES * 8U - 1U));
    }

    return id;
}

std::vector<std::uint8_t> HMIPacket::createPacket(
    std::uint8_t param,
    const std::string& value,
    ValueType valueType,
    bool idProvided,
    std::uint8_t id)
{
    if (!idProvided)
    {
        id = genFrameId();
    }

    std::vector<std::uint8_t> buf;

    /* SOF */
    buf.push_back(SOF_BYTE);

    /* ID */
    appendUint(buf, id, ID_BYTES);

    /* TYPE */
    buf.push_back(static_cast<std::uint8_t>(valueType));

    /* Prepare value payload */
    std::vector<std::uint8_t> valueBytes;

    if (valueType == ValueType::INT32)
    {
        std::uint32_t v = static_cast<std::uint32_t>(std::stoul(value));
        valueBytes.resize(sizeof(std::uint32_t));
        std::memcpy(valueBytes.data(), &v, sizeof(std::uint32_t));
    }
    else if (valueType == ValueType::DOUBLE)
    {
        double v = std::stod(value);
        valueBytes.resize(sizeof(double));
        std::memcpy(valueBytes.data(), &v, sizeof(double));
    }
    else if (valueType == ValueType::STRING)
    {
        appendString(valueBytes, value);
    }

    /* LEN */
    buf.push_back(static_cast<std::uint8_t>(valueBytes.size()));

    /* PARAM */
    buf.push_back(param);

    /* HEADER CHECKSUM */
    const std::uint16_t headerCksum = crc16(buf);
    appendUint(buf, headerCksum, CKSUM_BYTES);

    /* DATA */
    if (!valueBytes.empty())
    {
        buf.insert(buf.end(), valueBytes.begin(), valueBytes.end());

        const std::uint16_t dataCksum = crc16(valueBytes);
        appendUint(buf, dataCksum, CKSUM_BYTES);
    }

    return buf;
}

std::uint16_t HMIPacket::reflect(std::uint16_t num, std::uint8_t width) const
{
    std::uint16_t reflected = 0U;

    for (std::uint8_t i = 0U; i < width; ++i)
    {
        if ((num >> i) & 1U)
        {
            reflected |= static_cast<std::uint16_t>(1U << (width - 1U - i));
        }
    }
    return reflected;
}

std::uint16_t HMIPacket::crc16(const std::vector<std::uint8_t>& data) const
{
    constexpr std::uint16_t XOR_IN  = 0x0000U;
    constexpr std::uint16_t XOR_OUT = 0x0000U;
    constexpr std::uint16_t POLY    = 0x8005U;

    std::uint16_t reg = XOR_IN;

    for (std::uint8_t byte : data)
    {
        std::uint8_t cur = static_cast<std::uint8_t>(reflect(byte, 8U));

        for (std::uint8_t i = 0U; i < 8U; ++i)
        {
            bool topBit = (reg & 0x8000U) != 0U;

            if ((cur & (0x80U >> i)) != 0U)
            {
                topBit = !topBit;
            }

            reg <<= 1U;

            if (topBit)
            {
                reg ^= POLY;
            }
        }
        reg &= 0xFFFFU;
    }

    return reflect(static_cast<std::uint16_t>(reg ^ XOR_OUT), 16U);
}

void HMIPacket::appendUint(std::vector<std::uint8_t>& buf,
                           std::uint32_t value,
                           std::uint8_t bytes) const
{
    for (int i = bytes - 1; i >= 0; --i)
    {
        buf.push_back(static_cast<std::uint8_t>((value >> (8U * i)) & 0xFFU));
    }
}

void HMIPacket::appendString(std::vector<std::uint8_t>& buf,
                             const std::string& value) const
{
    buf.insert(buf.end(), value.begin(), value.end());
}
