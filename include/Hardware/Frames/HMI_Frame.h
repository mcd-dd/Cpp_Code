#ifndef HMIPACKET_H
#define HMIPACKET_H

#include <vector>
#include <string>
#include <cstdint>
#include <map>
#include <fstream>
#include "../Config.h"
// class Config;

class HMIPacket
{
public:
    enum class ValueType : std::uint8_t
    {
        INT32  = 1,
        DOUBLE = 2,
        STRING = 3
    };

    explicit HMIPacket(std::uint8_t peer = 1U);

    std::vector<std::uint8_t> createPacket(
        std::uint8_t param,
        const std::string& value,
        ValueType valueType,
        bool idProvided = false,
        std::uint8_t id = 0U);

private:
    static constexpr std::uint8_t SOF_BYTE = 0x02U;
    static constexpr std::uint8_t EOF_BYTE = 0x03U;

    static constexpr std::uint8_t ID_BYTES    = 1U;
    static constexpr std::uint8_t TYPE_BYTES  = 1U;
    static constexpr std::uint8_t LEN_BYTES   = 1U;
    static constexpr std::uint8_t PARAM_BYTES = 1U;

    static constexpr std::uint8_t CKSUM_BYTES = 2U;

    std::uint8_t peer_;
    std::uint8_t nextFrameId_;

    std::uint8_t genFrameId();
    std::uint16_t crc16(const std::vector<std::uint8_t>& data) const;
    std::uint16_t reflect(std::uint16_t num, std::uint8_t width) const;

    void appendUint(std::vector<std::uint8_t>& buf,
                    std::uint32_t value,
                    std::uint8_t bytes) const;

    void appendString(std::vector<std::uint8_t>& buf,
                      const std::string& value) const;
};


#endif // HMIPACKET_H
