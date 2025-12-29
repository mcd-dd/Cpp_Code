#include "../../include/Hardware/Frames/FCS_Frame.h"
#include <stdexcept>

FCS_Frame::FCS_Frame(int peer)
    : peer(peer), next_frame_id(0), USE_SOF_BYTE(true), SOF_BYTE(0x02),
      ID_BYTES(3), Type_BYTES(1), LEN_BYTES(1),
      Message_Type_Cmd(1), Message_Type_Config(2),
      CKSUM_TYPE("crc16"), EOF_BYTE(0x03), _CKSUM_BYTES(0)
{
    _CKSUM_BYTES = calc_cksum_bytes();
}

std::vector<uint8_t> FCS_Frame::compose(
    uint8_t pack_type,
    const std::string &pan_value,
    const std::string &tilt_value)
{
    if (_CKSUM_BYTES == 0)
    {
        _CKSUM_BYTES = calc_cksum_bytes();
    }

    std::vector<uint8_t> buf;

    /* ---------------- SOF ---------------- */
    buf.push_back(SOF_BYTE);

    /* ---------------- TYPE ---------------- */
    buf.push_back(pack_type);

    /* ---------------- DATA ---------------- */
    const uint8_t DELIM = static_cast<uint8_t>(';');

    std::vector<uint8_t> data;

    if (pack_type == 5U)
    {
        data.push_back(DELIM);
        data.insert(data.end(), pan_value.begin(), pan_value.end());
        data.push_back(DELIM);
        data.insert(data.end(), tilt_value.begin(), tilt_value.end());
        data.push_back(DELIM);
    }

    /* ---------------- LENGTH ---------------- */
    buf.push_back(static_cast<uint8_t>(data.size()));

    /* ---------------- PAYLOAD ---------------- */
    buf.insert(buf.end(), data.begin(), data.end());

    /* ---------------- CHECKSUM ---------------- */
    const uint16_t checksum = crc16(buf);
    append_bytes(buf, pack_uint(checksum, 2));

    /* ---------------- EOF ---------------- */
    buf.push_back(EOF_BYTE);

    return buf;
}

void FCS_Frame::append_bytes(std::vector<uint8_t>& buf, const std::vector<uint8_t>& data)
{
    buf.insert(buf.end(), data.begin(), data.end());
}

std::vector<uint8_t> FCS_Frame::pack_uint(uint32_t num, int bytes)
{
    std::vector<uint8_t> out(bytes);
    for (int i = bytes - 1; i >= 0; --i) {
        out[i] = static_cast<uint8_t>(num & 0xFF);
        num >>= 8;
    }
    return out;
}

std::vector<uint8_t> FCS_Frame::pack_string(const std::string& num_str, int bytes)
{
    std::string padded = num_str;
    if ((int)padded.length() < bytes) {
        padded.insert(padded.begin(), bytes - padded.length(), '0');
    }
    std::vector<uint8_t> out;
    for (char c : padded)
        out.push_back(static_cast<uint8_t>(c));
    return out;
}

uint32_t FCS_Frame::gen_frame_id()
{
    uint32_t frame_id = next_frame_id;
    ++next_frame_id;
    uint32_t max_id = (1 << (8 * ID_BYTES - 1)) - 1;
    if (next_frame_id > max_id) {
        next_frame_id = 0;
    }

    if (peer == 1) {
        frame_id |= (1 << (8 * ID_BYTES - 1));
    }
    return frame_id;
}

int FCS_Frame::calc_cksum_bytes()
{
    if (CKSUM_TYPE == "none")
        return 0;
    else if (CKSUM_TYPE == "xor")
        return 1;
    else if (CKSUM_TYPE == "crc16")
        return 2;
    else if (CKSUM_TYPE == "crc32")
        return 4;
    else
        throw std::runtime_error("Bad cksum type");
}

uint16_t FCS_Frame::cksum(const std::vector<uint8_t>& buffer)
{
    if (CKSUM_TYPE == "none")
        return 0;
    else if (CKSUM_TYPE == "xor") {
        uint8_t acc = 0;
        for (auto b : buffer) {
            acc ^= b;
        }
        return ~acc;
    } else if (CKSUM_TYPE == "crc16") {
        return crc16(buffer);
    }
    // CRC32 not implemented here; add if needed
    else {
        throw std::runtime_error("Bad cksum type");
    }
}

uint16_t FCS_Frame::reflect(uint16_t num, int width)
{
    uint16_t reflected = 0;
    for (int i = 0; i < width; i++) {
        if ((num >> i) & 1)
            reflected |= 1 << (width - 1 - i);
    }
    return reflected;
}

uint16_t FCS_Frame::crc16(const std::vector<uint8_t>& data)
{
    uint16_t xor_in = 0x0000;
    uint16_t xor_out = 0x0000;
    uint16_t poly = 0x8005;
    uint16_t reg = xor_in;

    for (auto byte : data) {
        uint8_t cur_byte = reflect(byte, 8);
        for (int i = 0; i < 8; i++) {
            bool topbit = (reg & 0x8000) != 0;
            if (cur_byte & (0x80 >> i))
                topbit = !topbit;
            reg <<= 1;
            if (topbit)
                reg ^= poly;
        }
        reg &= 0xFFFF;
    }
    return reflect(reg ^ xor_out, 16);
}
