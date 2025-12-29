#ifndef FCS_Frame_H
#define FCS_Frame_H

#include <memory>
#include <string>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include "message_queue.h"
#include <chrono>
#include <thread>
#include "global.h"
#include <errno.h> // Error integer and strerror() function

#include <stdlib.h>
#include <sys/types.h>
#include <sys/shm.h>
#include <termios.h>
#include <string.h>
#include <iostream>
// File control definitions
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
// Used for TimeOut operations
#include <sys/time.h>
#include "../Drivers/Serial.h"

#include <vector>
#include <cstdint>
#include <string>
#include <utility>

class FCS_Frame {
public:
    explicit FCS_Frame(int peer = 1);

    // Compose and return the frame buffer: (frame_id, buffer)
    std::vector<uint8_t> compose( uint8_t pack_type,
                                                    const std::string &pan_value,
                                                    const std::string &tilt_value);

private:
    int peer;
    uint32_t next_frame_id;

    bool USE_SOF_BYTE;
    uint8_t SOF_BYTE;
    int ID_BYTES;
    int Type_BYTES;
    int LEN_BYTES;

    int Message_Type_Cmd;
    int Message_Type_Config;

    std::string CKSUM_TYPE;
    uint8_t EOF_BYTE;
    int _CKSUM_BYTES;

    void append_bytes(std::vector<uint8_t>& buf, const std::vector<uint8_t>& data);
    std::vector<uint8_t> pack_uint(uint32_t num, int bytes);
    std::vector<uint8_t> pack_string(const std::string& num_str, int bytes);
    uint32_t gen_frame_id();
    int calc_cksum_bytes();
    uint16_t cksum(const std::vector<uint8_t>& buffer);
    uint16_t reflect(uint16_t num, int width);
    uint16_t crc16(const std::vector<uint8_t>& data);
};

#endif // FCSFRAME_H
