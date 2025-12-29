
#ifndef HMI_H
#define HMI_H

#include <memory>
#include <string>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include "message_queue.h"
#include <chrono>
#include <thread>
#include "global.h"
#include "../include/Hardware/Drivers/Ethernet.h"
#include "../include/Hardware/Joystick.h"
#include "../include/Hardware/Frames/HMI_Frame.h"
#include <boost/asio.hpp>
#include <thread>
#include <vector>
#include <array>

using boost::asio::ip::tcp;

#include <iostream>
#include <vector>
#include <string>
#include <mutex>
#include <sstream>
#include <cstdlib>

#include <vector>
#include <string>
#include <cstdint>
#include "../include/ini_config.h"

#include <arpa/inet.h>
#include <unistd.h>
#include <cmath>
#include <cstring>
// Class which provides functionality to load and grab frames from video in using OpenCV
class HMI
{
  private:
  
  // struct HMI_Cmd_Packet
  //   {
  //     uint8_t SOF;
  //     uint8_t Frane_ID[3];
  //     uint8_t Frame_Type[3];
  //     uint8_t Header_Chksum[4];
  //     uint8_t Len[3];
  //     uint8_t Data[2];
  //     uint8_t Data_Chksum[4];
  //     uint8_t EOF;
  //   };

  //   struct HMI_Config_Packet
  //   {
  //     uint8_t SOF;
  //     uint8_t Frane_ID[3];
  //     uint8_t Frame_Type[3];
  //     uint8_t Header_Chksum[4];
  //     uint8_t Len[3];
  //     uint8_t Data[2];
  //     uint8_t Data_Chksum[4];
  //     uint8_t EOF;
  //   };

  public:

    // Constructor and Destructor
    HMI();//std::string serverIp, uint16_t port);
    ~HMI();

    // Getter Functions

    // Function to recieve HMI command on socket
    void recieve_hmi_command_config(int sockfd, Joystick js, INIHandler ini_cfg);

    void handlePacket(const std::vector<uint8_t> &packet, Joystick js);

    std::string bytesToHexString(const std::vector<uint8_t>& bytes);

    std::string checksumHex(const std::vector<uint8_t>& data);

    uint8_t reflect(uint8_t num, int width);

    uint16_t crc16(const std::vector<uint8_t>& data);

    uint16_t reflect_16(uint16_t num, int width);

    uint16_t extract_crc(uint8_t b1, uint8_t b2, uint8_t b3, uint8_t b4);

    std::string map_param_id(int id);

    void read_hmi_config(std::vector<uint8_t> packet, INIHandler ini_cfg);

    int hex_char_to_nibble(uint8_t c);

    void config_update_thread(INIHandler& ini_cfg);

    // void socketProcess(HMIPacket& hmiPacket, int &HMI_cmd_cfg_socket);

    void sendFcsAnglesThread(HMIPacket hmiPacket, int &sockFd);

  private:

    
};

#endif

