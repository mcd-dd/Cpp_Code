#include "../include/HMI.h"

HMI::HMI() {}

HMI::~HMI()
{
}

// Reflects the bit order of `num` over `width` bits
uint16_t HMI::reflect_16(uint16_t num, int width)
{
    uint16_t reflected = 0;
    for (int i = 0; i < width; ++i)
    {
        if ((num >> i) & 1)
        {
            reflected |= 1 << (width - 1 - i);
        }
    }
    return reflected;
}

uint8_t HMI::reflect(uint8_t num, int width)
{
    uint8_t reflected = 0;
    for (int i = 0; i < width; ++i)
    {
        if ((num >> i) & 1)
        {
            reflected |= 1 << (width - 1 - i);
        }
    }
    return reflected;
}

uint16_t HMI::crc16(const std::vector<uint8_t> &data)
{
    const uint16_t xor_in = 0x0000;
    const uint16_t xor_out = 0x0000;
    const uint16_t poly = 0x8005; // Normal form
    uint16_t final_crc;
    uint16_t reg = xor_in;

    for (uint8_t byte : data)
    {
        uint8_t cur_byte = reflect(byte, 8);
        for (int i = 0; i < 8; ++i)
        {
            bool topbit = (reg & 0x8000) != 0;
            if (cur_byte & (0x80 >> i))
            {
                // topbit ^= 0x8000;
                topbit = !topbit;
            }

            reg <<= 1;
            if (topbit)
            {
                reg ^= poly;
            }
        }
        reg &= 0xFFFF; // keep 16-bit
    }

    std::cout << "reg checksum:" << reg << std::endl;
    final_crc = static_cast<uint16_t>(reflect_16(reg ^ xor_out, 16));
    // uint16_t final_crc = reflect_16(reg ^ xor_out, 16);
    // std::cout << "reg checksum: " << final_crc << std::endl;
    return final_crc;
}

void HMI::handlePacket(const std::vector<uint8_t> &packet, Joystick js) //, int command)
{
    int packet_type = packet[1];

    if (packet_type == 1)
    {
        std::vector<uint8_t> command_type(packet.begin() + 9, packet.begin() + 11);
        int command = (static_cast<int>(command_type[0]) << 8) | command_type[1];
        if (command == 4)
        {
            std::cout << "Executing command_from_hmi()" << std::endl;
            if (state != 1 || state != 3)
            {
                state = 0;
                _camera_id = 1;
            }
            js.ReadNextTarget();
            // exit(1);
        }
        else if (command == 2 && state == 0 && lockindx != -1 && auto_mode == 1)
        {
            state = 1;
        }
        else if (command == 3 && (state == 0 || state == 1 || state == 3 || state == 4)) // Unlock Target
        {
            state = 0;
            lockindx = -1;
            cout << "Unlocked Object ----------------------------------" << endl;
        }
        else if (command == 5 && (state == 1)) // Predict Target
        {
            state = 3;
        }
        else if (command == 14)
        {
            // Emergency stop
            //  int result = ipc_ptz_set_position(&handle, camera_channel, motor_speed, 0, 0);
            emergency_stop = true;
        }
        else if (command == 13)
        {
            // Emergency start
            //  int result = ipc_ptz_set_position(&handle, camera_channel, motor_speed, 0, 0);
            emergency_stop = false;
        }
        else if (command == 21)
        {
            // Up
            _tilt_pos += 1;
            // int result = ipc_ptz_set_position(&handle, camera_channel, motor_speed, _pan_pos, _tilt_pos);
        }
        else if (command == 22)
        {
            // Down
            _tilt_pos -= 1;
            // int result = ipc_ptz_set_position(&handle, camera_channel, motor_speed, _pan_pos, _tilt_pos);
        }
        else if (command == 23)
        {
            // Right
            _pan_pos += 1;
            // int result = ipc_ptz_set_position(&handle, camera_channel, motor_speed, _pan_pos, _tilt_pos);
        }
        else if (command == 24)
        {
            // Left
            _pan_pos -= 1;
            // int result = ipc_ptz_set_position(&handle, camera_channel, motor_speed, _pan_pos, _tilt_pos);
        }
        else if (command == 20)
        {
            // Switch to Day Camera
            camera_channel = CHANNEL_DAY;
        }
        else if (command == 21)
        {
            // Switch to Thermal Camera
            camera_channel = CHANNEL_THERMAL;
        }
    }
}

void HMI::recieve_hmi_command_config(int sockfd, Joystick js, INIHandler ini_cfg)
{
    try
    {
        std::cout << "Receive Command thread started" << std::endl;

        while (running)
        {
            // Read 4-byte packet length
            uint8_t length_buf[4];
            ssize_t len_read = recv(sockfd, length_buf, 4, MSG_WAITALL);
            if (len_read > 0)
            {
                // std::cerr << "Failed to read packet length. Connection closed or error.\n";
                // // break;

                uint32_t packet_length;
                std::memcpy(&packet_length, length_buf, 4);
                packet_length = ntohl(packet_length);

                if (packet_length >= 0 && packet_length < 4096)
                {

                    std::cerr << "Packet length correct ---------------------------------------.\n";
                    // Read full packet
                    std::vector<uint8_t> packet(packet_length);
                    ssize_t packet_read = recv(sockfd, packet.data(), packet_length, MSG_WAITALL);
                    if (packet_read == packet_length)
                    {
                        std::cerr << "Packet read correct ---------------------------------------.\n";

                        std::cout << "Packet contents (hex): ";
                        for (const auto &byte : packet)
                        {
                            std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
                        }
                        std::cout << std::dec << std::endl; // Reset to decimal

                        std::string payload;
                        bool receiving = false;
                        uint8_t sof, eof;
                        for (uint8_t byte : packet)
                        {
                            if (byte == 0x02)
                            { // STX
                                sof = byte;
                                receiving = true;
                                payload.clear();
                                // payload = static_cast<char>(byte);
                            }
                            else if (byte == 0x03)
                            { // ETX
                                eof = byte;
                                receiving = false;
                                std::cout << "Received payload: " << payload << std::endl;
                                // Optionally convert hex string to binary if needed
                            }
                            else if (receiving)
                            {
                                payload += static_cast<char>(byte);
                            }
                        }

                        // Parse packet

                        // uint8_t eof = bytes[bytes.size() - 1];
                        std::string type_str(packet.begin() + 1, packet.begin() + 2); // Adjust length as needed
                        int packet_type = std::stoi(type_str);

                        std::cout << "Packet Type: " << packet_type << endl;
                        // exit(1);
                        if (packet_type == 2)
                        {

                            //read_hmi_config(packet, ini_cfg);
                        }
                        else
                        {

                            std::vector<uint8_t> bytes;
                            bytes.push_back(sof);
                            for (size_t i = 0; i < payload.length(); i += 1)
                            {
                                std::string byteString = payload.substr(i, 1);
                                uint8_t byte = static_cast<uint8_t>(std::stoi(byteString, nullptr, 16));
                                bytes.push_back(byte);
                            }

                            std::cout << "Packet contents (hex): ";
                            for (const auto &byte : bytes)
                            {
                                std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
                            }
                            std::cout << std::dec << std::endl; // Reset to decimal


                            // Extract ASCII CRC
                            std::string crc_ascii(packet.end() - 5, packet.end() - 1);
                            uint16_t recv_crc = std::stoi(crc_ascii, nullptr, 16);

                            // CRC input = packet up to CRC
                            std::vector<uint8_t> crc_buf(packet.begin(), packet.end() - 5);
                            uint16_t calc_crc = crc16(crc_buf);

                            std::cout << "Recv CRC: " << recv_crc << "\n";
                            std::cout << "Calc CRC: " << calc_crc << "\n";

                            // Extract checksum bytes (packet[5] to packet[8])

                            // uint8_t high_byte = ((bytes[5] & 0x0F) << 4) | (bytes[6] & 0x0F); // combine nibbles into one byte
                            // uint8_t low_byte = ((bytes[7] & 0x0F) << 4) | (bytes[8] & 0x0F);

                            // uint16_t received_checksum = (static_cast<uint16_t>(high_byte) << 8) | low_byte;

                            // // uint16_t received_checksum = (static_cast<uint16_t>((bytes[5] << 4 | bytes[6]) | (bytes[7] << 4 | bytes[8])));

                            // std::vector<uint8_t> subset(packet.begin(), packet.begin() + 5);
                            // // uint16_t received_checksum;
                            // // std::memcpy(&received_checksum, &bytes[5], 4);
                            // // received_checksum = ntohl(received_checksum); // Assuming checksum was sent in big-endian

                            // std::cout << "subset contents (hex): ";
                            // for (const auto &byte : subset)
                            // {
                            //     std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
                            // }
                            // std::cout << std::dec << std::endl; // Reset to decimal
                            // uint16_t calculated_checksum = crc16(subset);
                            std::cout << "Recieved checksum:" << recv_crc << std::endl;
                            std::cout << "Calculated checksum:" << calc_crc << std::endl;

                            // exit(1);
                            if (sof == 2 && eof == 3) // && recv_crc == calc_crc)
                            {
                                // std::cerr << " Header Checksum Matched ----------------------------------------------------------------.\n";
                                // // exit(1);

                                // // Extract checksum bytes (packet[5] to packet[8])

                                // uint8_t high_byte = ((bytes[11] & 0x0F) << 4) | (bytes[12] & 0x0F); // combine nibbles into one byte
                                // uint8_t low_byte = ((bytes[13] & 0x0F) << 4) | (bytes[14] & 0x0F);

                                // uint16_t received_checksum_data = (static_cast<uint16_t>(high_byte) << 8) | low_byte;
                                // std::cout << "Recieved data checksum:" << received_checksum_data << std::endl;

                                // std::vector<uint8_t> subset(packet.begin() + 9, packet.begin() + 11);
                                // // uint16_t received_checksum;
                                // // std::memcpy(&received_checksum, &bytes[5], 4);
                                // // received_checksum = ntohl(received_checksum); // Assuming checksum was sent in big-endian

                                // std::cout << "subset contents (hex): ";
                                // for (const auto &byte : subset)
                                // {
                                //     std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
                                // }
                                // std::cout << std::dec << std::endl; // Reset to decimal
                                // uint16_t calculated_checksum_data = crc16(subset);
                                // std::cout << "Calculated data checksum:" << calculated_checksum_data << std::endl;
                                // // exit(1);
                                // if (received_checksum_data == calculated_checksum_data)
                                // {
                                    handlePacket(bytes, js);
                                // }
                            }
                            else
                            {
                                std::cerr << "Invalid packet structure or checksum mismatch.\n";
                            }
                        }
                    }
                    else
                    {
                        std::cerr << "Failed to read full packet.\n";
                        // continue;
                    }
                }
                else
                {
                    std::cerr << "Invalid packet length: " << packet_length << std::endl;
                    // continue;
                }
            }
            else
            {
                std::cerr << "Length < 0 ----------------------------------------------------------------.\n";
            }

            usleep(1000);
        }
    }
    catch (const std::exception &e)
    {
        std::cout << "Read HMI Error" << "\n";
        std::cerr << e.what() << '\n';
    }
}

void HMI::read_hmi_config(std::vector<uint8_t> packet, INIHandler ini_cfg)
{
    try
    {
        std::cout << "[HMI] Listening for config packets...\n";
        // ConfigManager cfg(yaml_path);

        // while (running)
        // {
        // uint8_t header[4];
        // ssize_t len = recv(sockfd, header, 4, MSG_WAITALL);
        // if (len != 4)
        //     continue;

        // uint32_t packet_len;
        // std::memcpy(&packet_len, header, 4);
        // packet_len = ntohl(packet_len);

        // if (packet_len <= 0 || packet_len > 256)
        // {
        //     std::cerr << "[HMI] Invalid packet length\n";
        //     continue;
        // }

        // std::vector<uint8_t> packet(packet_len);
        // ssize_t read_len = recv(sockfd, packet.data(), packet_len, MSG_WAITALL);
        // if (read_len != packet_len)
        // {
        //     std::cerr << "[HMI] Incomplete packet\n";
        //     continue;
        // }

        std::cout << "Packet contents (hex): ";
        int length = 0;
        for (const auto &byte : packet)
        {
            std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
            length++;
        }
        std::cout << std::dec << std::endl; // Reset to decimal

        // Validate SOF and EOF
        if (packet.front() != 0x02 || packet.back() != 0x03)
        {
            std::cerr << "[HMI] Invalid SOF/EOF\n";
            return;
            // continue;
        }
        else
        {
            // Validate header checksum
            std::vector<uint8_t> header_subset(packet.begin(), packet.begin() + 5);

            uint8_t high_byte = ((packet[5] & 0x0F) << 4) | (packet[6] & 0x0F); // combine nibbles into one byte
            uint8_t low_byte = ((packet[7] & 0x0F) << 4) | (packet[8] & 0x0F);

            uint16_t expected_head_crc = (static_cast<uint16_t>(high_byte) << 8) | low_byte;

            uint16_t calculated_checksum = crc16(header_subset);
            std::cout << "Recieved checksum:" << expected_head_crc << std::endl;
            std::cout << "Calculated checksum:" << calculated_checksum << std::endl;

            // uint16_t actual_head_crc = crc16(header_subset);
            if (expected_head_crc != calculated_checksum)
            {
                std::cerr << "[HMI] Header checksum mismatch\n";
                return;
            }
            else
            {
                std::cout << "checksum matched:" << std::endl;

                std::string packet_str(packet.begin() + 1, packet.begin() + length);
                // Assuming packet[9] and packet[10] are ASCII digits like '1' (0x31), '0' (0x30)
                // Find first semicolon as delimiter for length
                std::cout << "Packet string (ASCII from index 1 to " << length - 1 << "): " << packet_str << "\n";

                size_t first_semicolon = packet_str.find(';');
                if (first_semicolon == std::string::npos)
                {
                    std::cerr << "Invalid packet: no semicolon found\n";
                    return;
                }
                else
                {
                    // Extract length field
                    std::string len_str = packet_str.substr(8, first_semicolon);
                    int len_field = std::stoi(len_str);

                    std::cout << "Length: " << len_field << std::endl;
                    std::cout << "Semicolon: " << first_semicolon << std::endl;

                    std::vector<uint8_t> value_bytes(packet.begin() + first_semicolon + 1, packet.begin() + first_semicolon + 1 + static_cast<int>(len_field));       // Excluding param + type
                    std::vector<uint8_t> value_bytes_1(packet.begin() + first_semicolon + 2, packet.begin() + first_semicolon + 2 + static_cast<int>(len_field) - 1); // Excluding param + type
                    std::string combined(value_bytes_1.begin(), value_bytes_1.end());                                                                                 // Convert to string

                    std::cout << "subset contents (hex): ";
                    for (const auto &byte : value_bytes)
                    {
                        std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
                    }

                    std::cout << "subset contents (hex) 1: ";
                    for (const auto &byte : value_bytes_1)
                    {
                        std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
                    }

                    int indx = first_semicolon + static_cast<int>(len_field) + 1;

                    high_byte = (hex_char_to_nibble(packet[indx]) << 4) |
                                hex_char_to_nibble(packet[indx + 1]);
                    low_byte = (hex_char_to_nibble(packet[indx + 2]) << 4) |
                               hex_char_to_nibble(packet[indx + 3]);

                    uint16_t received_checksum = (static_cast<uint16_t>(high_byte) << 8) | low_byte;

                    uint16_t calculated_data_crc = crc16(value_bytes);

                    std::cout << "Recieved checksum:" << received_checksum << std::endl;
                    std::cout << "Calculated checksum:" << calculated_data_crc << std::endl;

                    if (received_checksum != calculated_data_crc)
                    {
                        std::cerr << "[HMI] Data checksum mismatch\n";
                        return;
                    }
                    else
                    {
                        size_t sep_pos = combined.find(';');
                        if (sep_pos != std::string::npos)
                        {
                            std::string param_id_str = combined.substr(0, sep_pos);
                            std::string value_str = combined.substr(sep_pos + 1);

                            int param_id = std::stoi(param_id_str);

                            std::cout << "Param ID: " << param_id << std::endl;

                            std::string key_str = map_param_id(param_id);
                            std::cout << "Key: " << key_str << std::endl;

                            size_t dot_pos = key_str.find('.');
                            if (dot_pos == std::string::npos)
                            {
                                std::cerr << "Invalid key format. Use section.key format.\n";
                                return;
                            }
                            else
                            {

                                std::string section = key_str.substr(0, dot_pos);
                                std::string key = key_str.substr(dot_pos + 1);

                                // Detect if it's numeric or not
                                bool is_numeric = std::all_of(value_str.begin(), value_str.end(), ::isdigit);

                                if (is_numeric)
                                {
                                    int value = std::stoi(value_str);
                                    std::cout << "Int Value: " << value << " = " << value << "\n";
                                    ini_cfg.set(section, key, value);
                                }
                                else
                                {
                                    std::cout << "section Value: " << section << "\"\n";
                                    std::cout << "key Value: " << key << "\"\n";
                                    std::cout << "String Value: " << value_str << "\"\n";

                                    ini_cfg.set(section, key, value_str);
                                }
                            }
                        }
                    }
                }
            }
        }
        // uint8_t semicolon = packet[11]; // Always 59 per your structure

        // Convert value bytes to int (ASCII-based encoding from Python `_pack`)
        // int value = 0;
        // for (uint8_t b : value_bytes) {
        //     if (b >= '0' && b <= '9') {
        //         value = value * 10 + (b - '0');
        //     }
        // // }

        // std::cout << "Value: " << value << std::endl;

        // if (!key_str.empty()) {
        //     exit(1);
        //     yaml_cfg.update(key_str, value_str);
        //     std::cout << "[HMI] Config updated: " << key << " = " << value << "\n";
        //     exit(1);
        // } else {
        //     std::cerr << "[HMI] Unknown param_id: " << static_cast<int>(param_id) << "\n";
        //     exit(1);
        // }

        //     usleep(1000); // optional pause
        // }
    }
    catch (const std::exception &e)
    {
        std::cerr << "[HMI] Exception: " << e.what() << "\n";
        exit(1);
    }
}

uint16_t HMI::extract_crc(uint8_t b1, uint8_t b2, uint8_t b3, uint8_t b4)
{
    uint8_t high = ((b1 & 0x0F) << 4) | (b2 & 0x0F);
    uint8_t low = ((b3 & 0x0F) << 4) | (b4 & 0x0F);
    return (static_cast<uint16_t>(high) << 8) | low;
}

std::string HMI::map_param_id(int id)
{
    std::string key_str;
    switch (id)
    {
    case 1:
        key_str = "model.type";
        break;
    case 3:
        key_str = "target.mode";
        break;
    case 4:
        key_str = "resolution";
        break;
    case 5:
        key_str = "lrf.frequency";
        break;
    case 7:
        key_str = "environment.mode";
        break;
    case 8:
        key_str = "camera.mode";
        break;
    case 9:
        key_str = "lrf.mode";
        break;
    case 11:
        key_str = "laser.enabled";
        break;
    case 10:
        key_str = "trial.with_fcs";
        break;
    default:
        return "";
    }
    return key_str;
}

int HMI::hex_char_to_nibble(uint8_t c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return 0;
}

void HMI::config_update_thread(INIHandler& ini_cfg)
{
    while (running)
    {
        try
        {
            // std::lock_guard<std::mutex> lock(config_mutex);
            model_type = ini_cfg.get<std::string>("model", "type");
            lrf_frequency = ini_cfg.get<int>("lrf", "frequency");
            with_fcs = ini_cfg.get<bool>("trial", "with_fcs");
            lrf_use = ini_cfg.get<bool>("laser", "enabled");

            std::cout << "Updated config:\n";
            std::cout << "  with fcs = " << with_fcs << "\n";
            std::cout << "  lrf use = " << lrf_use << "\n";
        }
        catch (const std::exception &e)
        {
            std::cerr << "Failed to read config.ini: " << e.what() << "\n";
        }

        usleep(1000);
    }
}

// void HMI::socketProcess(HMIPacket& hmiPacket, int &HMI_cmd_cfg_socket)
// {
//     while (running)
//     {
//         if (!with_hmi)
//         {
//             std::this_thread::sleep_for(std::chrono::seconds(1));
//             continue;
//         }

//         int sockFd = socket(AF_INET, SOCK_STREAM, 0);
//         if (sockFd < 0)
//         {
//             perror("socket");
//             continue;
//         }

//         sockaddr_in addr{};
//         addr.sin_family = AF_INET;
//         addr.sin_port   = htons(HMI_cmd_cfg_socket);
//         inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

//         if (connect(sockFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
//         {
//             perror("connect");
//             close(sockFd);
//             continue;
//         }

//         /* Start sender thread */
//         std::thread sender(
//             &HMI::sendFcsAnglesThread,
//             this,
//             sockFd,
//             std::ref(hmiPacket));

//         sender.join();
//         close(sockFd);

    
//         std::cerr << "Retrying HMI connection in 5 seconds...\n";
//         std::this_thread::sleep_for(std::chrono::seconds(5));
//     }
// }

void HMI::sendFcsAnglesThread(HMIPacket hmiPacket, int &sockFd)
{
    while (running)
    {
        if (with_hmi)
        {
            /* Format payload: ;pan;tilt; */
            std::ostringstream oss;
            oss << ";"
                << std::fixed << std::setprecision(4)
                << fcs_traverse
                << ";"
                << fcs_elevation
                << ";";

            std::string payload = oss.str();

            /* Create packet */
            std::vector<std::uint8_t> pkt =
                hmiPacket.createPacket(
                    /* param      */ 3U,
                    /* value      */ payload,
                    /* valueType  */ HMIPacket::ValueType::STRING,
                    /* idProvided */ false,
                    /* id         */ 0U);

            const uint32_t pktLen = static_cast<uint32_t>(pkt.size());
            ++fcs_angle_cnt;

            /* Send length */
            uint32_t netLen = htonl(pktLen);
            if (send(sockFd, &netLen, sizeof(netLen), MSG_NOSIGNAL) != sizeof(netLen))
            {
                std::cerr << "HMI length send failed\n";
                break;
            }

            /* Send packet */
            if (send(sockFd, pkt.data(), pkt.size(), MSG_NOSIGNAL) !=
                static_cast<ssize_t>(pkt.size()))
            {
                std::cerr << "HMI packet send failed\n";
                break;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
