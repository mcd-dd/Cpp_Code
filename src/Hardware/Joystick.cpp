#include "../../include/Hardware/Joystick.h"

// Constructor
Joystick::Joystick()
{
    std::cout << "Initialised the Joystick Read function" << std::endl;
}

void Joystick::clear()
{
    byte_recieved[0] = 1;
    byte_recieved[1] = 1;
    byte_recieved[2] = 6;
    byte_recieved[3] = 0;
    byte_recieved[4] = 0;
    byte_recieved[5] = 0;
    byte_recieved[6] = 0;
    byte_recieved[7] = 0;
    byte_recieved[8] = 0;
}

// Destructor
Joystick::~Joystick() {};

// // Track Objects in the queue of Detected frames
void Joystick::UpdateStatesf()
{

    if (Joystick_cmd == 2 && auto_mode == 1 && state == 0) // Switch Target
    {
        state = 0;
        _camera_id = 1;
        ReadNextTarget();
    }
    else if (Joystick_cmd == 2 && auto_mode == 1 && (state == 1 || state == 3)) // Switch Target in Lock and Predict State
    {
        ReadNextTarget();
    }
    else if (Joystick_cmd == 1 && auto_mode == 1 && state == 0 && current_target_track_id != -1) // Lock Target
    {
        state = 1;
        _camera_id = 1;
    }
    else if (Joystick_cmd == 3 && auto_mode == 1 && (state == 1 || state == 3 || state == 4)) // Unlock Target
    {
        state = 0;
        lockindx = -1;
        _camera_id = 1;
    }
    else if (Joystick_cmd == 4 && auto_mode == 1 && state == 2) // Override Manual Joystick
    {
        state = 0;
        lockindx = -1;
        _camera_id = 1;
    }
    else if (Joystick_cmd == 5 && auto_mode == 1 && (state == 1 || state == 2)) // Predict
    {
        state = 3;
        _camera_id = 2; // Surveillance Camera for Lock and EO Sight for Prediction
    }
}

void Joystick::ReadJoystickCmd(FCS_Frame gsf, Serial &joystickser, IPCHandle &handle, Serial &gsfser)
{
    char buffer[1];
    // char _data_recieved[9];
    bool gotff = false;
    bool datarecvd = false;
    int i = 0;
    // Read Joystick press and read command
    while (running)
    {
        // memset(&buffer, '\0', sizeof(buffer));
        // int n = read(device, buffer, sizeof(buffer));
        if (joystickser._serial_port != -1 && !_data_rcvd)
        {
            memset(&buffer, '\0', sizeof(buffer));
            memset(&byte_recieved, '\0', sizeof(byte_recieved));
            // int n = read(device, buffer, sizeof(buffer));

            int n = joystickser.readBytes(buffer, 1);

            if (n > 0)
            {
                // std::cout << "Read " << n << "bytes. Received message: " << hex << (int)buffer[0] << endl;
                // std::cout << "Raw buffer data hex" << hex << (int)buffer[0] << std::endl;
                // std::cout << "Raw buffer data only int" << (int)buffer[0] << std::endl;

                if (!gotff)
                {
                    if ((int)buffer[0] == 0xff)
                    {
                        gotff = true;
                    }
                }
                else
                {
                    _bytes_read = joystickser.readBytes(byte_recieved, 10);

                    if (_bytes_read == 10)
                    {

                        pthread_mutex_lock(&_js_data_rcvd_mutex);
                        _data_rcvd = true;
                        pthread_mutex_unlock(&_js_data_rcvd_mutex);
                        _bytes_read = 0;
                        gotff = false;

                        // _data_recieved[_bytes_read] = (uint8_t)buffer[0];

                        cout << "Data Recieved: ";
                        for (int i = 0; i < 10; ++i)
                        {
                            cout << setfill('0') << setw(2) << hex << (int)byte_recieved[i] << " ";
                        }
                        cout << endl;

                        // _bytes_read++;
                    }
                }
            }

            if (_data_rcvd)
            {
                decode_buttons();
                decode_slider_movement();
                UpdateStatesf();
                ReadJoystickPanTiltf(gsf, handle, gsfser);
            }
        }

        usleep(2000);
    }
}

void Joystick::decode_buttons()
{
    // Joystick_cmd = 2;
    if ((byte_recieved[7] & 0xff) == 0x01)
    {
        Joystick_cmd = 1;
        std::cout << "top left button" << std::endl;
    }
    else if ((byte_recieved[7] & 0xff) == 0x02)
    {
        Joystick_cmd = 2;
        std::cout << "top mid button" << std::endl;
    }
    else if ((byte_recieved[7] & 0xff) == 0x04)
    {
        Joystick_cmd = 3;
        std::cout << "top right button" << std::endl;
    }
    else if ((byte_recieved[7] & 0xff) == 0x08)
    {
        Joystick_cmd = 4;
        std::cout << "bottom left button" << std::endl;
    }
    else if ((byte_recieved[7] & 0xff) == 0x10)
    {
        Joystick_cmd = 5;
        std::cout << "bottom right button" << std::endl;
    }
    else if ((byte_recieved[7] & 0xff) == 0x20)
    {
        Joystick_cmd = 6;
        std::cout << "back mid button" << std::endl;
    }

    // _data_rcvd = false;
}

string Joystick::decode_movement()
{
    if (_data_rcvd)
    {
        if ((int)byte_recieved[9] > 0)
        {
            if (movements.find((int)byte_recieved[9]) != movements.end())
            {
                return movements[(int)byte_recieved[9]];
            }
            else
            {
                return "";
            }
        }
        else
        {
            return "";
        }
    }
    else
    {
        return "";
    }
}

string Joystick::decode_slider_movement()
{
    return sliders.at(byte_recieved[3]);
}

double Joystick::get_horizontal_degree()
{
    return double(byte_recieved[1]);
}

double Joystick::get_vertical_degree()
{
    return double(byte_recieved[0]);
}

double Joystick::get_right_slider_degree()
{
    return double(byte_recieved[5]);
}

double Joystick::get_left_slider_degree()
{
    return double(byte_recieved[6]);
}

double Joystick::get_back_slider_degree()
{
    return double(byte_recieved[7]);
}

void Joystick::ReadJoystickPanTiltf(FCS_Frame gsf, IPCHandle &handle, Serial &gsfser)
{
    // std::cout << "Read Joystick Pan Tilt" << std::endl;
    double pan, tilt;
    double curr_cam_pan_pos, curr_cam_tilt_pos;
    string axis = decode_movement();
    double pan_speed, tilt_speed;
    int pan_dir, tilt_dir;
    if(axis == "" || axis.empty())
    {
        if(last_cmd != "STOP")
        {
            ipc_ptz_stop(&handle, CHANNEL_DAY);

            if(with_fcs)
            {
                //Send command type 8 to unlock
            }

            {
                std::lock_guard<std::mutex> lk(mutex_last_cmd);
                last_cmd = "STOP";
            }

            {
                std::lock_guard<std::mutex> lk(mutex_in_position_mode);
                in_position_mode = false;
            }

        }
    }
    if (!axis.empty() && axis != "")
    {
        state = 2;
        lockindx = -1;

        vector<int> pan_tilt = pan_tilt_angles.at(axis);
        pan_dir = pan_tilt[0];
        tilt_dir = pan_tilt[1];

        pan_speed = byte_recieved[2];
        tilt_speed = byte_recieved[1];

        cout << "Pan Tilt pan direction value: " << pan_dir << endl;
        cout << "Pan Tilt tilt direction value: " << tilt_dir << endl;

        if(pan_tilt[0] == 0 && pan_tilt[1] == 0)
        {
            ipc_ptz_stop(&handle, CHANNEL_DAY);

            if(with_fcs)
            {
                //Send command type 8 to unlock
                CalSendGunServoMovement(pan_speed, tilt_speed, gsf, gsfser);
            }

            {
                std::lock_guard<std::mutex> lk(mutex_last_cmd);
                last_cmd = "STOP";
            }

            {
                std::lock_guard<std::mutex> lk(mutex_in_position_mode);
                in_position_mode = false;
            }
        }
        else
        {           

            int cmd_pan_speed =
                static_cast<int>(
                    std::clamp(pan_speed / 6.0, 1.0, 50.0));

            int cmd_tilt_speed =
                static_cast<int>(
                    std::clamp(tilt_speed / 6.0, 1.0, 50.0));

            if(pan_dir == 1)
            {
                ipc_ptz_move(&handle, CHANNEL_DAY, MOVE_RIGHT, pan_speed);           
            }
            else if(pan_dir == -1)
            {
                 ipc_ptz_move(&handle, CHANNEL_DAY, MOVE_LEFT, pan_speed);
            }

            if(tilt_dir == 1)
            {
                ipc_ptz_move(&handle, CHANNEL_DAY, MOVE_UP, tilt_speed);
            }
            else if(tilt_dir == -1)
            {
                ipc_ptz_move(&handle, CHANNEL_DAY, MOVE_DOWN, tilt_speed);

            }

        }
    }

    _data_rcvd = false;
}



void Joystick::CalSendGunServoMovement(
    double pan_abs,
    double tilt_abs,
    FCS_Frame gsf,
    Serial &gsfser)
{
    std::vector<uint8_t> gsf_f;

    /* Compose Gun Servo (Pan–Tilt) Command
       pack_type = 1 (Gun Servo Movement) */
    gsf_f = gsf.compose(
        5U,
        std::to_string(pan_abs),
        std::to_string(tilt_abs));

    std::cout << "Gun Servo Frame bytes: ";
    for (const auto b : gsf_f)
    {
        std::cout
            << std::hex
            << std::setfill('0')
            << std::setw(2)
            << static_cast<int>(b)
            << " ";
    }
    std::cout << std::dec << std::endl;

    /* Convert frame to raw byte string */
    std::string gun_packet;
    gun_packet.assign(
        reinterpret_cast<const char *>(gsf_f.data()),
        gsf_f.size());

    /* Send packet to FCS */
    gsfser.send_packet(gun_packet);
}


void Joystick::ReadNextTarget() // std::vector<cv::Size2f> ObjSize,std::vector<Point2D> p,cv::Mat &frame,std::vector<Point2D> objtopleft)
{
    int index = 0;
    bool idfound = false;
    if (index == (gtrack_id - 1))
    {
        index = 0;
    }
    else
    {
        index = lockindx + 1;
    }

    if (!tracking_objects.empty())
    {
        while (index <= (gtrack_id - 1)) // && (tracking_objects_not_found_copy.find(index) == tracking_objects_not_found_copy.end()))
        {
            if (tracking_objects.find(index) == tracking_objects.end())
            {
                index += 1;
            }
            else
            {
                idfound = true;
                break;
            }
        }

        if (!idfound)
        {
            index = 0;
            while ((index < lockindx)) // && (tracking_objects_not_found_copy.find(index) == tracking_objects_not_found_copy.end()))
            {
                if (tracking_objects.find(index) == tracking_objects.end())
                {
                    index += 1;
                }
                else
                {
                    idfound = true;
                    break;
                }
            }
        }

        if (idfound)
        {
            lockindx = index;
        }
    }
}

// Draws detected object bounding boxes on supplied video frame
void Joystick::drawBoundingBoxToFrame(int left, int top, int right, int bottom, cv::Mat &frame, cv::Scalar color)
{
    // Draw a rectangle displaying the bounding box
    cv::rectangle(frame, cv::Point(left, top), cv::Point(right, bottom), color);
}
