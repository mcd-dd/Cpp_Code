#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <memory>
#include <string>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include "message_queue.h"
#include <chrono>
#include <thread>
#include "global.h"
#include "../lock_target_msg.h"
#include "Serial.h"
#include "../include/gstreamer_lock.h"
#include <algorithm>   // for std::clamp
#include "../ipc_camera_control.h"
#include "../include/Hardware/Frames/FCS_Frame.h"
// Class which provides functionality to load and grab frames from video in using OpenCV
class Joystick
{
  public:

    // Constructor and Destructor

    Joystick();

	  void read();
    void clear();

    ~Joystick();

    // Getter Functions

    void ReadJoystickCmd(FCS_Frame gsf, Serial &js_ser, IPCHandle &handle, Serial &gsfser);

    void UpdateStates();
    void UpdateStatesf();

    void ReadJoystickPanTilt(IPCHandle &handle);
    void ReadJoystickPanTiltf(FCS_Frame gsf, IPCHandle &handle, Serial &gsfser);

    void ReadNextTarget(); //std::vector<cv::Size2f> ObjSize,std::vector<Point2D> p,cv::Mat &frame,std::vector<Point2D> objtopleft);

    int FindNearestTrack(std::vector<float> distobj, int n);

    void drawBoundingBoxToFrame(int left, int top, int right, int bottom, cv::Mat& frame, cv::Scalar color);

    string decode_slider_movement();

    string decode_movement();

    void decode_buttons();

    double get_vertical_degree();

    double get_horizontal_degree();

    double get_left_slider_degree();

    double get_right_slider_degree();

    double get_back_slider_degree();

    void CalSendGunServoMovement(double pan_abs, double tilt_abs, FCS_Frame gsf, Serial &gsfser);

    private:

    char byte_recieved[10];
    //uint8_t byte_recieved[10];

    int _bytes_read=0;

    bool _data_rcvd=false;

    double right_slider_degree, left_slider_degree, back_slider_degree;


    map <int, string> movements = {{1, "up"},
                                      {2, "down"},
                                      {4, "left"},
                                      {8, "right"},
                                      {5, "left up"},
                                      {6, "left down"},
                                      {10, "right down"},
                                      {9, "right up"}};

    map <int, string> buttons = {{1, "top left"},
                                      {2, "top mid"},
                                      {4, "top right"},
                                      {8, "bottom left"},
                                      {16, "bottom right"},
                                      {32, "back midback mid"}};

    map <int, string> buttonstates = {{1, "released"},
                                      {2, "released"},
                                      {4, "released"},
                                      {8, "released"},
                                      {16, "released"},
                                      {32, "released"}};

    map <int, string> sliders = {{1, "left slider up"},
                                      {2, "left slider down"},
                                      {4, "right slider up"},
                                      {8, "right slider down"},
                                      {16, "back slider right"},
                                      {32, "back slider left"}};

    map <string, vector<int>> pan_tilt_angles={{"up",{0,1}},
                                                   {"down",{0,-1}},
                                                   {"left",{-1,0}},
                                                  {"right",{1,0}},
                                                  {"left up",{-1,1}},
                                                  {"left down",{-1,-1}},
                                                  {"right up",{1,1}},
                                                  {"right down",{1,-1}}};
};

#endif