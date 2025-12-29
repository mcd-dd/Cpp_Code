#ifndef FRAME_WRITER_H
#define FRAME_WRITER_H

#include <memory>
#include <string>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include "message_queue.h"
#include <chrono>
#include <thread>
#include "global.h"
#include "../include/Hardware/Joystick.h"
#include "gstreamer_lock.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
// #ifndef FRAME_POINT_CLICKED
// #define FRAME_POINT_CLICKED
// Point2D point_clicked;
// #endif
static void mouseclick(int event, int x, int y, int flags, void *userdata);
// Class which provides functionality to write the frames as videos or images
class CustomFrameWriter
{
  public:

    // Constructor and Destructor

    CustomFrameWriter(std::string filename, int numFrames, double _frameRate, cv::Size _frameSize);
    CustomFrameWriter();
    ~CustomFrameWriter();

    // Function to capture frames from video
    void writeFramesFromQueueToVideo(MessageQueue<cv::Mat> &msgq,  cv::VideoWriter writer, Joystick js, int HMI_server_socket, IPCHandle &handle);
    bool writeFrameToImage(cv::Mat &frame);

    void lock_nearest_target();
    // static void mouseclick(int event, int x, int y, int flags, void *userdata);

    int sendAll(int sockfd, const char* data, int size);
    
    void set_camerahandle(IPCHandle &handle);

  private:
    // Unique pointer holding the video writer object
    std::unique_ptr<cv::VideoWriter> _vWrite;

    // Number of frames in video
    int _numFrames;

    // Frames Detected
    int _numFramesDetected{0};

    IPCHandle camerahandle;    
};
#endif

