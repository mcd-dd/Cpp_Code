#ifndef PREDICT_TARGET_H
#define PREDICT_TARGET_H

#include <memory>
#include <string>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include "message_queue.h"
#include <chrono>
#include <thread>
#include "global.h"
#include <eigen3/Eigen/Dense>
#include "../lock_target_msg.h"
#include "../predict_target_msg.h"
#include "tracking_msg.h"
#include "./Hardware/Drivers/Serial.h"
#include "./Hardware/Frames/FCS_Frame.h"
#include "./ipc_camera_control.h"
#include <iomanip>
//#include "IP_Socket.h"
// Class which provides functionality to write the frames as videos or images
class PredictTarget
{
  public:

    // Constructor and Destructor

    PredictTarget();
    ~PredictTarget();

    void CalculatePredictions(Point2D &prediction,cv::Mat& frame_p, Point2D curr_point);

    void PredictionThread(MessageQueue<cv::Mat> &outq, MessageQueue<PredictTargetMsg> &predicttargettrackq, IPCHandle &handle);

    float ReadLRFDistance();

    void drawMarkerToFrame(int cx, int cy, cv::Mat& frame, cv::Scalar color);

    uint16_t reflect_16(uint16_t num, int width);

    uint8_t reflect(uint8_t num, int width);

    uint16_t crc16(const std::vector<uint8_t> &data);

    uint16_t compute_checksum16(const std::vector<uint8_t>& data);

    void decode_fcs_packet(const std::vector<uint8_t>& buffer);

    void ReadFCS(Serial &gsfser);

    //LRF Threads
    void FireLRF(IPCHandle &handle);

    void ReadLRF(IPCHandle &handle);

    void set_camerahandle(IPCHandle &handle);

    void serialReaderTask(Serial &gsfser);

    bool readSerialByte(uint8_t& byte);

    void processIncomingByte(uint8_t byte);

    void parsePacket(const std::vector<uint8_t>& packet);

    uint16_t crc16_new(const uint8_t* data, size_t length);
    
  private:

    uint8_t SOF_BYTE   = 0x02;
    uint8_t DELIM_BYTE = 0x3B;   // example '|', CHANGE if different
    size_t  PACKET_LEN = 14;     // MUST match Python packet length
    double fcs_pan = 0.0;
    double fcs_tilt = 0.0;
    
    float _gunframeDetectionTime;

    float _predictionTime;

    float _LRFDistance;

    float _delT;

    Point2D _predictedpoint;

    int track_id = 0;

    std::array<float,4> t;

    double centroid_x_error = 0, centroid_y_error = 0;

    IPCHandle camerahandle;
};

#endif