#ifndef LOCK_TARGET_H
#define LOCK_TARGET_H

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
#include "../predict_target_msg.h"
#include <eigen3/Eigen/Dense>
#include "tracking_msg.h"
#include "../Hardware/Drivers/Serial.h"
#include "../include/Hardware/Frames/FCS_Frame.h"
#include <math.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <eigen3/Eigen/Dense>
#include "ipc_camera_control.h"
#include <iomanip>
#include <cmath>
#include "TrapezoidalProfile.h"
using namespace std;
// Class which provides functionality to write the frames as videos or images

class LockTarget
{
  
    public:

    // Constructor and Destructor

    LockTarget();
    ~LockTarget();

    // Function to read and mark target
    //void LockMoveCamGun(MessageQueue<PredictTargetMsg> &predictTargetQueue,MessageQueue<LockTargetMsg> &locktargettrackq, PelcoD pcd, VISCA visca, PelcoD pcd_camera , FCS_Frame gsf , Camera cam, Camera_Frame cf, Serial &pelcoser, Serial &viscaser, Serial &pelcoser_camera, Serial &gsfser);
    // void LockMoveCamGun(MessageQueue<PredictTargetMsg> &predictTargetQueue,MessageQueue<LockTargetMsg> &locktargettrackq, PelcoD pcd, VISCA visca, PelcoD pcd_camera , FCS_Frame gsf , Camera cam, Serial &pelcoser, Serial &viscaser, Serial &pelcoser_camera, Serial &gsfser);
    // void LockMoveCamGun(MessageQueue<PredictTargetMsg> &predictTargetQueue, MessageQueue<LockTargetMsg> &locktargettrackq, FCS_Frame gsf, Serial &gsfser, IPCHandle &handle, Camera &camera);

    // void LockMoveCamGun(MessageQueue<PredictTargetMsg> &predictTargetQueue, MessageQueue<LockTargetMsg> &locktargettrackq);

    // void CameraTrackingThread(IPCHandle &handle, Camera &camera);

    // === THREAD ENTRY POINTS ===
    void LockTargetThread(
        MessageQueue<PredictTargetMsg> &predictTargetQueue,
        MessageQueue<LockTargetMsg> &locktargettrackq
    );

    void auto_target_tracking(IPCHandle &handle);

    void FCSControlThread(FCS_Frame gsf, Serial &gsfser);

    void CalSendGunServoMovement(double pan_abs, double tilt_abs, FCS_Frame gsf, Serial &gsfser);

    void drawMarkerToFrame(int cx, int cy, cv::Mat& frame);

    void drawMarkerToFrame_kalman(int cx, int cy, cv::Mat &frame);

    void PTUCmd(IPCHandle &handle);

    void ReadFOVZoom(IPCHandle &handle);
    // void ReadPTU(PelcoD pcd_camera, Serial &pelcoser_camera);

    void set_camerahandle(IPCHandle &handle);

  private:

    TrapezoidalProfile trap_pan{50.0, 50.0};
    TrapezoidalProfile trap_tilt{50.0, 50.0};

    std::chrono::steady_clock::time_point last_time;
    std::chrono::steady_clock::time_point last_vel_time;
    std::chrono::steady_clock::time_point last_pos_time;

    float _gunframeDetectionTime;

    float _delT;

    int track_id = 0;

    std::array<float,4> t;

    IPCHandle camerahandle;

    std::chrono::steady_clock::time_point lt_start_time;

    // TrackingData tracking_data;



    
    bool start_movement   = false;

    bool just_entered_pos = false;
    int  just_entered_pos_counter = 0;

    // ================== TIMING ==================
    std::chrono::steady_clock::time_point last_switch_time;

    // ================== CONSTANTS ==================
    double switch_dwell = 0.08;   // seconds
    
    int lost_predict_count = 0;
    int MAX_LOST_PREDICT_FRAMES = 50;

};

#endif


