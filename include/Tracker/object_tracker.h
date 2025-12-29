#ifndef OBJECT_TRACKER_H
#define OBJECT_TRACKER_H

#include <string>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include "message_queue.h"
#include "../tracking_msg.h"
#include "../lock_target_msg.h"
#include "../predict_target_msg.h"
#include <tracker.h>
#include "chrono"
#include "thread"
#include "global.h"
#include "ipc_camera_control.h"
class ObjectTracker
{

  public:
    // Constructor / Destructor
    ObjectTracker();
    ~ObjectTracker();
  
    // Method to track object in the given frame
    //void trackObject(std::vector<Point2D> &input, float &delT);
    void trackObject(std::vector<Point2D> &input, float &delT, std::vector<cv::Size2f> objsize, std::vector<Point2D> topleft, std::vector<int> classid); //, IPCHandle& handle);

    // Method to track object in the queue having frames
    void trackObjectInQueue(MessageQueue<TrackingMsg> &trackq, MessageQueue<LockTargetMsg> &locktargettrackq); //,IPCHandle& handle);

    void displayTrackID(cv::Mat &frame,std::vector<Point2D> &input, std::vector<cv::Size2f> objsize);

    // Add tracking info to the frame
    void addTrackingInfoToFrame(cv::Mat &frame, std::vector<Point2D> &measured, std::vector<Point2D> &tracked);

  private:
    
    // Tracker object
    Tracker tracker;

    // Number of frames tracked
    int _numFramesTracked;

    std::chrono::steady_clock::time_point ot_start_time;
    clock_t kt_start_time, kt_end_time;

};

#endif