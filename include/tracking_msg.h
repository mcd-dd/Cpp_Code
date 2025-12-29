#ifndef TRACKINGMSG_H
#define TRACKINGMSG_H

#include "point2D.h"
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <vector>
#include <memory>

// Class providing message type for tracking queue
class TrackingMsg
{
  public:
    TrackingMsg(cv::Mat _frame, std::vector<Point2D> _p, std::vector<int> _classid, std::vector<cv::Size2f> _objsize, float _delT, std::vector<Point2D> _objtopleft, std::vector<std::vector<Point2D>> _objMaskscontour, std::vector<Point2D> _objMaskscentroid):
    frame(std::move(_frame)), delT(_delT), p(std::move(_p)), classid(std::move(_classid)), objsize(std::move(_objsize)), objtopleft(std::move(_objtopleft)), objMaskscontour(std::move(_objMaskscontour)), objMaskscentroid(std::move(_objMaskscentroid)){};

    // Vector of 2D points
    std::vector<Point2D> p;

     // Vector of class ids detected
    std::vector<int> classid;

    // Vector of obj size detected
    std::vector<cv::Size2f> objsize;

    // Vector of top left detected
    std::vector<Point2D> objtopleft;

    // Vector of vector of Mask contour points
    std::vector<std::vector<Point2D>> objMaskscontour;

    //Mask centroid
    std::vector<Point2D> objMaskscentroid;

    // time deltaT is the time required in frame inference
    float delT;

    // Matrix containing the image frame
    cv::Mat frame;
};

#endif
