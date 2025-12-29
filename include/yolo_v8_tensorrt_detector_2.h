
#ifndef YOLO_ONNX_DETECTOR_H
#define YOLO_ONNX_DETECTOR_H

#include <vector>
#include <string>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/dnn.hpp>
#include "object_detector_yolov8_tensorrt_2.h"
#include "point2D.h"
#include "tracking_msg.h"
#include <chrono>
#include <thread>
#include "global.h"
#include <numeric>
#include <format>
// class which provides functionality to detect object using YOLO algorithm
class YOLOV8TensorRTDetector_2:  public YOlov8ObjectDetectorTensorRT_2
{
  public:

    // Constructor and Destructor
    YOLOV8TensorRTDetector_2();
    YOLOV8TensorRTDetector_2(std::string class_names);

    ~YOLOV8TensorRTDetector_2();

    // Method to detect object in the msgq having frames and put the detected frame and detected points in trackq
    void detectObjectInQueueAndTrack(YOLOv8 *&p, MessageQueue<cv::Mat> &msgq, MessageQueue<TrackingMsg> &trackq);

    // Method to detect object in the given frame
    char *detectObject(cv::Mat &frame, std::vector<Object> &oResult, YOLOv8 *&p);

  protected:

    vector<int> dbscan(const vector<Point2f>& points, float eps, int minPts);

    double euclideanDist(Point2f a, Point2f b);

    int getMaxAreaContourId(std::vector<std::vector<cv::Point>> contours);

    // Method to the bounding boxes over the confident predictions
    void postProcessDetectedObjectFrame(cv::Mat &frame, std::vector<Object> &oResult);

    // Method to add inference time to detected object frame
    void addDetectionTimeToFrame(cv::Mat &frame);

    void displayTrackID(cv::Mat &frame);

    // Function to add object class to the detected object frame
    inline void addObjectClassToFrame(int classId, float conf, int left, int top, cv::Mat& frame)
    {
      std::string label = std::to_string(conf);
      if (!_classes.empty())
	    { 
      	label = _classes[classId] + ":" + label;
    	}
      else
      {
        return;
      }
      
      //Add the label at the top of the bounding box
      int baseLine;
      cv::Size labelSize = getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.4, 1, &baseLine);
      top = std::max(top, labelSize.height);
      //cv::rectangle(frame, cv::Point(left, top-15), cv::Point(left+labelSize.width, top - std::min(top, labelSize.height)), cv::Scalar(255, 0, 255), -1);
      cv::putText(frame, label, cv::Point(left, top-15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255,255,255));
    }

    // Function to load the class names in a vector
    inline void loadClasses(std::string classesFilename)
    {
      std::fstream file(classesFilename);
      std::string line;
      while(std::getline(file, line))
      {
        _classes.push_back(line);
      }
      std::cout << "Loaded " << _classes.size() <<" Class Names" << std::endl;
    }

  private:
    
    // Input width and height of the image to the network
    int _inputWidth;
    int _inputHeight;
    float _frameDetectionTime;
    std::vector<Point2D> _objectCenters;

    //New Code
    std::vector<int> _objectClasses;
    std::vector<cv::Size2f> _objectSize;
    std::vector<Point2D> _objectTopLeft;
    std::vector<std::vector<Point2D>> _objectMaskContours;
    std::vector<Point2D> _objectMaskCentroid;
    std::vector<cv::Vec4i> heirarchy;
    std::vector<std::vector<cv::Point>> contour;

};

#endif

