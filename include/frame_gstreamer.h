#ifndef IMGSTREAMER_H
#define IMGSTREAMER_H

#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/calib3d/calib3d.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/videoio.hpp>
#include <stdlib.h>
#include <pthread.h>
#include <unistd.h>
#include <stdio.h>
#include <gstreamer-1.0/gst/gst.h>
#include <gst/gst.h>
#include <gtk/gtk.h>
#include <gst/base/gstbasesink.h>
#include <gst/app/gstappsrc.h>
#include <gst/app/gstappsink.h>
#include <thread>
#include <deque>
using namespace std;
using namespace cv;
#include "types.h"
#include "message_queue.h"
#include "gstreamer_lock.h"
extern MessageQueue<cv::Mat> GstreamerQueue;
extern int _numGSFrames;
class ImgStreamer{
    public:
        ImgStreamer(); //const std::string& pipelineStr);
        ~ImgStreamer();
        void start();
        void stop();
        void GstPipeline(GstElement* pPipeline,MessageQueue<cv::Mat> &msgq);
        int getNumberOfFrames() {return _numGSFrames; }

        // void getFrame(MessageQueue<cv::Mat> &msgq);

        // static GstFlowReturn onNewSample(GstAppSink* sink, gpointer user_data);

        // void gstLoop();

    private:

    // std::thread gstThread;
    // // GStreamer pipeline
    // GstElement* pipeline = nullptr;
    // GstAppSink* appSink = nullptr;
    // GMainLoop* loop = nullptr;

    // std::mutex mtx;
    // std::condition_variable cv;
    // std::queue<cv::Mat> frameQueue;

};

// struct CustomData {
//     GstElement *pipeline;
//     GMainLoop *pMain_Loop;
//     bool is_live;
//     bool restart_requested = false; // new
// };

static void Cb_Message(GstBus* pBus, GstMessage* pMsg, CustomData* pData);
static GstFlowReturn Pull_Jpeg(GstElement* pSink);
#endif