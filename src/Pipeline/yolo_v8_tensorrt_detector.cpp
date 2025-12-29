#include "yolo_v8_tensorrt_detector.h"

// Constructor
YOLOV8TensorRTDetector::YOLOV8TensorRTDetector(std::string modelWeights, std::string modelConfig, std::string classesFilename, float confThresh, float nmsThresh, int is_cuda)
{
    _confidenceThresh = confThresh;
    _nonMaxSuppressionThresh = nmsThresh;
    _detector = std::make_unique<cv::dnn::Net>(cv::dnn::readNetFromDarknet(modelConfig, modelWeights));
    //_detector = std::make_unique<cv::dnn::Net>(cv::dnn::readNet("../model/yolov5s.onnx"));
    if (!is_cuda)
    {
        _detector->setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        _detector->setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    }
    else
    {
        std::cout << "Attempty to use CUDA\n";
        _detector->setPreferableBackend(cv::dnn::DNN_BACKEND_CUDA);
        _detector->setPreferableTarget(cv::dnn::DNN_TARGET_CUDA_FP16);
    }

    if (_detector->empty())
    {
        std::cout << "Model Load Error" << std::endl;
        exit(-1);
    }
    else
    {
        std::cout << "Model Loaded Successfully!" << std::endl;
    }

    loadClasses(classesFilename);

    // For better detection set 416
    _inputWidth = 640;
    _inputHeight = 640;
}
// Destructor
YOLOV8TensorRTDetector::YOLOV8TensorRTDetector()
{
    if (use_yolov8_model)
    {
        loadClasses("../model/classes.txt");
    }
    else
    {
        loadClasses("../model/classes_new.txt");
    }
};

// Simple Euclidean distance for clustering
double YOLOV8TensorRTDetector::euclideanDist(Point2D a, Point2D b)
{
    return sqrt(pow(a.x - b.x, 2) + pow(a.y - b.y, 2));
}

// Minimal DBSCAN clustering for swarm grouping
vector<int> YOLOV8TensorRTDetector::dbscan(const vector<Point2D> &points, float eps, int minPts)
{
    int clusterId = 0;
    vector<int> labels(points.size(), -1); // -1: unvisited, -2: noise

    for (int i = 0; i < points.size(); ++i)
    {
        if (labels[i] != -1)
            continue;

        vector<int> neighbors;
        for (int j = 0; j < points.size(); ++j)
        {
            if (euclideanDist(points[i], points[j]) < eps)
                neighbors.push_back(j);
        }

        if (neighbors.size() < minPts)
        {
            labels[i] = -2; // noise
            continue;
        }

        labels[i] = clusterId;
        for (int k = 0; k < neighbors.size(); ++k)
        {
            int n = neighbors[k];
            if (labels[n] == -2)
                labels[n] = clusterId;
            if (labels[n] != -1)
                continue;
            labels[n] = clusterId;
        }
        clusterId++;
    }
    return labels;
}

// Destructor
YOLOV8TensorRTDetector::~YOLOV8TensorRTDetector() {};

void YOLOV8TensorRTDetector::detectObjectInQueueAndTrack(YoloV8 *&p, MessageQueue<cv::Mat> &msgq, MessageQueue<TrackingMsg> &trackq)
{

    try
    {
        std::vector<Object> oResult;

        while (running)
        {

            pthread_mutex_lock(&framegrabmutex);
            while (msgq.is_empty())
            {
                pthread_cond_wait(&_fg_cond, &framegrabmutex);
            }
            pthread_mutex_unlock(&framegrabmutex);

            cv::Mat frame = msgq.receive();

            det_found = false;
            if (!assign_tracks)
            {
                char *Ret = this->detectObject(frame, oResult, p);

                if (Ret == RET_OK)
                {
                    if (oResult.size() > 0)
                    {
                        det_found = true;
                        postProcessDetectedObjectFrame(frame, oResult);

                        if (anti_swarm)
                        {
                            vector<int> swarmLabels = dbscan(_objectCenters, 100.0, 2);
                            for (int i = 0; i < swarmLabels.size(); ++i)
                            {
                                std::cout << "Swarm Labels" << swarmLabels[i] << std::endl;
                            }

                            // Group points by cluster
                            map<int, vector<cv::Point>> clusterPoints;
                            for (int i = 0; i < _objectCenters.size(); ++i)
                            {
                                int label = swarmLabels[i];
                                if (label < 0)
                                    continue; // Ignore noise
                                cv::Point pt(static_cast<int>(_objectCenters[i].x), static_cast<int>(_objectCenters[i].y));
                                clusterPoints[label].push_back(pt);
                            }

                            // Draw convex hull around each swarm
                            for (const auto &cluster : clusterPoints)
                            {
                                const vector<cv::Point> &points = cluster.second;
                                if (points.size() < 3)
                                    continue;

                                vector<cv::Point> hull;
                                cv::convexHull(points, hull);
                                polylines(frame, hull, true, cv::Scalar(0, 255, 255), 2);
                                putText(frame, "Swarm " + to_string(cluster.first), hull[0], cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);

                                // --- Compute centroid of polygon (convex hull) ---
                                cv::Point centroid(0, 0);
                                for (const auto &p : hull)
                                {
                                    centroid += p;
                                }
                                centroid.x /= static_cast<int>(hull.size());
                                centroid.y /= static_cast<int>(hull.size());

                                // Draw center and label
                                cv::circle(frame, centroid, 4, cv::Scalar(0, 0, 255), -1);
                            }
                        }
                    }
                    else
                    {
                        det_found = false;
                    }
                }
                else
                {
                    det_found = false;
                }
            }

            TrackingMsg trackmsg(frame, _objectCenters, _objectClasses, _objectSize, _frameDetectionTime, _objectTopLeft, _objectMaskContours, _objectMaskCentroid);
            _objectCenters.clear();
            _objectCenters.clear();
            _objectClasses.clear();
            _objectSize.clear();
            _objectTopLeft.clear();
            _objectMaskContours.clear();
            _objectMaskCentroid.clear();
            oResult.clear();

            pthread_mutex_lock(&trackingmutex);
            // Instead of trackq.send(...)
            if (!trackq.is_empty())
            {
                trackq.receive(); // drop old result
            }
            trackq.send(std::move(trackmsg));
            pthread_cond_signal(&_ot_cond);
            pthread_mutex_unlock(&trackingmutex);
        }
    }
    catch (...)
    {
        cout << "Yolovn Tensor RT detector.\n";
    }
}

std::vector<Tile> YOLOV8TensorRTDetector::splitImage(const cv::Mat &img, int rows, int cols)
{
    std::vector<Tile> tiles;
    int w = img.cols / cols;
    int h = img.rows / rows;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
        {
            cv::Rect roi(c * w, r * h, w, h);
            tiles.push_back({img(roi).clone(), roi});
        }
    return tiles;
}

std::vector<Object> YOLOV8TensorRTDetector::mergeDetections(const std::vector<Tile> &tiles,
                                                            const std::vector<std::vector<Object>> &detections)
{
    std::vector<Object> merged;
    for (size_t i = 0; i < tiles.size(); ++i)
        for (auto d : detections[i])
        {
            d.rect.x += tiles[i].roi.x;
            d.rect.y += tiles[i].roi.y;
            merged.push_back(d);
        }
    return merged;
}

char *YOLOV8TensorRTDetector::detectObject(cv::Mat &frame, std::vector<Object> &oResult, YoloV8 *&p)
{
    // std::vector<DCSP_RESULT> res;
    static long long p_inference_time, p_preprocess_time, p_postprocess_time;
    // std::cout << "Inside detect object function" << std::endl;
    oResult = p->detectObjects(frame, p_inference_time, p_preprocess_time, p_postprocess_time);
    std::ostringstream fps_label, fps_label1, fps_label2;
    fps_label << std::setprecision(2) << std::fixed << (p_inference_time / 1000.f);
    fps_label1 << std::setprecision(2) << std::fixed << (p_preprocess_time / 1000.f);
    fps_label2 << std::setprecision(2) << std::fixed << (p_postprocess_time / 1000.f);

    std::string label_infer = "Inference: " + fps_label.str() + " ms";
    std::string label_pre = "PreProcess: " + fps_label1.str() + " ms";
    std::string label_post = "PostProcess: " + fps_label2.str() + " ms";

    // Get frame size dynamically
    int img_w = frame.cols;
    int img_h = frame.rows;

    // Baseline Y position (bottom - margin)
    int base_y = img_h - 10;

    // Split screen into 3 parts → left, center, right
    int step_x = img_w / 3;

    cv::putText(frame, label_pre,
                cv::Point(10, base_y), // left aligned
                cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(255, 0, 0), 1);

    cv::putText(frame, label_infer,
                cv::Point(step_x + 10, base_y), // middle
                cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(255, 0, 0), 1);

    cv::putText(frame, label_post,
                cv::Point(2 * step_x + 10, base_y), // right side
                cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(255, 0, 0), 1);

    if (oResult.size() > 0)
    {
        return RET_OK;
    }
    else
    {
        return "[TENSOR_RT]:Detect object failed.";
        ;
    }
}

char *YOLOV8TensorRTDetector::split_detect_mergeObject(cv::Mat &frame, std::vector<Object> &oResult, YoloV8 *&p)
{
    static long long p_inference_time, p_preprocess_time, p_postprocess_time;

    oResult = p->detectObjects_new(frame, p_inference_time, p_preprocess_time, p_postprocess_time);

    std::ostringstream fps_label, fps_label1, fps_label2;
    fps_label << std::setprecision(2) << std::fixed << (p_inference_time / 1000.f);
    fps_label1 << std::setprecision(2) << std::fixed << (p_preprocess_time / 1000.f);
    fps_label2 << std::setprecision(2) << std::fixed << (p_postprocess_time / 1000.f);

    std::string label_infer = "Inference: " + fps_label.str() + " ms";
    std::string label_pre = "PreProcess: " + fps_label1.str() + " ms";
    std::string label_post = "PostProcess: " + fps_label2.str() + " ms";

    // Get frame size dynamically
    int img_w = frame.cols;
    int img_h = frame.rows;

    // Baseline Y position (bottom - margin)
    int base_y = img_h - 10;

    // Split screen into 3 parts → left, center, right
    int step_x = img_w / 3;

    cv::putText(frame, label_pre,
                cv::Point(10, base_y), // left aligned
                cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(255, 0, 0), 1);

    cv::putText(frame, label_infer,
                cv::Point(step_x + 10, base_y), // middle
                cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(255, 0, 0), 1);

    cv::putText(frame, label_post,
                cv::Point(2 * step_x + 10, base_y), // right side
                cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(255, 0, 0), 1);

    if (oResult.size() > 0)
    {
        return RET_OK;
    }
    else
    {
        return "[TENSOR_RT]:Detect object failed.";
        ;
    }
}

void YOLOV8TensorRTDetector::postProcessDetectedObjectFrame(cv::Mat &frame, std::vector<Object> &oResult)
{
    int lockindx_det_no;
    if (!track_id_detection_no.empty())
    {
        if ((track_id_detection_no.find(lockindx) != track_id_detection_no.end()))
        {
            lockindx_det_no = track_id_detection_no[lockindx];
        }
    }

    cv::Scalar boxclrvar;
    int detection_no = 0;
    for (auto &re : oResult)
    {
        // std::cout << "Inside for loop" << std::endl;
        int width = re.rect.width;
        int height = re.rect.height;
        int left = re.rect.x;
        int top = re.rect.y;

        if (re.label == 0)
        {
            // Target
            boxclrvar = cv::Scalar(0, 0, 255);
        }
        else
        {
            // Other than Target
            boxclrvar = cv::Scalar(0, 0, 255);
        }

        this->drawBoundingBoxToFrame(re.rect.x, re.rect.y, re.rect.x + re.rect.width, re.rect.y + re.rect.height, frame, boxclrvar);
        // this->addObjectClassToFrame(re.classId, re.confidence, re.box.x, re.box.y, frame);
        std::string label = std::to_string(re.probability);
        label = _classes[re.label] + ":" + label;
        cv::putText(frame, label, cv::Point(re.rect.x, re.rect.y - 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255));
        Point2D p;
        p.x = (re.rect.x + (re.rect.width / 2));
        p.y = (re.rect.y + (re.rect.height / 2));
        _objectCenters.push_back(p);

        // New Code
        _objectClasses.push_back(re.label);
        _objectSize.push_back(cv::Size2f(re.rect.width, re.rect.height));
        Point2D tl;
        tl.x = re.rect.x;
        tl.y = re.rect.y;
        _objectTopLeft.push_back(tl);

        detection_no++;
    }
}

int YOLOV8TensorRTDetector::getMaxAreaContourId(std::vector<std::vector<cv::Point>> contours)
{
    double maxArea = 0;
    int maxAreaContourId = -1;
    for (int j = 0; j < contours.size(); j++)
    {
        double newArea = cv::contourArea(contours.at(j));
        if (newArea > maxArea)
        {
            maxArea = newArea;
            maxAreaContourId = j;
        } // End if
    } // End for
    return maxAreaContourId;
} // End function

void YOLOV8TensorRTDetector::addDetectionTimeToFrame(cv::Mat &frame)
{
    std::vector<double> layersTimes;
    float freq = cv::getTickFrequency() / 1000;
    float t = _detector->getPerfProfile(layersTimes) / freq;
    std::string label = "Inference time: " + std::to_string(t) + " ms";
    cv::putText(frame, label, cv::Point(0, 15), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 0, 0));
    _frameDetectionTime = t;
}

void YOLOV8TensorRTDetector::displayTrackID(cv::Mat &frame)
{
    int indx = 0;

    if (tracking_objects.size() > 0)
    {
        for (auto t = tracking_objects.cbegin(); t != tracking_objects.cend(); t++)
        {
            if (!tracking_objects_not_found.empty())
            {
                if ((tracking_objects_not_found.find(t->first) == tracking_objects_not_found.end()))
                {
                    std::string trcklabel = "Track ID: " + std::to_string(t->first);
                    cout << trcklabel << endl;

                    // Add the label at the top of the bounding box
                    int baseLine;
                    int left;
                    int top;

                    left = int(t->second[0] - (t->second[2] / 2));
                    top = int(t->second[1] - (t->second[3] / 2));

                    cv::Size labelSize = getTextSize(trcklabel, cv::FONT_HERSHEY_SIMPLEX, 0.6, 1, &baseLine);

                    // cv::rectangle(frame, cv::Point(left, top - std::min(top, labelSize.height)), cv::Point(left+labelSize.width, top), cv::Scalar(255, 0, 255), -1);
                    // cv::putText(frame, trcklabel, cv::Point(left, top), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255,255,255));
                    top = std::max(top, labelSize.height);
                    cv::rectangle(frame, cv::Point(left, top), cv::Point(left + labelSize.width, top - std::min(top, labelSize.height)), cv::Scalar(255, 0, 255), -1);
                    cv::putText(frame, trcklabel, cv::Point(left, top), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255));
                }
                else
                {
                    // continue;
                }

                indx++;
            }
            else
            {

                std::string trcklabel = "Track ID: " + std::to_string(t->first);
                cout << trcklabel << endl;

                // Add the label at the top of the bounding box
                int baseLine;
                int left;
                int top;

                // float boxtopleftwidthheight[4];
                // t->second;

                left = int(t->second[0] - (t->second[2] / 2));
                top = int(t->second[1] - (t->second[3] / 2));

                cv::Size labelSize = getTextSize(trcklabel, cv::FONT_HERSHEY_SIMPLEX, 0.6, 1, &baseLine);

                // cv::rectangle(frame, cv::Point(left, top - std::min(top, labelSize.height)), cv::Point(left+labelSize.width, top), cv::Scalar(255, 0, 255), -1);
                // cv::putText(frame, trcklabel, cv::Point(left, top), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255,255,255));
                top = std::max(top, labelSize.height);
                cv::rectangle(frame, cv::Point(left, top), cv::Point(left + labelSize.width, top - std::min(top, labelSize.height)), cv::Scalar(255, 0, 255), -1);
                cv::putText(frame, trcklabel, cv::Point(left, top), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255));

                indx++;
            }
        }
    }
}